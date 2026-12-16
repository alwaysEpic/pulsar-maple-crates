// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The dongle's half of protocol v1, as a state machine.
//!
//! Pull the Pulsar's card at connect, expose sub-slot 2 only when the pull is
//! complete, push every console write back, and take the card away the moment
//! any of that stops being true. [`crate::vmu_link`] is the wire; this is the
//! policy over it.
//!
//! # Why it is here and not in the firmware
//!
//! No statics, no radio, no clock — time arrives as a `u32` of milliseconds on
//! every call that needs it, and the image is somewhere else. `src/ble/card.rs`
//! is what is left: the characteristics, the clock and the log lines.
//!
//! That split is not tidiness. The Pulsar firmware first put the equivalent
//! machine in its firmware crate, where `cargo test` does not run; a review there
//! then turned up a generation change mid-reply that stranded the link for ever,
//! and it took extracting the code into a hand-built harness to find it. The
//! same case is `a_generation_change_mid_reply_answers_the_block` below,
//! and it is a test because the other side paid for it not being one.
//!
//! # The rules that are easy to get wrong
//!
//! - **A block is exposed only once the whole pull is in.** An unpulled block
//!   read as zeros is a save the console shows as corrupt, or overwrites. So a
//!   block that cannot be read after [`MAX_BLOCK_ATTEMPTS`] abandons the *pull*
//!   rather than being skipped.
//! - **A block that came from the card is never queued back to it.** The pull
//!   and the write-behind touch the same image, and the only thing keeping them
//!   apart is which entry point the caller uses.
//! - **`queue_free` bounds what may be in flight, and zero means nothing.** The
//!   v302 Pulsar serves reads and has no write path; it says so with
//!   `queue_free` 0, and that alone has to stop a save being thrown at it.
//! - **The machine outlives the link.** The generation rule is a statement
//!   about a *reconnect*, so it needs what was true before the drop: the epoch,
//!   the fingerprint, and what was acked and never confirmed. A link going away
//!   is [`LinkIo::link_down`], never a fresh machine — a fresh one can only ever
//!   re-pull, and a re-pull drops every save the console made in between.
//! - **Nothing here deletes a save** ([ADR 003]). Once the console has been
//!   able to write the image, a generation that ends with writes still owed
//!   never drops them: the machine stops in [`Phase::Parking`] until the caller
//!   has copied the files they belong to into slot 1, and only then re-pulls
//!   over the image they were copied from.
//!
//! [ADR 003]: https://github.com/alwaysEpic/pulsar-maple-bridge/blob/main/docs/decisions/003-saves-are-never-deleted-by-firmware.md

use crate::vmu::{
    BYTES_PER_BLOCK, FAT_BLOCK, FAT_FREE, FILE_INFO_BLOCK, NUM_BLOCKS, NUM_FILE_INFO_BLOCKS,
    SYSTEM_BLOCK,
};
use crate::vmu_files::BlockSet;
use crate::vmu_link::{
    fnv1a32, result, write_phase, BlockAssembler, Progress, Status, Up, FNV_OFFSET_BASIS, PHASES,
    PHASE_BYTES,
};

/// Blocks acked by the Pulsar but not yet confirmed on the card.
///
/// One block is staged at a time, so this only has to absorb however slow the
/// Pulsar is to drain what it has taken.
pub const MAX_ACKED: usize = 8;

/// `DATA FAILED` answers to one block before the pull is abandoned.
///
/// The Pulsar already retries a failed capture three times before it answers
/// `DATA FAILED`, so reaching this means the block is not readable at all.
/// **Only an answer counts.** A reply that never came is the link's trouble, not
/// the block's, and is re-read for as long as it takes.
pub const MAX_BLOCK_ATTEMPTS: u8 = 3;

/// Blocks every pull reads whatever the card holds: root, FAT and directory.
pub const METADATA_BLOCKS: u16 = 2 + NUM_FILE_INFO_BLOCKS;

/// One bit per block.
const BITMAP_BYTES: usize = NUM_BLOCKS as usize / 8;

/// Where the link is with this Pulsar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// No usable `83 STATUS` yet.
    Waiting,
    /// Reading the image. Sub-slot 2 is not exposed.
    Pulling,
    /// Pull complete, sub-slot 2 exposed, pushing what the console writes.
    Serving,
    /// The generation moved and the Pulsar cannot yet say which card is
    /// docked. Reading 255 and 254 into scratch — never into the image, which
    /// may still hold saves owed to the old card — to fingerprint it here.
    Deciding,
    /// The image holds writes owed to a card that is not coming back. Nothing
    /// is sent, and the image is not touched, until the caller has copied those
    /// saves into slot 1 and said so with [`LinkIo::park_done`].
    Parking,
    /// Another protocol version, the setting off, or no card docked. Nothing is
    /// sent until its STATUS changes.
    Unserviceable,
}

/// What the caller should put on the air next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// `03` — asked once at subscribe and again if no STATUS ever arrives.
    StatusRequest,
    /// `01 READ` for this block.
    Read(u8),
    /// `02 WRITE`. The 128 bytes are [`LinkIo::staged_phase`].
    WritePhase { block: u8, phase: u8, seq: u8 },
    /// The machine has room for another block to push. The caller answers with
    /// [`LinkIo::stage`], or does nothing if its queue is empty.
    WantBlock,
}

/// Counters worth seeing on a bench.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub reads_issued: u32,
    pub blocks_pulled: u32,
    pub pulls_done: u32,
    /// Pulls abandoned for a block that would not read.
    pub pulls_failed: u32,
    /// Blocks confirmed on the real card by `84 WRITTEN`.
    pub blocks_pushed: u32,
    /// Blocks a newer `seq` replaced before they drained. Not a loss.
    pub blocks_superseded: u32,
    pub generation_changes: u32,
    /// READs re-sent because a reply never came.
    pub reads_retried: u32,
    /// Generations whose owed writes were parked into slot 1.
    pub parks: u32,
    /// Acked blocks re-pushed because their `84 WRITTEN` never arrived.
    pub writtens_lost: u32,
}

/// A block staged on the Pulsar but not yet confirmed on the card.
#[derive(Clone, Copy)]
struct Staged {
    block: u8,
    seq: u8,
    /// Phases put on the air so far; [`PHASES`] means the whole block is out.
    sent: u8,
    acked: bool,
    /// When the last thing happened to it, in caller milliseconds.
    at: u32,
}

pub struct LinkIo {
    phase: Phase,
    status: Option<Status>,
    /// The generation every pulled block and every staged write belongs to.
    epoch: u32,
    /// Whether `epoch` is a generation this machine has actually seen. `status`
    /// cannot say: it is forgotten at every link drop and `epoch` is not.
    known: bool,

    // ------------------------------------------------------------- the pull --
    asm: BlockAssembler,
    /// The READ waiting for its phases, and how long it has waited **while the
    /// Pulsar said it was serving reads**, in milliseconds. Not a timestamp: a
    /// pause behind a player's thumb is time that passed without being owed.
    outstanding: Option<(u8, u32)>,
    /// When idle time was last charged to `outstanding`.
    accrued_at: u32,
    /// A block reassembled and not yet taken by the caller.
    completed: Option<u8>,
    pulled: [u8; BITMAP_BYTES],
    /// `DATA FAILED` answers per block, against [`MAX_BLOCK_ATTEMPTS`].
    attempts: [u8; NUM_BLOCKS as usize],
    fat: [u8; BYTES_PER_BLOCK],
    have_fat: bool,
    /// The fingerprint as the pull passes 255 and then 254.
    card_seed: Option<u32>,
    our_card: u32,

    // ----------------------------------------------------- the card's identity --
    /// Whether the console has been able to write the image since the pull
    /// that filled it. From then on the image may hold the only copy of a save,
    /// and nothing may re-pull over it until what it owes is on a card.
    served: bool,
    /// The root half of the fingerprint (FNV-1a state after block 255) and the
    /// FAT, as the card holds them: pulled, then advanced by each `84 WRITTEN`
    /// OK for either block. The Pulsar's `card` is defined the same way, so
    /// this is what it reports for the card we pulled after a drain has moved
    /// the FAT on — which the pull-time [`Self::our_card`] would not match.
    conf_root: u32,
    conf_fat: [u8; BYTES_PER_BLOCK],
    /// The newest 255 and 254 staged, and their `seq`, until confirmed. A
    /// `WRITTEN` this side lost still left them on the card.
    sent_root: Option<(u8, u32)>,
    sent_fat_seq: Option<u8>,
    sent_fat: [u8; BYTES_PER_BLOCK],
    /// [`Phase::Deciding`]'s root half, and its `DATA FAILED` answers.
    decide_seed: Option<u32>,
    decide_attempts: u8,
    /// The most `queue_free` this generation has reported: the Pulsar's queue
    /// with every slot free. See [`Self::recover_lost_written`].
    max_free: u8,
    done: u16,
    total: u16,

    // ------------------------------------------------------------ the writes --
    staged: Option<Staged>,
    stage_buf: [u8; BYTES_PER_BLOCK],
    /// The dongle's own `seq`: +1 per block write, wrapping.
    seq: u8,
    acked: [(u8, u8); MAX_ACKED],
    acked_len: usize,
    /// Blocks the caller must put back on its queue.
    ///
    /// A set, not a list: the caller's queue dedups anyway, and a bitmap cannot
    /// overflow, which a list would — and an overflow here is a lost save. The
    /// cost is that a batch comes back in block order rather than the console's;
    /// within one batch of unconfirmed writes there is no console order left to
    /// preserve.
    requeue: [u8; BITMAP_BYTES],

    /// When the last `03` went out, so a Pulsar that never sends STATUS is
    /// asked again rather than waited on for ever. `None` until the first ask —
    /// a 0 would be indistinguishable from "asked at time zero", which is
    /// exactly when the first call happens.
    asked_at: Option<u32>,
    stats: Stats,
}

impl Default for LinkIo {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkIo {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            phase: Phase::Waiting,
            status: None,
            epoch: 0,
            known: false,
            asm: BlockAssembler::new(),
            outstanding: None,
            accrued_at: 0,
            completed: None,
            pulled: [0; BITMAP_BYTES],
            attempts: [0; NUM_BLOCKS as usize],
            fat: [0; BYTES_PER_BLOCK],
            have_fat: false,
            card_seed: None,
            our_card: 0,
            served: false,
            conf_root: 0,
            conf_fat: [0; BYTES_PER_BLOCK],
            sent_root: None,
            sent_fat_seq: None,
            sent_fat: [0; BYTES_PER_BLOCK],
            decide_seed: None,
            decide_attempts: 0,
            max_free: 0,
            done: 0,
            total: 0,
            staged: None,
            stage_buf: [0; BYTES_PER_BLOCK],
            seq: 0,
            acked: [(0, 0); MAX_ACKED],
            acked_len: 0,
            requeue: [0; BITMAP_BYTES],
            asked_at: None,
            stats: Stats {
                reads_issued: 0,
                blocks_pulled: 0,
                pulls_done: 0,
                pulls_failed: 0,
                blocks_pushed: 0,
                blocks_superseded: 0,
                generation_changes: 0,
                reads_retried: 0,
                parks: 0,
                writtens_lost: 0,
            },
        }
    }

    // ------------------------------------------------------------ what it is --

    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }

    #[must_use]
    pub const fn stats(&self) -> Stats {
        self.stats
    }

    /// The card fingerprint of the image pulled so far, or 0 before 254 lands.
    #[must_use]
    pub const fn our_card(&self) -> u32 {
        self.our_card
    }

    /// Whether sub-slot 2 should be plugged into the console right now. The
    /// caller mirrors this; it is idempotent, so it can be applied every loop.
    ///
    /// Never while the link is down: a save the console commits then has
    /// nowhere to go, and the console would be told it was written.
    #[must_use]
    pub const fn wants_present(&self) -> bool {
        matches!(self.phase, Phase::Serving) && self.status.is_some()
    }

    /// Blocks pulled and blocks wanted, or `None` when no pull is running.
    #[must_use]
    pub const fn progress(&self) -> Option<(u16, u16)> {
        if matches!(self.phase, Phase::Pulling) && self.status.is_some() {
            Some((self.done, self.total))
        } else {
            None
        }
    }

    // ------------------------------------------------------- from the caller --

    /// A block the caller must write into its image, and its bytes. Call until
    /// it returns `None`; each block is offered once.
    pub fn take_completed(&mut self) -> Option<(u8, &[u8; BYTES_PER_BLOCK])> {
        let block = self.completed.take()?;
        Some((block, self.asm.block()))
    }

    /// Whether the caller must park: copy the files the owed writes belong to
    /// out of the image into slot 1, then call [`Self::park_done`].
    #[must_use]
    pub const fn wants_park(&self) -> bool {
        matches!(self.phase, Phase::Parking)
    }

    /// The blocks this machine still owes the old card: staged, acked and never
    /// confirmed, or waiting to go back on the caller's queue. The caller adds
    /// its own queue to these to know what a park has to save.
    #[must_use]
    pub fn owed(&self) -> BlockSet {
        let mut owed = BlockSet::new();
        for block in 0..=u8::MAX {
            if self.is_requeued(block) {
                owed.insert(block);
            }
        }
        for &(block, _) in &self.acked[..self.acked_len] {
            owed.insert(block);
        }
        if let Some(staged) = self.staged {
            owed.insert(staged.block);
        }
        owed
    }

    /// The caller has parked what was owed, and dropped its queue — every
    /// block on it now lives in slot 1 as part of a file. The image is free to
    /// be pulled over.
    pub fn park_done(&mut self, now_ms: u32) {
        if !matches!(self.phase, Phase::Parking) {
            return;
        }
        self.stats.parks = self.stats.parks.saturating_add(1);
        self.staged = None;
        self.acked_len = 0;
        self.requeue = [0; BITMAP_BYTES];
        self.served = false;
        match self.status {
            Some(s) if s.serviceable() => self.begin_pull(now_ms),
            _ => self.leave(Phase::Unserviceable),
        }
    }

    /// The link went away. The slot goes with it; nothing else does.
    ///
    /// Everything the generation rule needs at the reconnect is kept — the
    /// epoch, the fingerprint, the pulled bitmap, the acked-unwritten — and the
    /// next `83 STATUS` decides what it was worth. Until that STATUS arrives the
    /// machine asks for one and does nothing else.
    pub fn link_down(&mut self) {
        self.status = None;
        self.asked_at = None;
        // A READ in flight died with the link, not with the block.
        self.outstanding = None;
        // Phases on the air may or may not have been staged, and the ACK that
        // would say which is not coming. The block goes again under a fresh
        // `seq`; if the old one did land, the Pulsar supersedes it.
        if let Some(staged) = self.staged.take() {
            self.mark_requeue(staged.block);
        }
    }

    /// The caller is about to put something else in the image: a microSD bank
    /// for slot 2 (ADR 005). `false`, and nothing changes, while the image is
    /// shown, while a pull is filling it, and while it may hold a save the card
    /// has not got: anything owed, or a park waiting. Otherwise the machine
    /// starts again from nothing but its counters, so the next STATUS pulls
    /// again. Kept as it was, a reconnect on the same generation would serve the
    /// image as it stands, and by then it is not the card's.
    ///
    /// The caller's own queue is its to check: this machine cannot see it.
    pub fn lend(&mut self) -> bool {
        if self.wants_present()
            || self.progress().is_some()
            || matches!(self.phase, Phase::Parking)
            || !self.owed().is_empty()
        {
            return false;
        }
        *self = Self {
            stats: self.stats,
            ..Self::new()
        };
        true
    }

    /// A block the caller must put back on its write queue. Call until `None`.
    pub fn take_requeued(&mut self) -> Option<u8> {
        for (i, byte) in self.requeue.iter_mut().enumerate() {
            if *byte == 0 {
                continue;
            }
            let bit = byte.trailing_zeros();
            *byte &= !(1u8 << bit);
            // `i` is under BITMAP_BYTES and `bit` under 8, so this is a block.
            return u8::try_from(i * 8 + bit as usize).ok();
        }
        None
    }

    /// Answer an [`Action::WantBlock`] with a block and its current contents.
    ///
    /// The bytes are copied now, which is what makes the coalescing safe: the
    /// console may rewrite this block a moment later, and that later write goes
    /// back on the caller's queue as a fresh push rather than mutating this one
    /// underneath its `seq`.
    pub fn stage(&mut self, block: u8, data: &[u8; BYTES_PER_BLOCK], now_ms: u32) {
        if self.staged.is_some() || !matches!(self.phase, Phase::Serving) {
            // Not room for it after all; give it straight back.
            self.mark_requeue(block);
            return;
        }
        self.stage_buf = *data;
        self.seq = self.seq.wrapping_add(1);
        if u16::from(block) == SYSTEM_BLOCK {
            self.sent_root = Some((self.seq, fnv1a32(FNV_OFFSET_BASIS, data)));
        } else if u16::from(block) == FAT_BLOCK {
            self.sent_fat = *data;
            self.sent_fat_seq = Some(self.seq);
        }
        self.staged = Some(Staged {
            block,
            seq: self.seq,
            sent: 0,
            acked: false,
            at: now_ms,
        });
    }

    /// The 128 bytes an [`Action::WritePhase`] carries.
    #[must_use]
    pub fn staged_phase(&self, phase: u8) -> &[u8; PHASE_BYTES] {
        write_phase(&self.stage_buf, phase)
    }

    // ----------------------------------------------------------- from the air --

    /// Apply one notification.
    pub fn apply(&mut self, up: &Up<'_>, now_ms: u32) {
        match *up {
            Up::Status(status) => self.apply_status(status, now_ms),
            Up::Data { .. } => self.apply_data(up),
            Up::Ack { block, seq, result } => self.apply_ack(block, seq, result, now_ms),
            Up::Written { block, seq, result } => self.apply_written(block, seq, result),
        }
    }

    fn apply_status(&mut self, status: Status, now_ms: u32) {
        // Charged under the flag that was in force while the time passed, which
        // is the old one.
        self.accrue(now_ms);
        let first = !self.known;
        let moved = self.known && status.epoch != self.epoch;
        self.status = Some(status);
        self.epoch = status.epoch;
        self.known = true;
        if moved {
            self.stats.generation_changes = self.stats.generation_changes.saturating_add(1);
            self.max_free = 0;
        }
        self.max_free = self.max_free.max(status.queue_free);

        if self.served {
            self.settle(status, moved);
            return;
        }
        // Nothing the console wrote is at stake: the pull is the only thing
        // this generation has done, and a new one simply starts it again.
        if !status.serviceable() {
            self.leave(Phase::Unserviceable);
            return;
        }
        if first || moved || matches!(self.phase, Phase::Unserviceable) {
            // A Pulsar that became serviceable again starts a fresh pull; a
            // pull that a link drop interrupted in the same generation carries
            // on from the block it had reached.
            self.begin_pull(now_ms);
        }
    }

    /// A STATUS for an image the console has been able to write. Protocol v1's
    /// three answers, with ADR 003's *park* in place of *drop*.
    fn settle(&mut self, status: Status, moved: bool) {
        let serving = matches!(self.phase, Phase::Serving);
        if serving && !moved {
            if status.serviceable() {
                // Same generation: nothing was lost. Anything acked is still the
                // Pulsar's to drain and its WRITTENs will arrive.
                self.recover_lost_written(status);
            } else {
                self.begin_parking();
            }
            return;
        }
        if !status.serviceable() {
            // No card docked, the setting off, another protocol: nothing will
            // drain what is owed, so it goes to slot 1.
            self.begin_parking();
            return;
        }
        if status.card != 0 {
            if self.is_ours(status.card) {
                self.back_to_serving();
            } else {
                // Only a card known to be another one parks.
                self.begin_parking();
            }
            return;
        }
        // `card` 0 is "not read yet", not "different". **Asking again would
        // wait for ever:** the Pulsar fingerprints the card from the blocks it
        // serves this side (and zeroes it when a generation ends), so
        // it is 0 until something reads 255 and 254. This side does, into
        // scratch. A generation that moves while parking is decided again: the
        // card that has come back may be ours.
        if moved || serving {
            self.begin_deciding();
        }
    }

    fn apply_data(&mut self, up: &Up<'_>) {
        match self.asm.accept(up) {
            Progress::Ignored => {}
            // A reply that is arriving is not a lost reply.
            Progress::Partial => {
                if let Some((_, idle_ms)) = &mut self.outstanding {
                    *idle_ms = 0;
                }
            }
            Progress::Complete => {
                let Some((block, _)) = self.outstanding.take() else {
                    return;
                };
                if matches!(self.phase, Phase::Deciding) {
                    // Scratch: the image may be the only copy of a save.
                    self.decide(block);
                    return;
                }
                self.mark_pulled(block);
                self.done = self.done.saturating_add(1);
                self.stats.blocks_pulled = self.stats.blocks_pulled.saturating_add(1);
                // The fingerprint, taken as the pull passes: 255 seeds it, 254
                // finishes it. Both in image order, as `card` is specified.
                if u16::from(block) == SYSTEM_BLOCK {
                    let seed = fnv1a32(FNV_OFFSET_BASIS, self.asm.block());
                    self.card_seed = Some(seed);
                    self.conf_root = seed;
                } else if u16::from(block) == FAT_BLOCK {
                    self.fat = *self.asm.block();
                    self.conf_fat = self.fat;
                    self.have_fat = true;
                    if let Some(seed) = self.card_seed.take() {
                        self.our_card = fnv1a32(seed, self.asm.block());
                    }
                    self.total = self.pull_total();
                }
                self.completed = Some(block);
            }
            Progress::Failed(code) => {
                let Some((block, _)) = self.outstanding.take() else {
                    return;
                };
                // NO_VMU and DISCARDED are the generation talking, not the
                // block. The STATUS that explains them is on its way, and
                // spending an attempt on a card that has left would abandon the
                // pull for the wrong reason.
                if code != result::NO_VMU && code != result::DISCARDED {
                    if matches!(self.phase, Phase::Deciding) {
                        self.decide_attempts = self.decide_attempts.saturating_add(1);
                    } else {
                        let at = &mut self.attempts[block as usize];
                        *at = at.saturating_add(1);
                    }
                }
            }
        }
    }

    fn apply_ack(&mut self, block: u8, seq: u8, code: u8, now_ms: u32) {
        let Some(staged) = self.staged else {
            return;
        };
        if staged.block != block || staged.seq != seq {
            return;
        }
        if code != result::OK {
            // FULL is the in-flight rule enforced from the other end and is not
            // a lost save: the block waits for room. Anything else is the card
            // or the setting, and the STATUS that follows decides the queue's
            // fate — putting it back is right in both cases.
            self.staged = None;
            self.mark_requeue(block);
            return;
        }
        self.staged = Some(Staged {
            acked: true,
            at: now_ms,
            ..staged
        });
        self.push_acked(block, seq);
        self.staged = None;
    }

    fn apply_written(&mut self, block: u8, seq: u8, code: u8) {
        let Some(at) = self.acked[..self.acked_len]
            .iter()
            .position(|&e| e == (block, seq))
        else {
            return;
        };
        self.acked_len -= 1;
        self.acked[at] = self.acked[self.acked_len];
        match code {
            result::OK => {
                self.stats.blocks_pushed = self.stats.blocks_pushed.saturating_add(1);
                self.confirm(block, seq);
            }
            // A newer `seq` for the same block replaced this one before it
            // drained. Nothing was written and nothing was lost: the newer one
            // is already on its way, or already on the queue.
            result::SUPERSEDED => {
                self.stats.blocks_superseded = self.stats.blocks_superseded.saturating_add(1);
            }
            _ => self.mark_requeue(block),
        }
    }

    // ------------------------------------------------------------- decisions --

    /// The next thing to do, and the bookkeeping for it.
    ///
    /// Takes `&mut self` and commits the action before the caller performs it,
    /// because the reply can land inside the caller's own await: a READ whose
    /// assembler is armed afterwards drops the first phase and hangs the pull on
    /// a block that was already answered. [`Self::note_send_failed`] is what
    /// undoes it when the message never reached the air.
    pub fn next_action(&mut self, now_ms: u32) -> Option<Action> {
        if self.status.is_none() {
            // Whatever phase a link drop left behind, nothing moves until this
            // session's STATUS has said which generation it is. And a Pulsar
            // that subscribed us before it had a STATUS to send would otherwise
            // never be asked again, and slot 2 would never appear.
            let due = self
                .asked_at
                .is_none_or(|at| elapsed(at, now_ms) >= STATUS_RETRY_MS);
            if due {
                self.asked_at = Some(now_ms);
                return Some(Action::StatusRequest);
            }
            return None;
        }
        match self.phase {
            Phase::Waiting | Phase::Unserviceable | Phase::Parking => None,
            Phase::Deciding => {
                if self.outstanding.is_some() {
                    return None;
                }
                if self.decide_attempts >= MAX_BLOCK_ATTEMPTS {
                    // A card that will not say what it is is not known to be
                    // ours; parking is what cannot lose anything.
                    self.begin_parking();
                    return None;
                }
                let block = if self.decide_seed.is_none() {
                    SYSTEM_BLOCK
                } else {
                    FAT_BLOCK
                } as u8;
                self.asm.start(block);
                self.outstanding = Some((block, 0));
                self.accrued_at = now_ms;
                self.stats.reads_issued = self.stats.reads_issued.saturating_add(1);
                Some(Action::Read(block))
            }
            Phase::Pulling => {
                if self.outstanding.is_some() || self.completed.is_some() {
                    return None;
                }
                let Some(block) = self.next_wanted() else {
                    return self.finish_pull();
                };
                if self.attempts[block as usize] >= MAX_BLOCK_ATTEMPTS {
                    self.stats.pulls_failed = self.stats.pulls_failed.saturating_add(1);
                    self.leave(Phase::Unserviceable);
                    return None;
                }
                self.asm.start(block);
                self.outstanding = Some((block, 0));
                self.accrued_at = now_ms;
                self.stats.reads_issued = self.stats.reads_issued.saturating_add(1);
                Some(Action::Read(block))
            }
            Phase::Serving => self.next_write(now_ms),
        }
    }

    fn next_write(&mut self, now_ms: u32) -> Option<Action> {
        // The four phases of a staged block go out before anything else: they
        // carry one `seq` and the Pulsar wants them in order.
        if let Some(staged) = self.staged {
            if staged.acked || staged.sent >= PHASES {
                return None;
            }
            self.staged = Some(Staged {
                sent: staged.sent.saturating_add(1),
                at: now_ms,
                ..staged
            });
            return Some(Action::WritePhase {
                block: staged.block,
                phase: staged.sent,
                seq: staged.seq,
            });
        }
        // The in-flight rule: never more outstanding than the Pulsar's last
        // `queue_free`. **v302 reports 0** — it serves reads and has no write
        // path — so this alone stops a save being thrown at a Pulsar that
        // cannot take it, with no version check anywhere.
        let free = usize::from(self.status?.queue_free);
        if self.acked_len >= free {
            return None;
        }
        Some(Action::WantBlock)
    }

    /// Undo the bookkeeping for a message that never reached the air.
    pub fn note_send_failed(&mut self, action: &Action) {
        match *action {
            Action::Read(_) => {
                // No attempt is spent: only an answer counts, and a READ that
                // never left is the dongle's trouble, not the block's. It fails
                // when trouble's packet pool is momentarily empty, so three
                // failures in a row would abandon a pull for a millisecond's
                // shortage. The caller backs off before trying again, which is
                // what keeps the retry from being a loop with no await in it.
                self.outstanding = None;
            }
            Action::WritePhase { block, .. } => {
                // A phase that never went out cannot be followed by the next —
                // the Pulsar answers BAD to a phase out of order — so the block
                // starts again from the queue under a fresh `seq`.
                self.staged = None;
                self.mark_requeue(block);
            }
            Action::StatusRequest | Action::WantBlock => {}
        }
    }

    /// The two timeouts. Neither ever gives up on a pull.
    pub fn tick(&mut self, now_ms: u32, re_read_ms: u32, re_write_ms: u32) {
        // The re-READ timer runs only while the Pulsar says it is serving reads.
        // A pull stalled behind a player's thumb is not a lost reply, and this
        // is the whole reason the `idle` flag is on the wire.
        //
        // So it is *idle time* that is compared, not wall clock since the READ
        // went out: measured from the timestamp, thirteen seconds of play made
        // the first idle tick afterwards a timeout, on a read that had been
        // waited on for no time at all.
        self.accrue(now_ms);
        if let Some((_, idle_ms)) = self.outstanding {
            if idle_ms >= re_read_ms {
                // Dropping it is the whole re-READ: the block is still unpulled,
                // so the pull picks it up again and re-arms the assembler where
                // every other READ does. No attempt is spent — a silence says
                // nothing about the block.
                self.outstanding = None;
                self.stats.reads_retried = self.stats.reads_retried.saturating_add(1);
            }
        }
        if let Some(staged) = self.staged {
            if staged.sent >= PHASES && !staged.acked && elapsed(staged.at, now_ms) >= re_write_ms {
                self.staged = None;
                self.mark_requeue(staged.block);
            }
        }
    }

    /// Charge the time since the last call to the outstanding READ, if the
    /// Pulsar was serving reads while it passed.
    fn accrue(&mut self, now_ms: u32) {
        let passed = elapsed(self.accrued_at, now_ms);
        self.accrued_at = now_ms;
        if !self.status.is_some_and(|s| s.idle()) {
            return;
        }
        if let Some((_, idle_ms)) = &mut self.outstanding {
            *idle_ms = idle_ms.saturating_add(passed);
        }
    }

    // ------------------------------------------------------------- the pull --

    fn begin_pull(&mut self, now_ms: u32) {
        let _ = now_ms;
        self.phase = Phase::Pulling;
        self.asm = BlockAssembler::new();
        self.outstanding = None;
        self.completed = None;
        self.pulled = [0; BITMAP_BYTES];
        self.attempts = [0; NUM_BLOCKS as usize];
        self.have_fat = false;
        self.card_seed = None;
        self.our_card = 0;
        self.sent_root = None;
        self.sent_fat_seq = None;
        self.done = 0;
        // Until the FAT is in, the total is the metadata alone; it grows to the
        // real figure the moment block 254 lands.
        self.total = METADATA_BLOCKS;
    }

    /// Every block the FAT claims is in the image. The only place sub-slot 2 is
    /// plugged in.
    fn finish_pull(&mut self) -> Option<Action> {
        if !self.have_fat {
            return None;
        }
        self.phase = Phase::Serving;
        self.served = true;
        self.stats.pulls_done = self.stats.pulls_done.saturating_add(1);
        self.next_write(0)
    }

    /// Pull order: 255 (root), 254 (FAT), the directory, then only the blocks
    /// the FAT says are used. An unused block is never read — it holds nothing,
    /// and reading it would spend a quiet window on 512 bytes nobody will look
    /// at.
    fn next_wanted(&self) -> Option<u8> {
        for block in [SYSTEM_BLOCK, FAT_BLOCK] {
            let block = block as u8;
            if !self.is_pulled(block) {
                return Some(block);
            }
        }
        if !self.have_fat {
            return None;
        }
        let dir_top = FILE_INFO_BLOCK;
        let dir_bottom = dir_top + 1 - NUM_FILE_INFO_BLOCKS;
        for block in (dir_bottom..=dir_top).rev() {
            let block = block as u8;
            if !self.is_pulled(block) {
                return Some(block);
            }
        }
        for block in 0..dir_bottom {
            let block = block as u8;
            if !self.is_pulled(block) && self.fat_used(block) {
                return Some(block);
            }
        }
        None
    }

    /// Whether the FAT claims this block. [`FAT_FREE`] is the only "no"; a
    /// reserved or chained entry is a block with something in it.
    fn fat_used(&self, block: u8) -> bool {
        let at = usize::from(block) * 2;
        let Some(entry) = self.fat.get(at..at + 2) else {
            return false;
        };
        u16::from_le_bytes([entry[0], entry[1]]) != FAT_FREE
    }

    fn pull_total(&self) -> u16 {
        let dir_bottom = FILE_INFO_BLOCK + 1 - NUM_FILE_INFO_BLOCKS;
        let used = (0..dir_bottom).filter(|&b| self.fat_used(b as u8)).count();
        METADATA_BLOCKS.saturating_add(u16::try_from(used).unwrap_or(u16::MAX))
    }

    // ------------------------------------------------------------ bookkeeping --

    const fn bit(block: u8) -> (usize, u8) {
        ((block as usize) / 8, 1u8 << (block % 8))
    }

    fn is_pulled(&self, block: u8) -> bool {
        let (i, m) = Self::bit(block);
        self.pulled[i] & m != 0
    }

    fn mark_pulled(&mut self, block: u8) {
        let (i, m) = Self::bit(block);
        self.pulled[i] |= m;
    }

    fn mark_requeue(&mut self, block: u8) {
        let (i, m) = Self::bit(block);
        self.requeue[i] |= m;
    }

    fn push_acked(&mut self, block: u8, seq: u8) {
        if self.acked_len >= MAX_ACKED {
            // Cannot happen with one block staged at a time, and losing the
            // block silently if it ever does would be a lost save.
            self.mark_requeue(block);
            return;
        }
        self.acked[self.acked_len] = (block, seq);
        self.acked_len += 1;
    }

    /// Everything staged or acked goes back on the caller's queue. Used when the
    /// Pulsar's own queue is known to be gone but the card has not changed.
    fn requeue_unconfirmed(&mut self) {
        if let Some(staged) = self.staged.take() {
            self.mark_requeue(staged.block);
        }
        for i in 0..self.acked_len {
            let block = self.acked[i].0;
            self.mark_requeue(block);
        }
        self.acked_len = 0;
    }

    fn is_requeued(&self, block: u8) -> bool {
        let (i, m) = Self::bit(block);
        self.requeue[i] & m != 0
    }

    /// Take the card away from a pull that has nothing of the console's in it.
    ///
    /// Clears what was owed too, and that is safe only because nothing is:
    /// every path to here is from an image that was never served. One that was
    /// goes to [`Self::begin_parking`] instead.
    fn leave(&mut self, phase: Phase) {
        self.phase = phase;
        self.staged = None;
        self.acked_len = 0;
        self.requeue = [0; BITMAP_BYTES];
        self.outstanding = None;
        self.completed = None;
        self.done = 0;
        self.total = 0;
    }

    /// Stop, keeping everything owed, until the caller has parked it.
    fn begin_parking(&mut self) {
        self.phase = Phase::Parking;
        self.outstanding = None;
        // Phases of it may be on the Pulsar, but it will never be drained now;
        // it is owed like the rest.
        if let Some(staged) = self.staged.take() {
            self.mark_requeue(staged.block);
        }
    }

    fn begin_deciding(&mut self) {
        self.phase = Phase::Deciding;
        self.asm = BlockAssembler::new();
        self.outstanding = None;
        self.decide_seed = None;
        self.decide_attempts = 0;
    }

    /// A fingerprint block of [`Phase::Deciding`] arrived.
    fn decide(&mut self, block: u8) {
        if u16::from(block) == SYSTEM_BLOCK {
            self.decide_seed = Some(fnv1a32(FNV_OFFSET_BASIS, self.asm.block()));
            return;
        }
        let Some(seed) = self.decide_seed else {
            return;
        };
        let card = fnv1a32(seed, self.asm.block());
        if self.is_ours(card) {
            self.back_to_serving();
        } else {
            self.begin_parking();
        }
    }

    /// The card is the one the image was pulled from, as far as this side knows
    /// what that card holds. A reboot, or the same card re-docked (ADR 003 rule
    /// 3): the Pulsar's queue is gone but the image still stands, so whatever
    /// it never confirmed goes again.
    fn back_to_serving(&mut self) {
        self.requeue_unconfirmed();
        self.phase = Phase::Serving;
        self.outstanding = None;
        self.decide_seed = None;
    }

    /// Whether `card` is the fingerprint of the card this image was pulled
    /// from. As confirmed by WRITTENs, or with the newest root and FAT staged
    /// on it — a drain that finished while its WRITTEN was lost still moved the
    /// card on — and any mix of the two, since the root and the FAT drain
    /// separately.
    fn is_ours(&self, card: u32) -> bool {
        if card == 0 {
            return false;
        }
        let root_sent = self.sent_root.map_or(self.conf_root, |(_, h)| h);
        let fat_sent = if self.sent_fat_seq.is_some() {
            &self.sent_fat
        } else {
            &self.conf_fat
        };
        [self.conf_root, root_sent]
            .iter()
            .any(|&root| fnv1a32(root, &self.conf_fat) == card || fnv1a32(root, fat_sent) == card)
    }

    /// An `84 WRITTEN` OK: if it is the root or the FAT, the card has moved on.
    fn confirm(&mut self, block: u8, seq: u8) {
        if u16::from(block) == SYSTEM_BLOCK {
            if let Some((s, h)) = self.sent_root {
                if s == seq {
                    self.conf_root = h;
                    self.sent_root = None;
                }
            }
        } else if u16::from(block) == FAT_BLOCK && self.sent_fat_seq == Some(seq) {
            self.conf_fat = self.sent_fat;
            self.sent_fat_seq = None;
        }
    }

    /// Re-push acked blocks whose `84 WRITTEN` was lost (the shared notification
    /// queue drops its oldest entry when full, found 2026-09-28).
    ///
    /// **Not on `draining` clearing.** The Pulsar sends the STATUS that clears
    /// `draining` *before* the last block's WRITTEN — its message order puts
    /// STATUS ahead of owed WRITTENs — so re-pushing on it would re-push
    /// every last block, and then its re-push, for ever. What does follow the
    /// WRITTEN is the STATUS reporting its slot free again: a slot is freed
    /// only once its WRITTEN has gone out. So `queue_free` back at the most
    /// this generation has seen, with nothing draining, means every WRITTEN the
    /// Pulsar owed has been sent, and one still awaited here was lost on the
    /// way. A capacity learnt low only makes this fire early, and the cost of
    /// that is one block written twice.
    fn recover_lost_written(&mut self, status: Status) {
        if status.draining()
            || status.queue_free == 0
            || status.queue_free < self.max_free
            || self.acked_len == 0
        {
            return;
        }
        let lost = u32::try_from(self.acked_len).unwrap_or(u32::MAX);
        self.stats.writtens_lost = self.stats.writtens_lost.saturating_add(lost);
        for i in 0..self.acked_len {
            let block = self.acked[i].0;
            self.mark_requeue(block);
        }
        self.acked_len = 0;
    }
}

/// How long to wait for a `83 STATUS` before asking for one again.
const STATUS_RETRY_MS: u32 = 2_000;

/// Milliseconds from `then` to `now`, wrapping-safe: both are truncated clocks,
/// and the subtraction is correct across the wrap that a comparison is not.
const fn elapsed(then: u32, now: u32) -> u32 {
    now.wrapping_sub(then)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vmu::{format_image, MEMORY_BYTES};
    use crate::vmu_link::{flags, PROTO_VERSION};

    const ROOT: u8 = SYSTEM_BLOCK as u8;
    const FAT: u8 = FAT_BLOCK as u8;

    fn status(epoch: u32, card: u32, queue_free: u8) -> Status {
        Status {
            proto: PROTO_VERSION,
            flags: flags::VMU_PRESENT | flags::ENABLED | flags::IDLE,
            queue_free,
            epoch,
            card,
        }
    }

    /// A STATUS from a Pulsar that has a block of ours staged: `draining`, and
    /// one slot short. What a real one reports while a WRITTEN is still owed;
    /// [`status`] with every slot free says there is none.
    fn draining(epoch: u32, card: u32, queue_free: u8) -> Status {
        Status {
            flags: flags::VMU_PRESENT | flags::ENABLED | flags::IDLE | flags::DRAINING,
            ..status(epoch, card, queue_free)
        }
    }

    /// A formatted card, which is what a pull actually walks.
    fn formatted() -> [u8; MEMORY_BYTES] {
        let mut image = [0u8; MEMORY_BYTES];
        format_image(&mut image);
        image
    }

    fn block_of(image: &[u8; MEMORY_BYTES], block: u8) -> [u8; BYTES_PER_BLOCK] {
        *crate::vmu::block(image, u16::from(block))
    }

    /// Answer whatever READ is outstanding out of `image`, and hand the block
    /// to the caller as `card.rs` does. Returns the block answered.
    fn answer(io: &mut LinkIo, image: &[u8; MEMORY_BYTES], now: u32) -> Option<u8> {
        let Some(Action::Read(block)) = io.next_action(now) else {
            return None;
        };
        let data = block_of(image, block);
        for phase in 0..PHASES {
            let mut msg = [0u8; crate::vmu_link::MSG_MAX];
            msg[0] = crate::vmu_link::up::DATA;
            msg[1] = block;
            msg[2] = phase;
            msg[3] = result::OK;
            msg[4..].copy_from_slice(write_phase(&data, phase));
            io.apply(&Up::parse(&msg).expect("well-formed"), now);
        }
        // The caller always drains the completed block into its image.
        let _ = io.take_completed();
        Some(block)
    }

    /// Run a whole pull. Returns the blocks read, in order.
    fn pull(io: &mut LinkIo, image: &[u8; MEMORY_BYTES]) -> heapless_vec::Blocks {
        let mut seen = heapless_vec::Blocks::new();
        for step in 0..1_000u32 {
            match answer(io, image, step) {
                Some(block) => seen.push(block),
                None => break,
            }
        }
        seen
    }

    /// A tiny growable block list, so the tests do not need a dependency the
    /// codec deliberately does not have.
    mod heapless_vec {
        pub struct Blocks {
            pub items: [u8; 256],
            pub len: usize,
        }
        impl Blocks {
            pub const fn new() -> Self {
                Self {
                    items: [0; 256],
                    len: 0,
                }
            }
            pub fn push(&mut self, b: u8) {
                if self.len < self.items.len() {
                    self.items[self.len] = b;
                    self.len += 1;
                }
            }
            pub fn as_slice(&self) -> &[u8] {
                &self.items[..self.len]
            }
        }
    }

    // ----------------------------------------------------------- the pull --

    #[test]
    fn nothing_happens_before_a_status() {
        let mut io = LinkIo::new();
        assert_eq!(io.phase(), Phase::Waiting);
        assert!(!io.wants_present());
        // The first call asks, and does not ask again immediately.
        assert_eq!(io.next_action(0), Some(Action::StatusRequest));
        assert_eq!(io.next_action(1), None);
        // A Pulsar that never answers is asked again rather than waited on.
        assert_eq!(io.next_action(STATUS_RETRY_MS), Some(Action::StatusRequest));
    }

    #[test]
    fn the_pull_runs_root_then_fat_then_directory_then_used_blocks() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(7, 0, 0)), 0);
        assert_eq!(io.phase(), Phase::Pulling);

        let seen = pull(&mut io, &image);
        let blocks = seen.as_slice();
        assert_eq!(
            &blocks[..2],
            &[ROOT, FAT],
            "root seeds the fingerprint first"
        );
        // Then the directory, downwards from 253, which is its chain order.
        let dir: heapless_vec::Blocks = {
            let mut b = heapless_vec::Blocks::new();
            for n in ((FILE_INFO_BLOCK + 1 - NUM_FILE_INFO_BLOCKS)..=FILE_INFO_BLOCK).rev() {
                b.push(n as u8);
            }
            b
        };
        assert_eq!(&blocks[2..2 + dir.len], dir.as_slice());

        // A formatted card has no user blocks allocated, so the pull is exactly
        // the metadata — and it completes.
        assert_eq!(blocks.len(), usize::from(METADATA_BLOCKS));
        assert_eq!(io.phase(), Phase::Serving);
        assert!(io.wants_present(), "slot 2 goes in only now");
        assert_eq!(io.stats().pulls_done, 1);
    }

    #[test]
    fn slot_two_is_not_exposed_part_way_through_a_pull() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        for step in 0..3u32 {
            assert!(!io.wants_present(), "step {step}");
            answer(&mut io, &image, step);
        }
        assert!(!io.wants_present());
    }

    #[test]
    fn an_allocated_block_is_pulled_and_a_free_one_is_not() {
        let mut image = formatted();
        // Chain one user block into the FAT, as a save would.
        let fat = crate::vmu::block_mut(&mut image, FAT_BLOCK);
        fat[10 * 2..10 * 2 + 2].copy_from_slice(&crate::vmu::FAT_END.to_le_bytes());

        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        let seen = pull(&mut io, &image);
        assert!(seen.as_slice().contains(&10), "block 10 is allocated");
        assert!(!seen.as_slice().contains(&11), "block 11 is free");
        assert_eq!(seen.len, usize::from(METADATA_BLOCKS) + 1);
    }

    #[test]
    fn the_fingerprint_is_root_then_fat_in_image_order() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        pull(&mut io, &image);
        let want = crate::vmu_link::fingerprint(&block_of(&image, ROOT), &block_of(&image, FAT));
        assert_eq!(io.our_card(), want);
    }

    /// The safe end of an unreadable block: the pull is abandoned, not patched
    /// with zeros and handed to the console as a card.
    #[test]
    fn a_block_that_will_not_read_abandons_the_pull() {
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        for _ in 0..MAX_BLOCK_ATTEMPTS {
            let Some(Action::Read(block)) = io.next_action(0) else {
                panic!("a pull reads")
            };
            io.apply(
                &Up::Data {
                    block,
                    phase: 0,
                    result: result::FAILED,
                    data: None,
                },
                0,
            );
        }
        assert_eq!(io.next_action(0), None);
        assert_eq!(io.phase(), Phase::Unserviceable);
        assert!(!io.wants_present());
        assert_eq!(io.stats().pulls_failed, 1);
    }

    /// `DISCARDED` is the generation talking, not the block, so it must not
    /// spend one of the block's three lives — or an undock would abandon the
    /// pull for the wrong reason.
    #[test]
    fn a_discarded_reply_does_not_spend_an_attempt() {
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        for _ in 0..MAX_BLOCK_ATTEMPTS * 2 {
            let Some(Action::Read(block)) = io.next_action(0) else {
                panic!("still pulling")
            };
            io.apply(
                &Up::Data {
                    block,
                    phase: 0,
                    result: result::DISCARDED,
                    data: None,
                },
                0,
            );
        }
        assert_eq!(io.phase(), Phase::Pulling, "still trying, not abandoned");
        assert_eq!(io.stats().pulls_failed, 0);
    }

    /// The case a review of the Pulsar side found by hand: the card leaves
    /// between a block and its last phase. The link must not sit waiting for a
    /// fourth phase that is never coming.
    #[test]
    fn a_generation_change_mid_reply_answers_the_block() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        let Some(Action::Read(block)) = io.next_action(0) else {
            panic!("a pull reads")
        };
        // Two phases, then the card goes.
        let data = block_of(&image, block);
        for phase in 0..2u8 {
            io.apply(
                &Up::Data {
                    block,
                    phase,
                    result: result::OK,
                    data: Some(write_phase(&data, phase)),
                },
                0,
            );
        }
        io.apply(
            &Up::Data {
                block,
                phase: 2,
                result: result::DISCARDED,
                data: None,
            },
            1,
        );
        // A new generation with no card: the slot goes, and the half block with
        // it. Nothing is left outstanding.
        io.apply(
            &Up::Status(Status {
                flags: flags::ENABLED,
                card: 0,
                ..status(2, 0, 0)
            }),
            2,
        );
        assert_eq!(io.phase(), Phase::Unserviceable);
        assert!(!io.wants_present());
        assert_eq!(io.next_action(3), None);

        // And when the card comes back, the pull starts clean from the root.
        io.apply(&Up::Status(status(3, 0, 0)), 4);
        assert_eq!(io.phase(), Phase::Pulling);
        assert_eq!(io.next_action(5), Some(Action::Read(ROOT)));
    }

    #[test]
    fn a_lost_reply_is_re_read_but_only_while_the_pad_is_idle() {
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        assert_eq!(io.next_action(0), Some(Action::Read(ROOT)));

        // Not idle: the pull is stalled behind a thumb, and must not be retried.
        io.apply(
            &Up::Status(Status {
                flags: flags::VMU_PRESENT | flags::ENABLED,
                ..status(1, 0, 0)
            }),
            1,
        );
        io.tick(100_000, 13_000, 5_000);
        assert_eq!(io.next_action(100_000), None, "still outstanding");
        assert_eq!(io.stats().reads_retried, 0);

        // Idle again, and past the timeout: the same block is read again.
        io.apply(&Up::Status(status(1, 0, 0)), 100_001);
        io.tick(200_000, 13_000, 5_000);
        assert_eq!(io.stats().reads_retried, 1);
        assert_eq!(io.next_action(200_000), Some(Action::Read(ROOT)));
    }

    /// The progress drives the Pulsar's loading screen, so it has to be there
    /// for the whole pull, a pad in use included, and gone when slot 2 is up.
    #[test]
    fn progress_runs_with_the_pull_and_no_longer() {
        let image = formatted();
        let mut io = LinkIo::new();
        assert_eq!(io.progress(), None, "no status: nothing to say yet");

        io.apply(&Up::Status(status(1, 0, 0)), 0);
        assert_eq!(io.progress(), Some((0, METADATA_BLOCKS)));

        // A pad in use holds the reads back; the bar waits.
        io.apply(
            &Up::Status(Status {
                flags: flags::VMU_PRESENT | flags::ENABLED,
                ..status(1, 0, 0)
            }),
            1,
        );
        assert_eq!(io.progress(), Some((0, METADATA_BLOCKS)));

        io.apply(&Up::Status(status(1, 0, 0)), 2);
        pull(&mut io, &image);
        assert!(io.wants_present());
        assert_eq!(io.progress(), None);
    }

    /// The clock is truncated, so the timeouts have to survive its wrap.
    #[test]
    fn the_timeouts_survive_the_clock_wrapping() {
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), u32::MAX - 1_000);
        assert_eq!(io.next_action(u32::MAX - 1_000), Some(Action::Read(ROOT)));
        // 2,000 ms later, which is 1,000 past the wrap.
        io.tick(1_000, 13_000, 5_000);
        assert_eq!(io.stats().reads_retried, 0, "only 2 s have passed");
        io.tick(13_000, 13_000, 5_000);
        assert_eq!(io.stats().reads_retried, 1);
    }

    /// Thirteen seconds of play is not thirteen seconds of
    /// waiting: the first idle tick after it must not be a timeout.
    #[test]
    fn time_spent_busy_is_not_charged_to_the_read() {
        let busy = Status {
            flags: flags::VMU_PRESENT | flags::ENABLED,
            ..status(1, 0, 0)
        };
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        assert_eq!(io.next_action(0), Some(Action::Read(ROOT)));

        // 6 s idle, then a minute of play, then idle again.
        io.tick(6_000, 13_000, 5_000);
        io.apply(&Up::Status(busy), 6_000);
        io.tick(66_000, 13_000, 5_000);
        io.apply(&Up::Status(status(1, 0, 0)), 66_000);
        io.tick(66_250, 13_000, 5_000);
        assert_eq!(io.stats().reads_retried, 0, "6.25 s idle so far, not 66");

        // The other 7 s of idle, and only then.
        io.tick(72_999, 13_000, 5_000);
        assert_eq!(io.stats().reads_retried, 0);
        io.tick(73_000, 13_000, 5_000);
        assert_eq!(io.stats().reads_retried, 1);
    }

    /// A silence says nothing about the block, so it cannot spend the budget
    /// that `DATA FAILED` is counted against — or a player who pauses often
    /// enough ends a pull that never once failed.
    #[test]
    fn lost_replies_never_abandon_the_pull() {
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        let mut now = 0u32;
        for _ in 0..u32::from(MAX_BLOCK_ATTEMPTS) * 4 {
            assert_eq!(io.next_action(now), Some(Action::Read(ROOT)));
            now += 13_000;
            io.tick(now, 13_000, 5_000);
        }
        assert_eq!(io.phase(), Phase::Pulling);
        assert_eq!(io.stats().pulls_failed, 0);
        assert_eq!(io.stats().reads_retried, u32::from(MAX_BLOCK_ATTEMPTS) * 4);
    }

    /// A reply that has started arriving is not a lost reply.
    #[test]
    fn a_phase_arriving_restarts_the_wait() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        assert_eq!(io.next_action(0), Some(Action::Read(ROOT)));
        io.tick(12_000, 13_000, 5_000);
        io.apply(
            &Up::Data {
                block: ROOT,
                phase: 0,
                result: result::OK,
                data: Some(write_phase(&block_of(&image, ROOT), 0)),
            },
            12_000,
        );
        io.tick(14_000, 13_000, 5_000);
        assert_eq!(io.stats().reads_retried, 0);
    }

    // ---------------------------------------------------------- the writes --

    /// The v302 Pulsar: reads work, `queue_free` is 0. Not one byte of a save
    /// may go out, and it must be the in-flight rule that stops it.
    #[test]
    fn nothing_is_written_to_a_pulsar_with_no_room() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        pull(&mut io, &image);
        assert_eq!(io.phase(), Phase::Serving);
        assert_eq!(io.next_action(0), None, "queue_free 0 means nothing");
    }

    fn serving(queue_free: u8) -> (LinkIo, [u8; MEMORY_BYTES]) {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, queue_free)), 0);
        pull(&mut io, &image);
        assert_eq!(io.phase(), Phase::Serving);
        (io, image)
    }

    #[test]
    fn a_queued_block_goes_out_as_four_phases_under_one_seq() {
        let (mut io, image) = serving(4);
        assert_eq!(io.next_action(0), Some(Action::WantBlock));
        let data = block_of(&image, 40);
        io.stage(40, &data, 0);

        let mut seqs = [0u8; PHASES as usize];
        for phase in 0..PHASES {
            let Some(Action::WritePhase {
                block,
                phase: p,
                seq,
            }) = io.next_action(0)
            else {
                panic!("phase {phase} should go out")
            };
            assert_eq!((block, p), (40, phase), "in order");
            assert_eq!(io.staged_phase(p)[..], write_phase(&data, p)[..]);
            seqs[phase as usize] = seq;
        }
        assert!(seqs.iter().all(|&s| s == seqs[0]), "one seq per block");
        // Nothing more until it is acked.
        assert_eq!(io.next_action(0), None);
    }

    #[test]
    fn a_block_is_pushed_only_when_written_says_it_is_on_the_card() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: 40,
                seq,
                result: result::OK,
            },
            0,
        );
        assert_eq!(io.stats().blocks_pushed, 0, "ack is not on the card");
        io.apply(
            &Up::Written {
                block: 40,
                seq,
                result: result::OK,
            },
            0,
        );
        assert_eq!(io.stats().blocks_pushed, 1);
        assert_eq!(io.take_requeued(), None, "nothing to retry");
    }

    #[test]
    fn a_superseded_written_is_not_a_loss_and_not_a_push() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: 40,
                seq,
                result: result::OK,
            },
            0,
        );
        io.apply(
            &Up::Written {
                block: 40,
                seq,
                result: result::SUPERSEDED,
            },
            0,
        );
        assert_eq!(io.stats().blocks_superseded, 1);
        assert_eq!(io.stats().blocks_pushed, 0);
        assert_eq!(io.take_requeued(), None, "the newer seq carries it");
    }

    #[test]
    fn a_refused_ack_puts_the_block_back() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: 40,
                seq,
                result: result::FULL,
            },
            0,
        );
        assert_eq!(io.take_requeued(), Some(40));
        assert_eq!(io.take_requeued(), None);
    }

    #[test]
    fn an_unacked_block_is_queued_again_after_the_write_timeout() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        for _ in 0..PHASES {
            io.next_action(0);
        }
        io.tick(4_000, 13_000, 5_000);
        assert_eq!(io.take_requeued(), None, "not yet");
        io.tick(5_000, 13_000, 5_000);
        assert_eq!(io.take_requeued(), Some(40));
    }

    /// A READ that never left costs the block nothing, however often it fails:
    /// a local shortage must not abandon the pull.
    #[test]
    fn a_read_that_does_not_go_out_spends_no_attempt() {
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        for _ in 0..10 * MAX_BLOCK_ATTEMPTS {
            let action = io.next_action(0).expect("the read again");
            assert_eq!(action, Action::Read(ROOT));
            io.note_send_failed(&action);
        }
        assert_eq!(io.phase(), Phase::Pulling);
        assert_eq!(io.stats().pulls_failed, 0);
    }

    /// A phase that never reached the air cannot be followed by the next: the
    /// Pulsar answers BAD to a phase out of order, so the whole block restarts.
    #[test]
    fn a_write_that_does_not_go_out_restarts_the_block() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        let action = io.next_action(0).expect("a phase");
        io.note_send_failed(&action);
        assert_eq!(io.take_requeued(), Some(40));
        assert_eq!(io.next_action(0), Some(Action::WantBlock), "room again");
    }

    // ------------------------------------------------------- the generations --

    /// Same epoch across a reconnect: nothing was lost, and nothing is re-sent.
    #[test]
    fn an_unchanged_epoch_re_pushes_nothing() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: 40,
                seq,
                result: result::OK,
            },
            0,
        );
        io.apply(&Up::Status(draining(1, io.our_card(), 3)), 1);
        assert_eq!(io.take_requeued(), None, "its WRITTEN is still coming");
        assert!(io.wants_present());
    }

    /// New epoch, same card: the Pulsar rebooted with the card still in. The
    /// image is good; what it never confirmed goes again.
    #[test]
    fn a_new_epoch_with_our_card_re_pushes_the_unconfirmed() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: 40,
                seq,
                result: result::OK,
            },
            0,
        );
        let ours = io.our_card();
        io.apply(&Up::Status(status(2, ours, 4)), 1);
        assert_eq!(io.take_requeued(), Some(40));
        assert!(io.wants_present(), "same card, so the image still stands");
        assert_eq!(io.phase(), Phase::Serving);
    }

    /// New epoch, a different card: the image is about a card that has gone.
    /// Park what it owes, then re-pull before the console sees anything.
    #[test]
    fn a_new_epoch_with_another_card_parks_then_re_pulls() {
        let (mut io, _image) = serving(4);
        assert!(io.wants_present());
        io.apply(&Up::Status(status(2, 0xDEAD_BEEF, 4)), 1);
        assert_eq!(io.phase(), Phase::Parking);
        assert!(!io.wants_present(), "slot 2 goes before anything else");
        assert_eq!(io.stats().generation_changes, 1);
        io.park_done(2);
        assert_eq!(io.phase(), Phase::Pulling);
        assert_eq!(io.next_action(3), Some(Action::Read(ROOT)));
    }

    /// `card` is 0 until something has read both fingerprint blocks — and on
    /// the Pulsar that something is this side. So it is read here, into
    /// scratch, and never into the image.
    #[test]
    fn a_new_epoch_with_an_unknown_card_reads_its_fingerprint_into_scratch() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        let pulled = io.stats().blocks_pulled;
        io.apply(&Up::Status(status(2, 0, 4)), 1);
        assert_eq!(io.phase(), Phase::Deciding);
        assert!(!io.wants_present());
        assert_eq!(answer(&mut io, &image, 2), Some(ROOT));
        assert!(io.take_completed().is_none(), "never into the image");
        assert_eq!(answer(&mut io, &image, 3), Some(FAT));
        assert_eq!(io.stats().blocks_pulled, pulled, "not a pull");
        assert_eq!(io.phase(), Phase::Serving, "the same card");
        assert_eq!(
            io.take_requeued(),
            Some(40),
            "its queue went; ours goes again"
        );
    }

    #[test]
    fn an_unknown_card_that_reads_as_another_parks() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        let mut other = image;
        crate::vmu::block_mut(&mut other, SYSTEM_BLOCK)[100] ^= 0xFF;
        io.apply(&Up::Status(status(2, 0, 4)), 1);
        answer(&mut io, &other, 2);
        answer(&mut io, &other, 3);
        assert!(io.wants_park());
        assert!(io.owed().contains(40));
    }

    /// A re-dock mid-drain: the save had partly drained — its FAT is on the
    /// card — when the VMU was swapped out and back. The card's fingerprint is no
    /// longer the pull's, and it is still ours.
    #[test]
    fn a_re_docked_card_whose_fat_has_drained_is_still_ours() {
        let (mut io, mut image) = serving(4);
        let mut fat = block_of(&image, FAT);
        fat[0] = 0xFA;
        fat[1] = 0xFF;
        *crate::vmu::block_mut(&mut image, FAT_BLOCK) = fat;
        io.next_action(0);
        io.stage(FAT, &fat, 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: FAT,
                seq,
                result: result::OK,
            },
            0,
        );
        io.apply(
            &Up::Written {
                block: FAT,
                seq,
                result: result::OK,
            },
            0,
        );
        acked_unwritten(&mut io, &image);
        io.link_down();
        io.apply(&Up::Status(status(2, 0, 4)), 100);
        answer(&mut io, &image, 101);
        answer(&mut io, &image, 102);
        assert_eq!(io.phase(), Phase::Serving, "ours, FAT and all");
        assert_eq!(io.take_requeued(), Some(40));
    }

    /// The same, with the FAT's WRITTEN lost on the way: the card moved on all
    /// the same.
    #[test]
    fn a_drained_fat_whose_written_was_lost_is_still_ours() {
        let (mut io, mut image) = serving(4);
        let mut fat = block_of(&image, FAT);
        fat[0] = 0xFA;
        fat[1] = 0xFF;
        *crate::vmu::block_mut(&mut image, FAT_BLOCK) = fat;
        io.next_action(0);
        io.stage(FAT, &fat, 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: FAT,
                seq,
                result: result::OK,
            },
            0,
        );
        io.apply(&Up::Status(status(2, 0, 4)), 100);
        answer(&mut io, &image, 101);
        answer(&mut io, &image, 102);
        assert_eq!(io.phase(), Phase::Serving);
        assert_eq!(io.take_requeued(), Some(FAT), "and it goes again");
    }

    /// Undocked with writes owed: nothing will drain them, so they park.
    #[test]
    fn an_undock_with_writes_owed_parks() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        io.apply(
            &Up::Status(Status {
                flags: flags::ENABLED,
                ..status(2, 0, 0)
            }),
            1,
        );
        assert!(io.wants_park());
        io.park_done(2);
        assert_eq!(io.phase(), Phase::Unserviceable, "no card to pull");
        assert!(io.owed().is_empty());
    }

    /// Held — slot 1 full — and then the card comes back. Its writes go
    /// through as if the link had only dropped (ADR 003 rule 3).
    #[test]
    fn a_held_park_is_undone_by_the_card_coming_back() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        io.apply(&Up::Status(status(2, 0xDEAD_BEEF, 4)), 1);
        assert!(io.wants_park());
        // The caller could not park; later the old card is docked again.
        io.apply(&Up::Status(status(3, 0, 4)), 50);
        assert_eq!(io.phase(), Phase::Deciding);
        answer(&mut io, &image, 51);
        answer(&mut io, &image, 52);
        assert_eq!(io.phase(), Phase::Serving);
        assert!(io.wants_present());
        assert_eq!(io.take_requeued(), Some(40));
        io.park_done(53);
        assert_eq!(io.phase(), Phase::Serving, "a stale park_done is ignored");
    }

    /// A pull that never finished has nothing of the console's in it: another
    /// card just starts it again.
    #[test]
    fn an_unserved_image_is_not_parked() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 4)), 0);
        answer(&mut io, &image, 0);
        io.apply(&Up::Status(status(2, 0, 4)), 1);
        assert_eq!(io.phase(), Phase::Pulling);
        assert_eq!(io.next_action(2), Some(Action::Read(ROOT)));
    }

    #[test]
    fn a_card_that_will_not_say_what_it_is_parks() {
        let (mut io, _image) = serving(4);
        io.apply(&Up::Status(status(2, 0, 4)), 1);
        for _ in 0..MAX_BLOCK_ATTEMPTS {
            assert_eq!(io.next_action(2), Some(Action::Read(ROOT)));
            let mut msg = [0u8; crate::vmu_link::TERMINAL_LEN];
            msg[0] = crate::vmu_link::up::DATA;
            msg[1] = ROOT;
            msg[3] = result::FAILED;
            io.apply(&Up::parse(&msg).expect("well-formed"), 2);
        }
        assert_eq!(io.next_action(3), None);
        assert!(io.wants_park());
    }

    // ------------------------------------------------------- a lost WRITTEN --

    /// The Pulsar sends the STATUS that clears `draining` before the last
    /// WRITTEN, so that STATUS alone must not re-push anything.
    #[test]
    fn draining_clearing_is_not_a_lost_written() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        // One slot still holds the WRITTEN: queue_free one short.
        io.apply(
            &Up::Status(Status {
                flags: flags::VMU_PRESENT | flags::ENABLED | flags::IDLE,
                ..status(1, 0, 3)
            }),
            1,
        );
        assert_eq!(io.take_requeued(), None);
        io.apply(
            &Up::Written {
                block: 40,
                seq: 1,
                result: result::OK,
            },
            2,
        );
        io.apply(&Up::Status(status(1, 0, 4)), 3);
        assert_eq!(io.take_requeued(), None, "confirmed, nothing lost");
        assert_eq!(io.stats().writtens_lost, 0);
    }

    #[test]
    fn every_slot_free_with_a_block_unconfirmed_re_pushes_it() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        io.apply(&Up::Status(status(1, 0, 3)), 1);
        // The WRITTEN went out here and was lost, then the slot freed.
        io.apply(&Up::Status(status(1, 0, 4)), 3);
        assert_eq!(io.take_requeued(), Some(40));
        assert_eq!(io.stats().writtens_lost, 1);
        assert!(io.owed().is_empty(), "nothing left waiting on it");
    }

    #[test]
    fn a_draining_pulsar_is_not_short_a_written() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        io.apply(
            &Up::Status(Status {
                flags: flags::VMU_PRESENT | flags::ENABLED | flags::DRAINING,
                ..status(1, 0, 4)
            }),
            1,
        );
        assert_eq!(io.take_requeued(), None);
    }

    // ------------------------------------------------------ across a link drop --
    //
    // The three tests above keep one machine and hand it a STATUS, which is the
    // rule. These are the lifecycle the firmware actually has — the link goes,
    // the session is torn down, another one subscribes — and the firmware was first
    // written building a new machine at that point, so that
    // none of the rule could ever apply.

    /// Stage block 40 and have it acked but not written.
    fn acked_unwritten(io: &mut LinkIo, image: &[u8; MEMORY_BYTES]) {
        io.next_action(0);
        io.stage(40, &block_of(image, 40), 0);
        let mut seq = 0;
        for _ in 0..PHASES {
            if let Some(Action::WritePhase { seq: s, .. }) = io.next_action(0) {
                seq = s;
            }
        }
        io.apply(
            &Up::Ack {
                block: 40,
                seq,
                result: result::OK,
            },
            0,
        );
    }

    #[test]
    fn a_link_drop_hides_the_slot_and_sends_nothing_but_a_status_request() {
        let (mut io, _image) = serving(4);
        io.link_down();
        assert!(!io.wants_present(), "a save now would have nowhere to go");
        assert!(!io.wants_park(), "and what is queued is kept");
        assert_eq!(io.phase(), Phase::Serving, "the image still stands");
        assert_eq!(io.next_action(10), Some(Action::StatusRequest));
        assert_eq!(
            io.next_action(11),
            None,
            "no writes to a link not yet known"
        );
    }

    #[test]
    fn a_reconnect_in_the_same_epoch_puts_the_slot_back_without_a_pull() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        let reads = io.stats().reads_issued;
        io.link_down();
        io.apply(&Up::Status(draining(1, io.our_card(), 3)), 100);
        assert!(io.wants_present());
        assert!(!io.wants_park());
        assert_eq!(io.take_requeued(), None, "its WRITTEN is still coming");
        assert_eq!(io.next_action(101), Some(Action::WantBlock));
        assert_eq!(io.stats().reads_issued, reads, "nothing was re-read");
    }

    /// The other half of "nothing was lost": a block the Pulsar drained while
    /// the link was down is confirmed by a WRITTEN that arrives after it comes
    /// back. There is no timeout on an acked block — only WRITTEN says "on the
    /// card" — so the Pulsar owes this one however late, and this side must
    /// still be holding the record when it comes.
    #[test]
    fn a_written_that_arrives_after_a_reconnect_still_confirms_the_block() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        io.link_down();
        io.apply(&Up::Status(draining(1, io.our_card(), 3)), 100);
        io.apply(
            &Up::Written {
                block: 40,
                seq: 1,
                result: result::OK,
            },
            101,
        );
        assert_eq!(io.stats().blocks_pushed, 1);
        assert_eq!(io.take_requeued(), None);
    }

    /// What today's Pulsar does at every reconnect: it seeds a new epoch per
    /// session. Same card, so the image stands and the unconfirmed go again —
    /// including the block that was on the air when the link went.
    #[test]
    fn a_reconnect_in_a_new_epoch_with_our_card_re_pushes_the_unconfirmed() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        io.next_action(0);
        io.stage(41, &block_of(&image, 41), 0);
        io.next_action(0); // one phase of four out
        let ours = io.our_card();
        io.link_down();
        io.apply(&Up::Status(status(2, ours, 4)), 100);
        assert!(io.wants_present(), "same card, so the image still stands");
        assert!(!io.wants_park());
        assert_eq!(io.take_requeued(), Some(40));
        assert_eq!(io.take_requeued(), Some(41));
        assert_eq!(io.take_requeued(), None);
    }

    /// ADR 003: the writes owed to a card that has gone are parked, never
    /// dropped, and nothing is re-pulled over the image until they are.
    #[test]
    fn a_reconnect_with_another_card_parks_before_it_re_pulls() {
        let (mut io, image) = serving(4);
        acked_unwritten(&mut io, &image);
        io.link_down();
        io.apply(&Up::Status(status(2, 0xDEAD_BEEF, 4)), 100);
        assert!(io.wants_park());
        assert!(!io.wants_present());
        assert!(io.owed().contains(40), "the acked block is owed");
        assert_eq!(io.next_action(101), None, "not a READ before the park");
        assert_eq!(io.take_requeued(), None);

        io.park_done(102);
        assert!(!io.wants_park());
        assert!(io.owed().is_empty(), "it lives in slot 1 now");
        assert_eq!(io.next_action(103), Some(Action::Read(ROOT)));
        assert_eq!(io.stats().parks, 1);
    }

    /// Two minutes of cumulative idle is too much to pay twice for a dropped
    /// link: same epoch, so what was pulled is still true.
    #[test]
    fn a_pull_interrupted_by_a_link_drop_carries_on() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        answer(&mut io, &image, 0);
        answer(&mut io, &image, 1);
        let Some(Action::Read(in_flight)) = io.next_action(2) else {
            panic!("a pull reads")
        };
        io.link_down();
        assert_eq!(io.progress(), None, "no bar for a pull that is not running");
        io.apply(&Up::Status(status(1, 0, 0)), 100);
        assert_eq!(io.progress(), Some((2, METADATA_BLOCKS)));
        assert_eq!(io.next_action(101), Some(Action::Read(in_flight)));
    }

    #[test]
    fn the_setting_being_off_takes_the_card_away() {
        let (mut io, _image) = serving(4);
        io.apply(
            &Up::Status(Status {
                flags: flags::VMU_PRESENT,
                ..status(1, 0, 4)
            }),
            1,
        );
        assert_eq!(io.phase(), Phase::Parking, "a served image parks first");
        assert!(!io.wants_present());
        assert_eq!(io.next_action(2), None);
        io.park_done(3);
        assert_eq!(io.phase(), Phase::Unserviceable);
        assert_eq!(io.next_action(4), None);
    }

    #[test]
    fn another_protocol_version_is_never_exposed() {
        let mut io = LinkIo::new();
        io.apply(
            &Up::Status(Status {
                proto: PROTO_VERSION + 1,
                ..status(1, 0, 4)
            }),
            0,
        );
        assert_eq!(io.phase(), Phase::Unserviceable);
        assert_eq!(io.next_action(0), None);
    }

    #[test]
    fn progress_is_the_metadata_until_the_fat_says_otherwise() {
        let mut image = formatted();
        let fat = crate::vmu::block_mut(&mut image, FAT_BLOCK);
        for block in 0..5usize {
            fat[block * 2..block * 2 + 2].copy_from_slice(&crate::vmu::FAT_END.to_le_bytes());
        }
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 0)), 0);
        assert_eq!(io.progress(), Some((0, METADATA_BLOCKS)));
        answer(&mut io, &image, 0);
        assert_eq!(io.progress(), Some((1, METADATA_BLOCKS)));
        answer(&mut io, &image, 1);
        assert_eq!(
            io.progress(),
            Some((2, METADATA_BLOCKS + 5)),
            "the FAT grows the total"
        );
        pull(&mut io, &image);
        assert_eq!(io.progress(), None, "no bar once the card is in");
    }

    // ------------------------------------------------------------ the lend --

    /// A served image the link dropped with nothing owed is lent, and the same
    /// generation coming back pulls again rather than serving a microSD bank as
    /// the Pulsar's card.
    #[test]
    fn a_lent_image_is_pulled_again_on_the_same_generation() {
        let (mut io, image) = serving(4);
        let before = io.stats();
        io.link_down();
        assert!(io.lend());
        assert_eq!(io.stats(), before, "the counters stay");
        io.apply(&Up::Status(status(1, io.our_card(), 4)), 10);
        assert_eq!(io.phase(), Phase::Pulling);
        assert!(!io.wants_present());
        pull(&mut io, &image);
        assert!(io.wants_present());
    }

    #[test]
    fn a_shown_image_is_not_lent() {
        let (mut io, _image) = serving(4);
        assert!(!io.lend());
        assert!(io.wants_present(), "nothing changed");
    }

    #[test]
    fn an_image_being_pulled_is_not_lent() {
        let image = formatted();
        let mut io = LinkIo::new();
        io.apply(&Up::Status(status(1, 0, 4)), 0);
        answer(&mut io, &image, 0);
        assert!(!io.lend());
        assert_eq!(io.phase(), Phase::Pulling);
    }

    /// A write staged and never confirmed may be the only copy of a save.
    #[test]
    fn an_image_that_owes_a_write_is_not_lent() {
        let (mut io, image) = serving(4);
        io.next_action(0);
        io.stage(40, &block_of(&image, 40), 0);
        io.link_down();
        assert!(!io.lend());
        assert_eq!(io.take_requeued(), Some(40), "still owed");
    }

    /// No VMU docked: nothing was pulled, so there is nothing to lose.
    #[test]
    fn an_unserviceable_link_lends() {
        let mut io = LinkIo::new();
        io.apply(
            &Up::Status(Status {
                flags: flags::ENABLED | flags::IDLE,
                ..status(1, 0, 4)
            }),
            0,
        );
        assert_eq!(io.phase(), Phase::Unserviceable);
        assert!(io.lend());
        assert_eq!(io.phase(), Phase::Waiting);
    }
}
