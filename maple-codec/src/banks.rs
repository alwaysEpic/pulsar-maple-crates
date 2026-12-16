// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Slot 1's cards on the microSD: which file is which bank, which directory
//! holds them, how the bank chord steps between them, and the flash record that
//! says which one flash is caching.
//!
//! Everything here decides; nothing here touches a card. The firmware's `sd` and
//! `vmu::banks` do the I/O and ask this module what to do.
//!
//! # The layout
//!
//! `/PULSAR/VMU00.BIN` … `VMU09.BIN` are the ten banks, and `/PULSAR/HELD00.BIN`
//! … are cards parked whole when slot 1 had no room for a departed card's saves.
//! Each file is a raw 131072-byte image in VMU-dump order, the format Pico2Maple
//! and VMU Explorer use (idea and format credited in README). Names are 8.3
//! because that is all `embedded-sdmmc` can create.
//!
//! A card that has only `/pico2maple/vmuNN.bin` is used **in place**: those files
//! are the banks, so the card still works back in a Pico2Maple. Held cards always
//! go in `/PULSAR/`, because nothing but a missing `vmuNN.bin` is ever created
//! inside `/pico2maple/`.

use crate::fat::make::{Case, Dir};

/// Banks the chord steps through before the held cards.
pub const BANKS: u8 = 10;
/// `HELD00` … `HELD99`: two digits.
pub const HELD_MAX: u8 = 100;

/// Our directory, as created (8.3, upper case).
pub const PULSAR_DIR: &str = "PULSAR";
/// Pico2Maple's directory. Ten characters, so on the card it has a long name
/// and a mangled short one; it is found by the long name.
pub const PICO2MAPLE_DIR: &str = "pico2maple";

/// One card slot 1 can hold.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    /// `VMUnn.BIN`, `0..BANKS`.
    Bank(u8),
    /// `HELDnn.BIN`, `0..HELD_MAX`.
    Held(u8),
}

/// Which directory holds the banks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Store {
    /// `/PULSAR/`.
    Pulsar,
    /// `/pico2maple/`, used in place.
    Pico2Maple,
}

/// Where the banks are: ours if we have made any, else Pico2Maple's if the
/// card has that directory, else ours (to be created).
#[must_use]
pub const fn choose_store(pulsar_has_banks: bool, pico2maple_exists: bool) -> Store {
    if !pulsar_has_banks && pico2maple_exists {
        Store::Pico2Maple
    } else {
        Store::Pulsar
    }
}

/// Where a mount's missing files go, `(held, banks)`, from the directory
/// clusters the card's scan read: the root's, then `/PULSAR`'s and
/// Pico2Maple's, 0 for a directory the card does not have. Held cards always
/// go in `/PULSAR`, [`Dir::New`] when the plan must make it.
///
/// `None` for a scan that cannot be right, so nothing is planned: `/PULSAR`
/// mounted (`has_pulsar`) with no cluster read for it, where making it would
/// put a second one in the root; Pico2Maple's store with no cluster; either
/// directory at the root's cluster, which is how a fresh card's banks went in
/// the root (2026-10-02 bench).
#[must_use]
pub fn file_dirs(store: Store, has_pulsar: bool, dirs: [u32; 3]) -> Option<(Dir, Dir)> {
    let [root, ours, theirs] = dirs;
    // FAT16's root has no cluster, and 0 is "none".
    if root != 0 && (ours == root || theirs == root) {
        return None;
    }
    let held = match (ours, has_pulsar) {
        (0, true) => return None,
        (0, false) => Dir::New,
        (c, _) => Dir::Cluster(c),
    };
    let banks = match (store, theirs) {
        (Store::Pulsar, _) => held,
        (Store::Pico2Maple, 0) => return None,
        (Store::Pico2Maple, c) => Dir::Cluster(c),
    };
    Some((held, banks))
}

/// How a bank this dongle makes is listed: lower case in Pico2Maple's
/// directory, so `vmu03.bin` sits among its `vmu00.bin` as one of them
/// (2026-10-02 bench: they were `VMU03.BIN`). Ours stay upper case.
#[must_use]
pub const fn bank_case(store: Store) -> Case {
    match store {
        Store::Pico2Maple => Case::Lower,
        Store::Pulsar => Case::Upper,
    }
}

/// An 8.3 name, `NAME.EXT`, as ASCII.
pub type FileName = [u8; 10];

impl Slot {
    /// The file's 8.3 name. Upper case for both stores: FAT compares short
    /// names without case, and Pico2Maple's `vmu00.bin` is stored `VMU00.BIN`.
    /// `Held` always lives in [`PULSAR_DIR`], whatever the store.
    #[must_use]
    pub const fn file_name(self) -> FileName {
        let (stem, n): (&[u8; 4], u8) = match self {
            Slot::Bank(n) => (b"VMU\0", n),
            Slot::Held(n) => (b"HELD", n),
        };
        let mut out = [0u8; 10];
        let mut len = 0;
        while len < 4 && stem[len] != 0 {
            out[len] = stem[len];
            len += 1;
        }
        out[len] = b'0' + n / 10 % 10;
        out[len + 1] = b'0' + n % 10;
        out[len + 2] = b'.';
        out[len + 3] = b'B';
        out[len + 4] = b'I';
        out[len + 5] = b'N';
        out
    }

    /// [`Self::file_name`] as a `&str` over `buf`.
    #[must_use]
    pub fn name_str(self, buf: &mut FileName) -> &str {
        *buf = self.file_name();
        let len = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
        // ASCII by construction.
        core::str::from_utf8(&buf[..len]).unwrap_or("")
    }

    /// Four characters for the panel's diagnostic line: `b3`, `h12`.
    #[must_use]
    pub const fn tag(self) -> (u8, u8) {
        match self {
            Slot::Bank(n) => (b'b', n),
            Slot::Held(n) => (b'h', n),
        }
    }
}

/// Parse a short name as a bank (`VMU00.BIN` … `VMU09.BIN`) or a held card
/// (`HELD00.BIN` …). Case-insensitive; `None` for anything else.
#[must_use]
pub fn parse_name(name: &str) -> Option<Slot> {
    let (stem, rest) = name.split_once('.')?;
    if !rest.eq_ignore_ascii_case("BIN") {
        return None;
    }
    let (prefix, digits) = stem.split_at_checked(stem.len().checked_sub(2)?)?;
    let d = digits.as_bytes();
    if !d.iter().all(u8::is_ascii_digit) {
        return None;
    }
    let n = (d[0] - b'0') * 10 + (d[1] - b'0');
    if prefix.eq_ignore_ascii_case("VMU") && n < BANKS {
        Some(Slot::Bank(n))
    } else if prefix.eq_ignore_ascii_case("HELD") {
        Some(Slot::Held(n))
    } else {
        None
    }
}

/// Which `HELDnn.BIN` exist, one bit each.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HeldSet(u128);

impl HeldSet {
    pub const EMPTY: Self = Self(0);

    pub fn insert(&mut self, n: u8) {
        if n < HELD_MAX {
            self.0 |= 1 << n;
        }
    }

    #[must_use]
    pub const fn contains(self, n: u8) -> bool {
        n < HELD_MAX && self.0 & (1 << n) != 0
    }

    pub fn remove(&mut self, n: u8) {
        if n < HELD_MAX {
            self.0 &= !(1 << n);
        }
    }

    /// The highest number in the set.
    #[must_use]
    pub fn highest(self) -> Option<u8> {
        (0..HELD_MAX).rev().find(|&n| self.contains(n))
    }
}

/// Blank `HELDnn.BIN` kept ready on a mounted card, so a park during play has
/// somewhere to go without creating a file. 512 KiB of card.
pub const HELD_SPARE: u32 = 4;

/// Which blank held file a park writes: the first `free` one past the highest
/// held card, so the numbers read oldest to newest (files carry no real date,
/// there being no clock, so the number is the only order a player has), and
/// failing that the lowest free one. `None` when no blank file is left; the
/// next mount makes more.
#[must_use]
pub fn park_target(cards: HeldSet, free: HeldSet) -> Option<u8> {
    let past = cards.highest().map_or(0, |n| n + 1);
    (past..HELD_MAX)
        .find(|&n| free.contains(n))
        .or_else(|| (0..HELD_MAX).find(|&n| free.contains(n)))
}

/// The held files a mount creates, blank, so [`HELD_SPARE`] free ones are
/// past the highest card. New numbers go past every `HELDnn.BIN` there is,
/// whatever it holds, and stop at `HELD99`. `existing` is every held name on
/// the card, `cards` those holding a card, `free` the whole blank ones.
#[must_use]
pub fn pool_to_create(existing: HeldSet, cards: HeldSet, free: HeldSet) -> HeldSet {
    let past = cards.highest().map_or(0, |n| n + 1);
    let ready = (past..HELD_MAX).filter(|&n| free.contains(n)).count() as u32;
    let mut create = HeldSet::EMPTY;
    let first = existing.highest().map_or(0, |n| n + 1);
    for n in (first..HELD_MAX).take(HELD_SPARE.saturating_sub(ready) as usize) {
        create.insert(n);
    }
    create
}

/// The chord's positions: `0..BANKS` are the banks, `BANKS..` the held
/// numbers, whether or not each held card exists.
pub(crate) const POSITIONS: u16 = BANKS as u16 + HELD_MAX as u16;

/// `slot`'s position in the chord's order. A held card that is current but has
/// vanished still has its position, so the step from it is still well defined.
pub(crate) fn position(slot: Slot) -> u16 {
    match slot {
        Slot::Bank(n) => u16::from(n.min(BANKS - 1)),
        Slot::Held(n) => u16::from(BANKS) + u16::from(n),
    }
}

/// The slot at position `p`, if it exists: every bank does, a held card only
/// when its file is a card.
pub(crate) fn at(p: u16, held: HeldSet) -> Option<Slot> {
    if p < u16::from(BANKS) {
        Some(Slot::Bank(p as u8))
    } else if p < POSITIONS {
        let n = (p - u16::from(BANKS)) as u8;
        held.contains(n).then_some(Slot::Held(n))
    } else {
        None
    }
}

/// The slot the chord lands on from `from`: banks `0..BANKS` in order, then
/// every held card that exists, then round again. `up` is D-pad right.
#[must_use]
pub fn step(from: Slot, up: bool, held: HeldSet) -> Slot {
    let mut p = position(from);
    for _ in 0..POSITIONS {
        p = if up {
            (p + 1) % POSITIONS
        } else {
            (p + POSITIONS - 1) % POSITIONS
        };
        if let Some(s) = at(p, held) {
            return s;
        }
    }
    from
}

// ------------------------------------------------------------ flash record --

/// What the flash sector below the image says about the image: which slot it
/// caches, on which card, and whether it holds writes the card does not.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CacheRecord {
    pub slot: Slot,
    /// The FAT volume serial of the card the slot is on. [`UNKNOWN_SERIAL`]
    /// until a card has been seen.
    pub serial: u32,
    /// Flash has writes the card has not: set before a flash write that the card
    /// did not also take, cleared once the card has them.
    pub flash_newer: bool,
    /// A hash of the card's metadata blocks, taken after this dongle last
    /// wrote them; [`NO_CANARY`] when never taken. The next mount of the
    /// same card compares: equal means nothing else has mounted it since.
    pub canary: u32,
    /// Which of the two flash image slots holds the image: 0 or 1.
    pub image_slot: u8,
    /// The bank last written to the card from flash, until the card's file
    /// has been read back against the flash copy: a card can drop a write it
    /// acknowledged. The copy is in `image_slot` when it is this record's
    /// slot on this record's card, and in the other slot otherwise, which is
    /// why a switch loads the new bank into the other slot.
    pub unconfirmed: Option<Written>,
    /// The player chose the vibration pack for slot 2 over the Pulsar's VMU
    /// (`layout::choice_after`). False, the VMU, until they do.
    pub slot2_pack: bool,
}

/// A bank written to a card: which, and the card's serial.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Written {
    pub slot: Slot,
    pub serial: u32,
}

/// No card seen yet. A real volume serial of zero is possible and is then
/// treated as "not seen", which costs at most one held copy of the image.
pub const UNKNOWN_SERIAL: u32 = 0;
/// No canary taken.
pub const NO_CANARY: u32 = 0;

impl CacheRecord {
    /// What an erased record means: a dongle that ran without an SD (v0.1.0,
    /// or an SD never inserted), whose flash may hold saves no card has.
    pub const ABSENT: Self = Self {
        slot: Slot::Bank(0),
        serial: UNKNOWN_SERIAL,
        flash_newer: true,
        canary: NO_CANARY,
        image_slot: 0,
        unconfirmed: None,
        slot2_pack: false,
    };
}

const MAGIC: [u8; 4] = *b"PMBc";
/// Version 1 had the slot, the serial and the flag; 2 adds the canary, the
/// image slot and the last card write; 3 adds the sequence number that picks
/// the newer of the two copies. An older record still decodes, with the newer
/// fields at their "none" values and sequence 0, so the upgrade keeps the
/// dongle's state. Slot 2's choice came later without a version: it is a bit
/// every version 2 and 3 record wrote as zero and reads past, so a record from
/// before it means the VMU, and firmware from before it still reads this one.
const VERSION: u8 = 3;
const V1_LEN: usize = 4 + 1 + 1 + 1 + 1 + 4 + 4;
const V2_LEN: usize = V1_LEN + 4 + 1 + 1 + 1 + 1 + 4;
pub const RECORD_LEN: usize = V2_LEN + 4;

/// FNV-1a's offset basis: where a hash starts.
pub const FNV1A_BASIS: u32 = 0x811C_9DC5;

/// FNV-1a, as the bond record uses.
#[must_use]
pub fn fnv1a(bytes: &[u8]) -> u32 {
    fnv1a_from(FNV1A_BASIS, bytes)
}

/// FNV-1a continued from `h`: for hashing several pieces as one.
#[must_use]
pub fn fnv1a_from(mut h: u32, bytes: &[u8]) -> u32 {
    for &b in bytes {
        h ^= u32::from(b);
        h = h.wrapping_mul(0x0100_0193);
    }
    h
}

fn slot_bytes(slot: Slot) -> (u8, u8) {
    match slot {
        Slot::Bank(n) => (0, n),
        Slot::Held(n) => (1, n),
    }
}

fn slot_from(kind: u8, n: u8) -> Option<Slot> {
    match (kind, n) {
        (0, n) if n < BANKS => Some(Slot::Bank(n)),
        (1, n) if n < HELD_MAX => Some(Slot::Held(n)),
        _ => None,
    }
}

use crate::fat::u32_at;

impl CacheRecord {
    /// The record as copy `seq` of it: [`newest`] reads the higher one back.
    #[must_use]
    pub fn encode(&self, seq: u32) -> [u8; RECORD_LEN] {
        let mut r = [0u8; RECORD_LEN];
        r[0..4].copy_from_slice(&MAGIC);
        r[4] = VERSION;
        let (kind, n) = slot_bytes(self.slot);
        r[5] = kind;
        r[6] = n;
        r[7] = u8::from(self.flash_newer);
        r[8..12].copy_from_slice(&self.serial.to_le_bytes());
        r[12..16].copy_from_slice(&self.canary.to_le_bytes());
        r[16] = (self.image_slot & 1) | (u8::from(self.slot2_pack) << 1);
        if let Some(w) = self.unconfirmed {
            let (kind, n) = slot_bytes(w.slot);
            r[17] = kind;
            r[18] = n;
            r[19] = 1;
            r[20..24].copy_from_slice(&w.serial.to_le_bytes());
        }
        r[24..28].copy_from_slice(&seq.to_le_bytes());
        let check = fnv1a(&r[..RECORD_LEN - 4]);
        r[RECORD_LEN - 4..].copy_from_slice(&check.to_le_bytes());
        r
    }

    /// The record and its sequence number. `None` for erased flash, another
    /// record, or a torn write. A version 1 or 2 record (written before there
    /// were two copies) is sequence 0, with the fields it lacks at "none".
    #[must_use]
    pub fn decode(r: &[u8; RECORD_LEN]) -> Option<(Self, u32)> {
        if r[0..4] != MAGIC {
            return None;
        }
        let len = match r[4] {
            1 => V1_LEN,
            2 => V2_LEN,
            VERSION => RECORD_LEN,
            _ => return None,
        };
        if u32_at(r, len - 4) != fnv1a(&r[..len - 4]) {
            return None;
        }
        let slot = slot_from(r[5], r[6])?;
        let mut out = Self {
            slot,
            serial: u32_at(r, 8),
            flash_newer: r[7] != 0,
            ..Self::ABSENT
        };
        if len >= V2_LEN {
            out.canary = u32_at(r, 12);
            out.image_slot = r[16] & 1;
            out.slot2_pack = r[16] & 2 != 0;
            if r[19] & 1 != 0 {
                out.unconfirmed = Some(Written {
                    slot: slot_from(r[17], r[18])?,
                    serial: u32_at(r, 20),
                });
            }
        }
        let seq = if len == RECORD_LEN { u32_at(r, 24) } else { 0 };
        Some((out, seq))
    }
}

/// The record is kept in two sectors, written in turn, so a power cut while
/// one is erased or half written leaves the other whole. One sector erased then
/// written in place has a window with no record at all, and no record says
/// "flash is newer, card unknown": the boot would park the image as a held card
/// and serve bank 0, and if the image was in slot 1 it would not even park the
/// newest one.
pub const RECORD_COPIES: u8 = 2;

/// A record as read back from one of its copies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stored {
    pub record: CacheRecord,
    pub seq: u32,
    /// Which copy it came from: 0 or 1.
    pub copy: u8,
}

/// The newer of the two copies that decode; `None` when neither does. The
/// sequence comparison wraps, though at one write per bank switch it never
/// will. A tie, which only a copy torn into the other's bytes could make, goes
/// to copy 0.
#[must_use]
pub fn newest(copies: [&[u8; RECORD_LEN]; RECORD_COPIES as usize]) -> Option<Stored> {
    let read = |copy: u8| {
        let (record, seq) = CacheRecord::decode(copies[usize::from(copy)])?;
        Some(Stored { record, seq, copy })
    };
    match (read(0), read(1)) {
        (Some(a), Some(b)) if b.seq.wrapping_sub(a.seq).cast_signed() > 0 => Some(b),
        (a, b) => a.or(b),
    }
}

/// Where the next record goes, and its sequence number: the copy that is not
/// the newest, so the newest stays whole until the new one is. With no record
/// at all, copy 0.
#[must_use]
pub const fn next_write(newest: Option<Stored>) -> (u8, u32) {
    match newest {
        Some(s) => (1 - s.copy, s.seq.wrapping_add(1)),
        None => (0, 1),
    }
}

/// The record as flash holds it, for the firmware to keep in RAM. It changes
/// only when a write has gone through ([`Records::written`]), so a write that
/// fails leaves it as it was and the same record asked for again is written
/// again, over the same copy. Changing it before the write would make the
/// retry look like no change, and leave every decision after it trusting a
/// record that is not in flash.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Records {
    /// What the firmware goes by: the newest copy's record, or what no record
    /// means ([`CacheRecord::ABSENT`]) until the first write. The boot may set
    /// it to what a missing record means for that dongle, which is not
    /// written until something changes it.
    pub record: CacheRecord,
    newest: Option<Stored>,
}

/// One copy to write: `bytes` at copy `copy`, then [`Records::written`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RecordWrite {
    pub copy: u8,
    pub bytes: [u8; RECORD_LEN],
    stored: Stored,
}

impl Records {
    /// From the two copies as read from flash; one that could not be read
    /// is passed erased.
    #[must_use]
    pub fn read(copies: [&[u8; RECORD_LEN]; RECORD_COPIES as usize]) -> Self {
        let newest = newest(copies);
        Self {
            record: newest.map_or(CacheRecord::ABSENT, |s| s.record),
            newest,
        }
    }

    /// Whether either copy holds a record.
    #[must_use]
    pub const fn found(&self) -> bool {
        self.newest.is_some()
    }

    /// The write that makes `r` the record; `None` when it already is.
    #[must_use]
    pub fn write_for(&self, r: CacheRecord) -> Option<RecordWrite> {
        if r == self.record {
            return None;
        }
        let (copy, seq) = next_write(self.newest);
        Some(RecordWrite {
            copy,
            bytes: r.encode(seq),
            stored: Stored {
                record: r,
                seq,
                copy,
            },
        })
    }

    /// `w` is in flash, erased and programmed without error.
    pub fn written(&mut self, w: &RecordWrite) {
        self.record = w.stored.record;
        self.newest = Some(w.stored);
    }
}

/// What to do when a card is mounted, at boot or on reinsertion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resync {
    /// Flash holds this slot's newest contents: write it over the file (which
    /// creates it if missing), and keep serving it.
    Push(Slot),
    /// Flash holds writes that belong to no card here. Park the flash image as
    /// the next `HELDnn.BIN`, so nothing is lost, then load the slot.
    KeepThenLoad(Slot),
    /// The card is the truth: load the slot from it.
    Load(Slot),
}

/// What is on the card under a slot's name, as far as a push is concerned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SlotFile {
    /// The card says there is no such file, or the file holds nothing (one
    /// blank fill throughout): a mount makes every bank whole and blank, and a
    /// blank bank has nothing to lose to a push.
    Missing,
    /// A whole, formatted card image.
    Card,
    /// Anything else, including a file that could not be looked at: not ours
    /// to write over.
    Other,
}

/// The rule for a mounted card whose volume serial is `serial`, given the flash
/// record (`None` when erased or unreadable) and what a slot's file is.
///
/// - Same card, flash newer, and the file missing, or a card on a card nothing
///   else has mounted since (`untouched`): push flash to the card. The card
///   was pulled, or failed, while saves went on.
/// - Same card, flash newer, the file a card, but the card mounted elsewhere:
///   keep flash as a held card, then load. The bank may have been changed on a
///   PC, and both versions survive that way.
/// - A card never seen, flash newer, and the slot's file missing: push too.
///   This is a v0.1.0 dongle getting its first SD, and its card becomes bank 0.
/// - Flash newer, anything else: flash is another card's, or the file under
///   its name is not a card (replaced on a PC, say). Keep flash as a held
///   card, then load; a push never writes over a file that is not a card.
/// - Flash not newer: load. A different card starts at bank 0.
#[must_use]
pub fn resync(
    record: Option<CacheRecord>,
    serial: u32,
    untouched: bool,
    file: impl Fn(Slot) -> SlotFile,
) -> Resync {
    let r = record.unwrap_or(CacheRecord::ABSENT);
    let same = r.serial == serial && r.serial != UNKNOWN_SERIAL;
    let slot = resync_slot(&r, serial);
    if !r.flash_newer {
        return Resync::Load(slot);
    }
    let push = match file(slot) {
        SlotFile::Missing => same || r.serial == UNKNOWN_SERIAL,
        SlotFile::Card => same && untouched,
        SlotFile::Other => false,
    };
    if push {
        Resync::Push(slot)
    } else {
        Resync::KeepThenLoad(slot)
    }
}

/// The slot [`resync`] decides about: the record's on the same card, bank 0
/// on any other.
fn resync_slot(r: &CacheRecord, serial: u32) -> Slot {
    if r.serial == serial && r.serial != UNKNOWN_SERIAL {
        r.slot
    } else {
        Slot::Bank(0)
    }
}

/// The one slot [`resync`] will ask `file` about, if it asks at all: only when
/// flash is newer. Looking at a file can mean reading all of it, so a caller
/// looks at this one and no other.
#[must_use]
pub fn resync_asks(record: Option<CacheRecord>, serial: u32) -> Option<Slot> {
    let r = record.unwrap_or(CacheRecord::ABSENT);
    r.flash_newer.then(|| resync_slot(&r, serial))
}

/// Whether a mounted card is still as this dongle last left it, after the
/// mount has written to it (made banks or held files) and taken a new canary.
/// The verdict taken when the card arrived stands for the whole mount: a new
/// canary can lower it, if it could not be taken, never raise it. Raised, it
/// would hide that a bank may have been changed on a PC, and the mount's
/// [`resync`] would push flash over that change.
#[must_use]
pub fn untouched_after_prepare(at_arrival: bool, canary: u32) -> bool {
    at_arrival && canary != NO_CANARY
}

/// Whether the card's copy of the record's unconfirmed write may have been
/// changed on a PC, so that a difference from flash is a player's edit and not
/// a write the card lost. `was`: what this said before the record moved from
/// `before` to `after`; a card mounted elsewhere starts it `true`. Only a
/// write this dongle made since replaces the suspect one: `rewrote`, the record
/// moving because of one, says so even when it names the same bank as before,
/// which a comparison of `before` and `after` cannot tell from no write at all.
#[must_use]
pub fn pending_may_be_edited(
    was: bool,
    before: Option<Written>,
    after: Option<Written>,
    rewrote: bool,
) -> bool {
    was && !rewrote && before == after
}

// ---------------------------------------------------------- volume serial --

/// Where the first partition starts, from a Master Boot Record. `None` without
/// the `0x55AA` signature. `embedded-sdmmc` mounts only MBR partition 0, so this
/// is the one whose serial matters.
#[must_use]
pub fn first_partition_lba(mbr: &[u8; 512]) -> Option<u32> {
    if mbr[510] != 0x55 || mbr[511] != 0xAA {
        return None;
    }
    let e = &mbr[446..462];
    Some(u32::from_le_bytes([e[8], e[9], e[10], e[11]]))
}

/// The FAT volume serial from a partition's boot sector: at `0x43` on FAT32,
/// `0x27` on FAT12/16, told apart by the FAT32 BPB's zero root-entry count.
/// It changes when a card is reformatted, which is what "the same card" means
/// here.
#[must_use]
pub fn volume_serial(boot: &[u8; 512]) -> u32 {
    let root_entries = u16::from_le_bytes([boot[17], boot[18]]);
    let at = if root_entries == 0 { 0x43 } else { 0x27 };
    u32::from_le_bytes([boot[at], boot[at + 1], boot[at + 2], boot[at + 3]])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The name, for comparing: the bytes up to the first NUL.
    fn name(s: Slot) -> heapless_name::Name {
        heapless_name::Name(s.file_name())
    }

    mod heapless_name {
        pub struct Name(pub super::FileName);
        impl Name {
            pub fn as_str(&self) -> &str {
                let len = self.0.iter().position(|&b| b == 0).unwrap_or(10);
                core::str::from_utf8(&self.0[..len]).unwrap()
            }
        }
        impl PartialEq<&str> for Name {
            fn eq(&self, o: &&str) -> bool {
                self.as_str() == *o
            }
        }
        impl core::fmt::Debug for Name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str(self.as_str())
            }
        }
    }

    #[test]
    fn names_are_eight_three() {
        assert_eq!(name(Slot::Bank(0)), "VMU00.BIN");
        assert_eq!(name(Slot::Bank(9)), "VMU09.BIN");
        assert_eq!(name(Slot::Held(0)), "HELD00.BIN");
        assert_eq!(name(Slot::Held(42)), "HELD42.BIN");
    }

    #[test]
    fn names_parse_back_without_case() {
        for s in [Slot::Bank(0), Slot::Bank(9), Slot::Held(7), Slot::Held(99)] {
            assert_eq!(parse_name(name(s).as_str()), Some(s));
        }
        assert_eq!(parse_name("vmu03.bin"), Some(Slot::Bank(3)));
        assert_eq!(parse_name("held05.Bin"), Some(Slot::Held(5)));
    }

    #[test]
    fn other_names_are_not_slots() {
        for n in [
            "VMU10.BIN",
            "VMU1.BIN",
            "VMUAB.BIN",
            "VMU00.DAT",
            "VMU00",
            "SAVE00.BIN",
            "vmu_internal00.bin",
            ".BIN",
            "",
        ] {
            assert_eq!(parse_name(n), None, "{}", n);
        }
    }

    #[test]
    fn ours_wins_then_theirs_then_ours_to_create() {
        assert_eq!(choose_store(true, true), Store::Pulsar);
        assert_eq!(choose_store(true, false), Store::Pulsar);
        assert_eq!(choose_store(false, true), Store::Pico2Maple);
        assert_eq!(choose_store(false, false), Store::Pulsar);
    }

    #[test]
    fn a_card_with_no_pulsar_gets_one_and_never_the_root() {
        use Dir::{Cluster, New};
        // A fresh card: everything in a `/PULSAR` the plan makes.
        assert_eq!(file_dirs(Store::Pulsar, false, [2, 0, 0]), Some((New, New)));
        // Pico2Maple's card with no `/PULSAR`: banks in theirs, held in ours.
        assert_eq!(
            file_dirs(Store::Pico2Maple, false, [2, 0, 9]),
            Some((New, Cluster(9)))
        );
        assert_eq!(
            file_dirs(Store::Pico2Maple, true, [2, 5, 9]),
            Some((Cluster(5), Cluster(9)))
        );
        assert_eq!(
            file_dirs(Store::Pulsar, true, [2, 5, 0]),
            Some((Cluster(5), Cluster(5)))
        );
        // The bench's bug: a directory read as the root's cluster.
        assert_eq!(file_dirs(Store::Pulsar, false, [2, 2, 2]), None);
        assert_eq!(file_dirs(Store::Pico2Maple, true, [2, 5, 2]), None);
        // `/PULSAR` mounted but no cluster read: never a second one.
        assert_eq!(file_dirs(Store::Pulsar, true, [2, 0, 0]), None);
        // Pico2Maple's store with no cluster for it.
        assert_eq!(file_dirs(Store::Pico2Maple, false, [2, 0, 0]), None);
        // FAT16: the root has no cluster, and 0 is not it.
        assert_eq!(file_dirs(Store::Pulsar, false, [0, 0, 0]), Some((New, New)));
    }

    /// A bank made in Pico2Maple's directory lists as theirs do, `vmu03.bin`;
    /// ours are upper case, as they always were.
    #[test]
    fn banks_made_in_theirs_are_lower_case() {
        assert_eq!(bank_case(Store::Pico2Maple), Case::Lower);
        assert_eq!(bank_case(Store::Pulsar), Case::Upper);
    }

    #[test]
    fn the_chord_wraps_the_banks_with_nothing_held() {
        let none = HeldSet::EMPTY;
        assert_eq!(step(Slot::Bank(0), true, none), Slot::Bank(1));
        assert_eq!(step(Slot::Bank(9), true, none), Slot::Bank(0));
        assert_eq!(step(Slot::Bank(0), false, none), Slot::Bank(9));
    }

    #[test]
    fn held_cards_come_after_bank_nine() {
        let mut held = HeldSet::EMPTY;
        held.insert(0);
        held.insert(4);
        assert_eq!(step(Slot::Bank(9), true, held), Slot::Held(0));
        assert_eq!(step(Slot::Held(0), true, held), Slot::Held(4));
        assert_eq!(step(Slot::Held(4), true, held), Slot::Bank(0));
        assert_eq!(step(Slot::Bank(0), false, held), Slot::Held(4));
        assert_eq!(step(Slot::Held(0), false, held), Slot::Bank(9));
    }

    #[test]
    fn a_vanished_held_card_still_steps() {
        let mut held = HeldSet::EMPTY;
        held.insert(3);
        // Held 1 was deleted on a PC while it was the current card.
        assert_eq!(step(Slot::Held(1), true, held), Slot::Held(3));
        assert_eq!(step(Slot::Held(1), false, held), Slot::Bank(9));
    }

    fn set(ns: &[u8]) -> HeldSet {
        let mut h = HeldSet::EMPTY;
        for &n in ns {
            h.insert(n);
        }
        h
    }

    #[test]
    fn a_park_takes_the_first_blank_past_the_newest_card() {
        // HELD01 is a card and 00, 02, 03 blank: 02, not 00.
        assert_eq!(park_target(set(&[1]), set(&[0, 2, 3])), Some(2));
        assert_eq!(park_target(HeldSet::EMPTY, set(&[0, 1])), Some(0));
        // Nothing blank past the newest: the lowest blank one, not a gap
        // left forever.
        assert_eq!(park_target(set(&[5]), set(&[0, 3])), Some(0));
        assert_eq!(park_target(set(&[0, 1]), HeldSet::EMPTY), None);
    }

    #[test]
    fn a_mount_tops_the_pool_up_past_every_held_name() {
        // A new card: HELD00..03.
        assert_eq!(
            pool_to_create(HeldSet::EMPTY, HeldSet::EMPTY, HeldSet::EMPTY),
            set(&[0, 1, 2, 3])
        );
        // Two cards and two blank past them: two more, past the highest name.
        // HELD07 is someone else's short file; it is skipped, not reused.
        assert_eq!(
            pool_to_create(set(&[0, 1, 2, 3, 7]), set(&[0, 1]), set(&[2, 3])),
            set(&[8, 9])
        );
        // Enough already.
        assert_eq!(
            pool_to_create(set(&[0, 1, 2, 3]), HeldSet::EMPTY, set(&[0, 1, 2, 3])),
            HeldSet::EMPTY
        );
        // Blank files below the newest card do not count as ready.
        assert_eq!(
            pool_to_create(set(&[0, 1, 2, 3, 4]), set(&[4]), set(&[0, 1, 2, 3])),
            set(&[5, 6, 7, 8])
        );
        // HELD99 is the last name there is.
        assert_eq!(
            pool_to_create(set(&[97]), set(&[97]), HeldSet::EMPTY),
            set(&[98, 99])
        );
        let mut all = HeldSet::EMPTY;
        for n in 0..HELD_MAX {
            all.insert(n);
        }
        assert_eq!(pool_to_create(all, all, HeldSet::EMPTY), HeldSet::EMPTY);
    }

    #[test]
    fn the_record_round_trips() {
        for r in [
            CacheRecord {
                slot: Slot::Bank(3),
                serial: 0xDEAD_BEEF,
                flash_newer: false,
                canary: 0x1234_5678,
                image_slot: 1,
                unconfirmed: Some(Written {
                    slot: Slot::Held(7),
                    serial: 0xDEAD_BEEF,
                }),
                slot2_pack: true,
            },
            CacheRecord {
                slot: Slot::Held(12),
                serial: 1,
                flash_newer: true,
                canary: NO_CANARY,
                image_slot: 0,
                unconfirmed: Some(Written {
                    slot: Slot::Bank(0),
                    serial: 2,
                }),
                slot2_pack: false,
            },
            CacheRecord::ABSENT,
        ] {
            for seq in [0, 1, u32::MAX] {
                assert_eq!(CacheRecord::decode(&r.encode(seq)), Some((r, seq)));
            }
        }
    }

    #[test]
    fn a_version_one_record_still_reads() {
        // As the first firmware with banks wrote it: slot, flag, serial, check.
        let mut r = [0xFFu8; RECORD_LEN];
        r[0..4].copy_from_slice(b"PMBc");
        r[4] = 1;
        r[5] = 1;
        r[6] = 4;
        r[7] = 1;
        r[8..12].copy_from_slice(&0xCAFE_F00Du32.to_le_bytes());
        let check = fnv1a(&r[..12]);
        r[12..16].copy_from_slice(&check.to_le_bytes());
        assert_eq!(
            CacheRecord::decode(&r),
            Some((
                CacheRecord {
                    slot: Slot::Held(4),
                    serial: 0xCAFE_F00D,
                    flash_newer: true,
                    ..CacheRecord::ABSENT
                },
                0
            ))
        );
    }

    /// Slot 2's choice is a bit beside the image slot that records written
    /// before it left clear, and that firmware from before it masks off.
    #[test]
    fn slot_2s_choice_sits_beside_the_image_slot() {
        for image_slot in [0, 1] {
            let r = CacheRecord {
                image_slot,
                ..CacheRecord::ABSENT
            };
            // As written before the choice existed: the VMU.
            assert_eq!(r.encode(1)[16], image_slot);
            let pack = CacheRecord {
                slot2_pack: true,
                ..r
            };
            let bytes = pack.encode(1);
            assert_eq!(bytes[16] & 1, image_slot);
            assert_eq!(CacheRecord::decode(&bytes), Some((pack, 1)));
        }
    }

    #[test]
    fn a_version_two_record_still_reads_as_sequence_zero() {
        // As the one-copy firmware wrote it: a version 3 record without the
        // sequence, checked over 24 bytes, erased flash after.
        let r = CacheRecord {
            slot: Slot::Bank(6),
            serial: 0x0BAD_CAFE,
            flash_newer: true,
            canary: 0x5555_AAAA,
            image_slot: 1,
            unconfirmed: Some(Written {
                slot: Slot::Bank(5),
                serial: 0x0BAD_CAFE,
            }),
            slot2_pack: false,
        };
        let mut v2 = [0xFFu8; RECORD_LEN];
        v2[..24].copy_from_slice(&r.encode(0)[..24]);
        v2[4] = 2;
        let check = fnv1a(&v2[..24]);
        v2[24..28].copy_from_slice(&check.to_le_bytes());
        assert_eq!(CacheRecord::decode(&v2), Some((r, 0)));
    }

    #[test]
    fn erased_or_torn_records_are_none() {
        assert_eq!(CacheRecord::decode(&[0xFF; RECORD_LEN]), None);
        let mut r = CacheRecord::ABSENT.encode(1);
        r[8] ^= 1;
        assert_eq!(CacheRecord::decode(&r), None);
        let mut r = CacheRecord::ABSENT.encode(1);
        r[25] ^= 1;
        assert_eq!(CacheRecord::decode(&r), None);
        let mut r = CacheRecord::ABSENT.encode(1);
        r[4] = 4;
        assert_eq!(CacheRecord::decode(&r), None);
    }

    #[test]
    fn a_record_naming_no_slot_is_none() {
        let mut r = CacheRecord::ABSENT.encode(1);
        r[6] = BANKS;
        let check = fnv1a(&r[..RECORD_LEN - 4]);
        r[RECORD_LEN - 4..].copy_from_slice(&check.to_le_bytes());
        assert_eq!(CacheRecord::decode(&r), None);
    }

    fn bank(n: u8) -> CacheRecord {
        CacheRecord {
            slot: Slot::Bank(n),
            serial: 0x1234,
            flash_newer: false,
            image_slot: n & 1,
            ..CacheRecord::ABSENT
        }
    }

    const ERASED: [u8; RECORD_LEN] = [0xFF; RECORD_LEN];

    #[test]
    fn the_higher_sequence_is_newest_whichever_copy_it_is_in() {
        let (a, b) = (bank(1).encode(7), bank(2).encode(8));
        let want = |record, seq, copy| Some(Stored { record, seq, copy });
        assert_eq!(newest([&a, &b]), want(bank(2), 8, 1));
        assert_eq!(newest([&b, &a]), want(bank(2), 8, 0));
        // Across the wrap, MAX is older than 0.
        let (a, b) = (bank(1).encode(u32::MAX), bank(2).encode(0));
        assert_eq!(newest([&a, &b]), want(bank(2), 0, 1));
    }

    #[test]
    fn one_good_copy_is_the_record_and_none_is_none() {
        let a = bank(3).encode(4);
        let mut torn = bank(4).encode(5);
        torn[10] ^= 0x40;
        let want = |copy| {
            Some(Stored {
                record: bank(3),
                seq: 4,
                copy,
            })
        };
        assert_eq!(newest([&a, &ERASED]), want(0));
        assert_eq!(newest([&ERASED, &a]), want(1));
        assert_eq!(newest([&a, &torn]), want(0));
        assert_eq!(newest([&ERASED, &ERASED]), None);
    }

    #[test]
    fn the_next_write_goes_to_the_older_copy() {
        assert_eq!(next_write(None), (0, 1));
        let s = |copy, seq| {
            Some(Stored {
                record: bank(0),
                seq,
                copy,
            })
        };
        assert_eq!(next_write(s(0, 1)), (1, 2));
        assert_eq!(next_write(s(1, 2)), (0, 3));
        assert_eq!(next_write(s(1, u32::MAX)), (0, 0));
    }

    /// Two record sectors and the firmware's write: erase the copy
    /// [`Records::write_for`] names, program it. `cut` stops the write after
    /// that many bytes of programming, or before the erase with `None`, as a
    /// power cut would.
    fn save(flash: &mut [[u8; RECORD_LEN]; 2], r: CacheRecord, cut: Option<Option<usize>>) {
        let Some(w) = Records::read([&flash[0], &flash[1]]).write_for(r) else {
            return;
        };
        let target = &mut flash[usize::from(w.copy)];
        match cut {
            Some(None) => return,
            _ => *target = ERASED,
        }
        let n = cut.flatten().unwrap_or(RECORD_LEN);
        target[..n].copy_from_slice(&w.bytes[..n]);
    }

    #[test]
    fn a_cut_anywhere_in_a_write_leaves_the_previous_record() {
        // From each starting state a fresh dongle, the one-copy firmware and a
        // dongle that has written both copies can be in.
        let mut v2 = [0xFFu8; RECORD_LEN];
        v2[..24].copy_from_slice(&bank(1).encode(0)[..24]);
        v2[4] = 2;
        let check = fnv1a(&v2[..24]);
        v2[24..28].copy_from_slice(&check.to_le_bytes());
        let starts: [([[u8; RECORD_LEN]; 2], Option<CacheRecord>); 4] = [
            ([ERASED, ERASED], None),
            ([v2, ERASED], Some(bank(1))),
            ([bank(1).encode(9), bank(2).encode(10)], Some(bank(2))),
            ([bank(3).encode(12), bank(2).encode(11)], Some(bank(3))),
        ];
        for (start, before) in starts {
            let cuts = core::iter::once(Some(None)).chain((0..RECORD_LEN).map(|n| Some(Some(n))));
            for cut in cuts {
                let mut flash = start;
                save(&mut flash, bank(7), cut);
                let got = newest([&flash[0], &flash[1]]).map(|s| s.record);
                assert_eq!(got, before, "cut {cut:?}");
            }
            // And whole, the new record wins and the old one is still there.
            let mut flash = start;
            save(&mut flash, bank(7), None);
            let got = newest([&flash[0], &flash[1]]).unwrap();
            assert_eq!(got.record, bank(7));
            if let Some(b) = before {
                let other = CacheRecord::decode(&flash[usize::from(1 - got.copy)]);
                assert_eq!(other.map(|(r, _)| r), Some(b));
            }
        }
    }

    #[test]
    fn the_record_moves_only_when_its_write_goes_through() {
        let mut flash = [bank(1).encode(4), ERASED];
        let mut records = Records::read([&flash[0], &flash[1]]);
        assert!(records.found());
        assert_eq!(records.record, bank(1));
        assert_eq!(records.write_for(bank(1)), None);
        let w = records.write_for(bank(2)).unwrap();
        assert_eq!(w.copy, 1);
        // The write fails: nothing moves, and asking again writes again,
        // over the same copy with the same sequence.
        assert_eq!(records.record, bank(1));
        assert_eq!(records.write_for(bank(2)), Some(w));
        // It goes through.
        flash[usize::from(w.copy)] = w.bytes;
        records.written(&w);
        assert_eq!(records.record, bank(2));
        assert_eq!(records.write_for(bank(2)), None);
        assert_eq!(records, Records::read([&flash[0], &flash[1]]));
        // The next one goes over the older copy.
        assert_eq!(records.write_for(bank(3)).map(|w| w.copy), Some(0));
    }

    #[test]
    fn no_record_reads_as_absent_and_the_boot_may_say_otherwise() {
        let mut records = Records::read([&ERASED, &ERASED]);
        assert!(!records.found());
        assert_eq!(records.record, CacheRecord::ABSENT);
        assert_eq!(records.write_for(CacheRecord::ABSENT), None);
        // A new dongle: nothing in flash to keep. Not written yet, and a
        // change from it is the first copy.
        records.record.flash_newer = false;
        let w = records.write_for(CacheRecord::ABSENT).unwrap();
        assert_eq!(w.copy, 0);
        assert_eq!(
            CacheRecord::decode(&w.bytes),
            Some((CacheRecord::ABSENT, 1))
        );
    }

    #[test]
    fn a_run_of_writes_alternates_and_always_reads_the_last() {
        let mut flash = [ERASED; 2];
        for n in 0..BANKS {
            save(&mut flash, bank(n), None);
            let got = newest([&flash[0], &flash[1]]).unwrap();
            assert_eq!((got.record, got.copy), (bank(n), n & 1));
        }
    }

    fn rec(slot: Slot, serial: u32, flash_newer: bool) -> Option<CacheRecord> {
        Some(CacheRecord {
            slot,
            serial,
            flash_newer,
            ..CacheRecord::ABSENT
        })
    }

    #[test]
    fn the_same_card_is_pushed_when_flash_is_newer() {
        let r = rec(Slot::Bank(4), 7, true);
        assert_eq!(
            resync(r, 7, true, |_| SlotFile::Card),
            Resync::Push(Slot::Bank(4))
        );
        assert_eq!(
            resync(r, 7, true, |_| SlotFile::Missing),
            Resync::Push(Slot::Bank(4))
        );
    }

    #[test]
    fn a_file_that_is_not_a_card_is_never_pushed_over() {
        // Replaced on a PC while flash had saves the card did not.
        let r = rec(Slot::Bank(4), 7, true);
        assert_eq!(
            resync(r, 7, true, |_| SlotFile::Other),
            Resync::KeepThenLoad(Slot::Bank(4))
        );
        assert_eq!(
            resync(None, 8, false, |_| SlotFile::Other),
            Resync::KeepThenLoad(Slot::Bank(0))
        );
    }

    #[test]
    fn a_bank_changed_on_a_pc_is_not_pushed_over() {
        // Saved, powered off before the card had it, the bank edited on a PC,
        // the card back in: flash's saves are kept aside and the PC's version
        // is served, so both survive.
        let r = rec(Slot::Bank(4), 7, true);
        assert_eq!(
            resync(r, 7, false, |_| SlotFile::Card),
            Resync::KeepThenLoad(Slot::Bank(4))
        );
        // A blank file has nothing of the PC's in it to lose.
        assert_eq!(
            resync(r, 7, false, |_| SlotFile::Missing),
            Resync::Push(Slot::Bank(4))
        );
    }

    #[test]
    fn a_mount_never_raises_its_own_verdict() {
        // Topping up the held files on a card mounted elsewhere takes a new
        // canary; the card is still one a PC may have changed.
        assert!(!untouched_after_prepare(false, 0x1234_5678));
        assert!(untouched_after_prepare(true, 0x1234_5678));
        // A canary that could not be taken lowers it.
        assert!(!untouched_after_prepare(true, NO_CANARY));
    }

    #[test]
    fn a_pending_write_is_suspect_until_this_dongle_writes_again() {
        let w = |slot| Some(Written { slot, serial: 7 });
        let pending = w(Slot::Bank(3));
        // The record moving for anything else (a new canary, the flag)
        // leaves the write that was pending when the card came back suspect.
        assert!(pending_may_be_edited(true, pending, pending, false));
        // Confirmed, or replaced by a write made since: a difference is now
        // a write the card lost, and is written again.
        assert!(!pending_may_be_edited(true, pending, None, false));
        assert!(!pending_may_be_edited(
            true,
            pending,
            w(Slot::Bank(5)),
            true
        ));
        assert!(!pending_may_be_edited(true, None, pending, true));
        // This dongle writing the same bank again leaves the record's pending
        // write as it was, and still replaces the suspect one.
        assert!(!pending_may_be_edited(true, pending, pending, true));
        // An untouched card never makes one suspect.
        assert!(!pending_may_be_edited(false, pending, pending, false));
    }

    #[test]
    fn the_same_card_is_loaded_when_it_is_current() {
        let r = rec(Slot::Held(2), 7, false);
        assert_eq!(
            resync(r, 7, true, |_| SlotFile::Card),
            Resync::Load(Slot::Held(2))
        );
    }

    #[test]
    fn another_card_starts_at_bank_zero() {
        let r = rec(Slot::Bank(4), 7, false);
        assert_eq!(
            resync(r, 8, false, |_| SlotFile::Card),
            Resync::Load(Slot::Bank(0))
        );
    }

    #[test]
    fn another_cards_unsynced_saves_are_kept() {
        let r = rec(Slot::Bank(4), 7, true);
        assert_eq!(
            resync(r, 8, false, |_| SlotFile::Missing),
            Resync::KeepThenLoad(Slot::Bank(0))
        );
    }

    #[test]
    fn a_first_sd_takes_the_flash_card_as_bank_zero() {
        // A v0.1.0 dongle: no record at all.
        assert_eq!(
            resync(None, 8, false, |_| SlotFile::Missing),
            Resync::Push(Slot::Bank(0))
        );
    }

    #[test]
    fn a_first_sd_with_banks_on_it_keeps_the_flash_card_aside() {
        // A Pico2Maple card: its bank 0 is not overwritten.
        assert_eq!(
            resync(None, 8, false, |_| SlotFile::Card),
            Resync::KeepThenLoad(Slot::Bank(0))
        );
    }

    #[test]
    fn resync_asks_about_the_slot_it_decides_on_and_only_then() {
        // Every record, card and answer: whatever `resync` asks about is the
        // slot `resync_asks` named, and it asks nothing when that is `None`.
        for r in [
            rec(Slot::Held(4), 7, true),
            rec(Slot::Bank(3), 7, false),
            rec(Slot::Bank(3), 9, true),
            None,
        ] {
            for serial in [7, 9, UNKNOWN_SERIAL] {
                for answer in [SlotFile::Missing, SlotFile::Card, SlotFile::Other] {
                    for untouched in [false, true] {
                        let asked = core::cell::Cell::new(None);
                        let _ = resync(r, serial, untouched, |s| {
                            asked.set(Some(s));
                            answer
                        });
                        assert_eq!(asked.get(), resync_asks(r, serial));
                    }
                }
            }
        }
    }

    #[test]
    fn a_zero_serial_is_never_the_same_card() {
        let r = rec(Slot::Bank(4), UNKNOWN_SERIAL, false);
        assert_eq!(
            resync(r, UNKNOWN_SERIAL, false, |_| SlotFile::Card),
            Resync::Load(Slot::Bank(0))
        );
    }

    fn boot_sector(root_entries: u16, serial_at: usize, serial: u32) -> [u8; 512] {
        let mut b = [0u8; 512];
        b[17..19].copy_from_slice(&root_entries.to_le_bytes());
        b[serial_at..serial_at + 4].copy_from_slice(&serial.to_le_bytes());
        b
    }

    #[test]
    fn serial_from_fat32_and_fat16() {
        assert_eq!(
            volume_serial(&boot_sector(0, 0x43, 0x1234_5678)),
            0x1234_5678
        );
        assert_eq!(
            volume_serial(&boot_sector(512, 0x27, 0x9ABC_DEF0)),
            0x9ABC_DEF0
        );
    }

    #[test]
    fn partition_start_needs_the_signature() {
        let mut mbr = [0u8; 512];
        mbr[446 + 8..446 + 12].copy_from_slice(&8192u32.to_le_bytes());
        assert_eq!(first_partition_lba(&mbr), None);
        mbr[510] = 0x55;
        mbr[511] = 0xAA;
        assert_eq!(first_partition_lba(&mbr), Some(8192));
    }
}
