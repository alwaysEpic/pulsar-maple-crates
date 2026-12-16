// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Protocol v1: the link that carries the Pulsar's docked VMU.
//!
//! Seven messages over the LCD link's service `7EDF0001-…`, on two vendor
//! characteristics: `…0004` down (dongle → Pulsar, Write Without Response) and
//! `…0003` up (Pulsar → dongle, Notify). **The dongle drives**: it reads the
//! image block by block, queues writes, and exposes sub-slot 2 to the console
//! only once the pull is complete.
//!
//! This module and its twin in the Pulsar firmware are the two copies of the wire
//! tables — protocol v1 changes only by agreement recorded in both. This module is
//! the encoder and parser for those tables and nothing else: no state, no
//! policy, no clock. The state machine that drives it is [`crate::vmu_link`]'s
//! caller, `src/ble/card.rs`.
//!
//! # The unit is a phase, not a block
//!
//! A VMU write is four 128-byte phases, so the protocol's unit is one phase and
//! the longest message is [`MSG_MAX`] = 132 bytes. That number is a constraint,
//! not an artefact: a GATTS event on the Pulsar has to fit its 256-byte event
//! buffer, and it is the *registered characteristic maximum* that bounds an event, never
//! `att_mtu`. Sizing either characteristic to the MTU, or to 512, panicked the
//! Pulsar when the LCD link was first built.
//!
//! # Byte order
//!
//! The link carries **image order** — the form the card's filesystem, the
//! dongle's image and every save file are already in. This side converts
//! nothing, because `crate::vmu` is written in image order end to end; the
//! Pulsar converts once, on the way out of its decoder. The contract is pinned by
//! `crate::vmu`'s block-byte tests.

use crate::vmu::BYTES_PER_BLOCK;

/// Op codes on `…0004`, the down characteristic.
pub mod down {
    pub const READ: u8 = 0x01;
    pub const WRITE: u8 = 0x02;
    pub const STATUS_Q: u8 = 0x03;
}

/// Op codes on `…0003`, the up characteristic.
pub mod up {
    pub const DATA: u8 = 0x81;
    pub const ACK: u8 = 0x82;
    pub const STATUS: u8 = 0x83;
    pub const WRITTEN: u8 = 0x84;
}

/// `result` bytes, shared by `81 DATA`, `82 ACK` and `84 WRITTEN`.
pub mod result {
    pub const OK: u8 = 0;
    /// ACK: `queue_free` was 0.
    pub const FULL: u8 = 1;
    pub const NO_VMU: u8 = 2;
    /// The Pulsar's save-transfer setting is Off.
    pub const DISABLED: u8 = 3;
    /// DATA: the capture failed every attempt. WRITTEN: the card refused within
    /// the per-block budget, and the generation ends.
    pub const FAILED: u8 = 4;
    /// The generation ended before the block drained — a swap, or a forced
    /// shutdown.
    pub const DISCARDED: u8 = 5;
    /// WRITTEN: a newer `seq` for the same block replaced it before it drained.
    /// Nothing was written.
    pub const SUPERSEDED: u8 = 6;
    /// Phase out of order or range, `seq` changed mid-block, or block > 255.
    pub const BAD: u8 = 7;
}

/// `flags` bits of `83 STATUS`.
pub mod flags {
    /// The Pulsar's sender-byte detector sees a VMU docked.
    pub const VMU_PRESENT: u8 = 1 << 0;
    /// The Pulsar's save-transfer setting is On.
    pub const ENABLED: u8 = 1 << 1;
    /// Acked blocks are not yet on the card.
    pub const DRAINING: u8 = 1 << 2;
    /// Reads are being served now — the pad is idle.
    pub const IDLE: u8 = 1 << 3;
}

/// The protocol version this side speaks, and the only one `83 STATUS` may
/// report for these tables to apply.
pub const PROTO_VERSION: u8 = 1;

/// Header bytes before a phase payload, both directions.
pub const HEADER_LEN: usize = 4;

/// Bytes in one VMU write phase — the protocol's unit.
pub const PHASE_BYTES: usize = BYTES_PER_BLOCK / PHASES as usize;

/// Phases in one block, in both directions.
pub const PHASES: u8 = 4;

/// Longest message on either characteristic: a header and one phase.
///
/// Both characteristics are registered at this maximum. See the module note on
/// why it is not the MTU.
pub const MSG_MAX: usize = HEADER_LEN + PHASE_BYTES;
const _: () = assert!(MSG_MAX == 132);

/// Length of a `83 STATUS` message.
pub const STATUS_LEN: usize = 4 + 4 + 4;

/// Length of a `01 READ`.
pub const READ_LEN: usize = 2;
/// Length of a `03 STATUS?`.
pub const STATUS_Q_LEN: usize = 1;
/// Length of `82 ACK` and `84 WRITTEN`, and of a `81 DATA` that carries a
/// non-zero result and therefore no data.
pub const TERMINAL_LEN: usize = HEADER_LEN;

/// FNV-1a 32's offset basis — where a `card` fingerprint starts.
pub const FNV_OFFSET_BASIS: u32 = 0x811c_9dc5;
const FNV_PRIME: u32 = 0x0100_0193;

/// FNV-1a 32 over `bytes`, continuing from `seed`.
///
/// The `card` fingerprint of protocol v1: FNV-1a 32 over the 512 data bytes of
/// block 255 then block 254, **in image order**. Taken in two calls because the
/// two blocks arrive one at a time — seed with [`FNV_OFFSET_BASIS`] for 255,
/// then feed 254 with what that returned.
///
/// The Pulsar computes the same FNV-1a over the same bytes, byte for byte.
/// The point of the fingerprint is that both ends compute the *same* hash over
/// the same bytes, so it answers "is this the card I pulled?" across a
/// reconnect; a fingerprint only this side could compute would be a checksum.
#[must_use]
pub fn fnv1a32(seed: u32, bytes: &[u8]) -> u32 {
    let mut h = seed;
    for &b in bytes {
        h ^= u32::from(b);
        h = h.wrapping_mul(FNV_PRIME);
    }
    h
}

/// The `card` fingerprint of an image whose blocks 255 and 254 are both in hand.
///
/// The pull takes it incrementally with [`fnv1a32`] as the two blocks arrive;
/// this is the same value for a caller holding a whole image.
#[must_use]
pub fn fingerprint(root: &[u8; BYTES_PER_BLOCK], fat: &[u8; BYTES_PER_BLOCK]) -> u32 {
    fnv1a32(fnv1a32(FNV_OFFSET_BASIS, root), fat)
}

/// What `83 STATUS` reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Protocol version. Anything but [`PROTO_VERSION`] means these tables do
    /// not apply and the caller must not expose slot 2.
    pub proto: u8,
    /// [`flags`] bits.
    pub flags: u8,
    /// Blocks the Pulsar will accept beyond what it already holds, in blocks.
    /// **Zero means no write may be sent at all**, which is how a Pulsar with
    /// no write path refuses writes without needing a new result code.
    pub queue_free: u8,
    /// Changes on Pulsar boot, on dock/undock, and on a forced shutdown.
    /// Compared for equality only, never for order.
    pub epoch: u32,
    /// The docked card's fingerprint, or 0 until both blocks have been read.
    pub card: u32,
}

impl Status {
    #[must_use]
    pub const fn vmu_present(&self) -> bool {
        self.flags & flags::VMU_PRESENT != 0
    }
    #[must_use]
    pub const fn enabled(&self) -> bool {
        self.flags & flags::ENABLED != 0
    }
    #[must_use]
    pub const fn draining(&self) -> bool {
        self.flags & flags::DRAINING != 0
    }
    #[must_use]
    pub const fn idle(&self) -> bool {
        self.flags & flags::IDLE != 0
    }

    /// Whether this Pulsar can serve the two-card feature at all: the protocol
    /// matches, the setting is On and a card is docked. Not a statement that a
    /// pull has completed.
    #[must_use]
    pub const fn serviceable(&self) -> bool {
        self.proto == PROTO_VERSION && self.enabled() && self.vmu_present()
    }
}

/// A message the dongle sends on `…0004`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Down<'a> {
    /// `[01, blk]`. One outstanding: the next READ waits for the fourth
    /// `81 DATA`, or for one `81 DATA` with a non-zero result.
    Read { block: u8 },
    /// `[02, blk, phase, seq]` + 128 B. Four phases, same `seq`, in order.
    Write {
        block: u8,
        phase: u8,
        seq: u8,
        data: &'a [u8; PHASE_BYTES],
    },
    /// `[03]`, answered with `83 STATUS`.
    StatusRequest,
}

impl Down<'_> {
    /// Write this message into `out` and return the bytes to put on the air.
    ///
    /// `None` only when `out` is shorter than the message, which for a caller
    /// holding a `[u8; MSG_MAX]` cannot happen; the length is checked rather
    /// than asserted because a panic path in the firmware costs image space for
    /// a branch no caller can take.
    pub fn encode<'o>(&self, out: &'o mut [u8]) -> Option<&'o [u8]> {
        match *self {
            Self::Read { block } => {
                let out = out.get_mut(..READ_LEN)?;
                out.copy_from_slice(&[down::READ, block]);
                Some(out)
            }
            Self::StatusRequest => {
                let out = out.get_mut(..STATUS_Q_LEN)?;
                out[0] = down::STATUS_Q;
                Some(out)
            }
            Self::Write {
                block,
                phase,
                seq,
                data,
            } => {
                let out = out.get_mut(..MSG_MAX)?;
                out[0] = down::WRITE;
                out[1] = block;
                out[2] = phase;
                out[3] = seq;
                out[HEADER_LEN..].copy_from_slice(data);
                Some(out)
            }
        }
    }
}

/// A message the Pulsar notifies on `…0003`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Up<'a> {
    /// `[81, blk, phase, result]` + 128 B — four per READ. A non-zero result is
    /// a single message with no data, and it ends the read.
    Data {
        block: u8,
        phase: u8,
        result: u8,
        /// `None` exactly when `result` is non-zero.
        data: Option<&'a [u8; PHASE_BYTES]>,
    },
    /// `[82, blk, seq, result]` — all four phases staged in RAM, or refused.
    Ack { block: u8, seq: u8, result: u8 },
    /// `[83, proto, flags, queue_free, epoch u32 LE, card u32 LE]`.
    Status(Status),
    /// `[84, blk, seq, result]` — exactly one per acked `seq`, ever. The only
    /// message that means "on the card".
    Written { block: u8, seq: u8, result: u8 },
}

/// Why a notification was not a protocol v1 message.
///
/// Every one of these is a peer fault, not a link fault: the caller counts them
/// and drops the message rather than ending the session over it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParseError {
    /// No op byte at all.
    Empty,
    /// An op byte this protocol does not define.
    Unknown(u8),
    /// The right op, the wrong length.
    Length,
    /// A phase outside 0..[`PHASES`].
    Phase,
}

impl Up<'_> {
    /// Parse one notification.
    pub fn parse(buf: &[u8]) -> Result<Up<'_>, ParseError> {
        let &op = buf.first().ok_or(ParseError::Empty)?;
        match op {
            up::DATA => {
                // Two shapes, told apart by length alone: a terminal result
                // carries no data, an OK carries exactly one phase. Anything
                // between the two is not a phase boundary and cannot be
                // reassembled, so it is refused rather than zero-padded.
                let &[_, block, phase, result] = buf.get(..HEADER_LEN).ok_or(ParseError::Length)?
                else {
                    return Err(ParseError::Length);
                };
                if phase >= PHASES {
                    return Err(ParseError::Phase);
                }
                let data = match (result, buf.len()) {
                    (result::OK, MSG_MAX) => {
                        // The slice is MSG_MAX - HEADER_LEN long by the arm's
                        // own guard, so the conversion cannot fail.
                        Some(
                            <&[u8; PHASE_BYTES]>::try_from(&buf[HEADER_LEN..])
                                .map_err(|_| ParseError::Length)?,
                        )
                    }
                    (result::OK, _) => return Err(ParseError::Length),
                    (_, TERMINAL_LEN) => None,
                    (_, _) => return Err(ParseError::Length),
                };
                Ok(Up::Data {
                    block,
                    phase,
                    result,
                    data,
                })
            }
            up::ACK | up::WRITTEN => {
                let &[_, block, seq, result] = buf else {
                    return Err(ParseError::Length);
                };
                if op == up::ACK {
                    Ok(Up::Ack { block, seq, result })
                } else {
                    Ok(Up::Written { block, seq, result })
                }
            }
            up::STATUS => {
                let b = buf.get(..STATUS_LEN).ok_or(ParseError::Length)?;
                if buf.len() != STATUS_LEN {
                    return Err(ParseError::Length);
                }
                Ok(Up::Status(Status {
                    proto: b[1],
                    flags: b[2],
                    queue_free: b[3],
                    epoch: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
                    card: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
                }))
            }
            other => Err(ParseError::Unknown(other)),
        }
    }
}

/// One phase of `block`, for a `02 WRITE`. Panic-free: `phase` is masked into
/// range, which is what the type system cannot do for a `u8`.
#[must_use]
pub fn write_phase(block: &[u8; BYTES_PER_BLOCK], phase: u8) -> &[u8; PHASE_BYTES] {
    let at = (usize::from(phase) % PHASES as usize) * PHASE_BYTES;
    let (head, _) = block.split_at(at + PHASE_BYTES);
    // `head` ends exactly one phase past `at`, so the tail is that phase.
    let tail = &head[at..];
    <&[u8; PHASE_BYTES]>::try_from(tail).unwrap_or(&[0u8; PHASE_BYTES])
}

/// What an [`Up::Data`] did to a [`BlockAssembler`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// Not for the block being assembled, or nothing is being assembled. The
    /// caller drops it: a DATA for another block is a stale reply from before
    /// the last READ, never an error.
    Ignored,
    /// A phase landed and more are needed.
    Partial,
    /// Every phase is in. Take the block with [`BlockAssembler::block`].
    Complete,
    /// The Pulsar answered with this non-zero result and the read is over.
    Failed(u8),
}

/// Reassembles one block from its four `81 DATA` phases.
///
/// Only one block is ever in flight — protocol v1 allows one outstanding READ —
/// so this holds exactly one, and a phase for any other block is ignored rather
/// than buffered.
pub struct BlockAssembler {
    block: u8,
    /// One bit per phase that has landed; `Complete` is all four.
    have: u8,
    /// Set between [`Self::start`] and a terminal outcome.
    active: bool,
    data: [u8; BYTES_PER_BLOCK],
}

/// Every phase present.
const ALL_PHASES: u8 = (1 << PHASES) - 1;

impl Default for BlockAssembler {
    fn default() -> Self {
        Self::new()
    }
}

impl BlockAssembler {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            block: 0,
            have: 0,
            active: false,
            data: [0u8; BYTES_PER_BLOCK],
        }
    }

    /// Begin collecting `block`. Discards anything half-collected, which is
    /// what re-READing after a lost reply has to do.
    pub fn start(&mut self, block: u8) {
        self.block = block;
        self.have = 0;
        self.active = true;
        // The buffer is not cleared: every byte of it is overwritten before
        // `Complete`, because `Complete` is exactly "all four phases landed".
    }

    /// The block being collected, or `None` when nothing is.
    #[must_use]
    pub const fn pending(&self) -> Option<u8> {
        if self.active {
            Some(self.block)
        } else {
            None
        }
    }

    /// The reassembled block. Only meaningful after [`Progress::Complete`].
    #[must_use]
    pub const fn block(&self) -> &[u8; BYTES_PER_BLOCK] {
        &self.data
    }

    /// Offer one notification to the assembly.
    ///
    /// A repeated phase overwrites: a resend after a notification the dongle
    /// missed is indistinguishable from the first copy, and must be, or a lost
    /// notification would strand the pull.
    pub fn accept(&mut self, up: &Up<'_>) -> Progress {
        let Up::Data {
            block,
            phase,
            result,
            data,
        } = *up
        else {
            return Progress::Ignored;
        };
        if !self.active || block != self.block {
            return Progress::Ignored;
        }
        if result != result::OK {
            self.active = false;
            return Progress::Failed(result);
        }
        let Some(data) = data else {
            // `Up::parse` makes this unreachable — OK implies data — but the
            // assembler takes an `Up` from anywhere, so it states the rule
            // rather than assuming the parser ran.
            return Progress::Ignored;
        };
        let Some(at) = usize::from(phase).checked_mul(PHASE_BYTES) else {
            return Progress::Ignored;
        };
        let Some(slot) = self.data.get_mut(at..at + PHASE_BYTES) else {
            return Progress::Ignored;
        };
        slot.copy_from_slice(data);
        self.have |= 1 << phase;
        if self.have == ALL_PHASES {
            self.active = false;
            Progress::Complete
        } else {
            Progress::Partial
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn phase_of(fill: u8) -> [u8; PHASE_BYTES] {
        let mut p = [0u8; PHASE_BYTES];
        for (i, b) in p.iter_mut().enumerate() {
            *b = (i as u8) ^ fill;
        }
        p
    }

    /// A block whose four phases are all different, so a misplaced phase shows.
    fn block_of(fill: u8) -> [u8; BYTES_PER_BLOCK] {
        let mut b = [0u8; BYTES_PER_BLOCK];
        for (i, slot) in b.iter_mut().enumerate() {
            *slot = ((i / PHASE_BYTES) as u8).wrapping_mul(17) ^ fill ^ (i as u8);
        }
        b
    }

    /// Build the `81 DATA` the Pulsar would notify for one phase, as bytes.
    fn data_msg(block: u8, phase: u8, body: &[u8; PHASE_BYTES]) -> [u8; MSG_MAX] {
        let mut m = [0u8; MSG_MAX];
        m[0] = up::DATA;
        m[1] = block;
        m[2] = phase;
        m[3] = result::OK;
        m[HEADER_LEN..].copy_from_slice(body);
        m
    }

    // ------------------------------------------------------ the seven messages --

    #[test]
    fn a_read_is_two_bytes_and_a_status_request_is_one() {
        let mut out = [0u8; MSG_MAX];
        assert_eq!(
            Down::Read { block: 255 }.encode(&mut out),
            Some(&[down::READ, 255][..])
        );
        assert_eq!(
            Down::StatusRequest.encode(&mut out),
            Some(&[down::STATUS_Q][..])
        );
    }

    #[test]
    fn a_write_is_a_header_and_exactly_one_phase() {
        let body = phase_of(0x5A);
        let mut out = [0u8; MSG_MAX];
        let msg = Down::Write {
            block: 12,
            phase: 3,
            seq: 200,
            data: &body,
        }
        .encode(&mut out)
        .expect("MSG_MAX is long enough for the longest message");
        assert_eq!(msg.len(), MSG_MAX);
        assert_eq!(&msg[..HEADER_LEN], &[down::WRITE, 12, 3, 200]);
        assert_eq!(&msg[HEADER_LEN..], &body[..]);
    }

    #[test]
    fn a_short_buffer_refuses_rather_than_truncating() {
        let body = phase_of(1);
        let mut small = [0u8; MSG_MAX - 1];
        assert_eq!(
            Down::Write {
                block: 0,
                phase: 0,
                seq: 0,
                data: &body,
            }
            .encode(&mut small),
            None
        );
        assert_eq!(Down::Read { block: 0 }.encode(&mut [0u8; 1]), None);
    }

    #[test]
    fn the_four_up_messages_parse() {
        let body = phase_of(0x11);
        let m = data_msg(9, 2, &body);
        assert_eq!(
            Up::parse(&m),
            Ok(Up::Data {
                block: 9,
                phase: 2,
                result: result::OK,
                data: Some(&body),
            })
        );

        assert_eq!(
            Up::parse(&[up::ACK, 5, 77, result::OK]),
            Ok(Up::Ack {
                block: 5,
                seq: 77,
                result: result::OK
            })
        );
        assert_eq!(
            Up::parse(&[up::WRITTEN, 5, 77, result::SUPERSEDED]),
            Ok(Up::Written {
                block: 5,
                seq: 77,
                result: result::SUPERSEDED
            })
        );

        let mut s = [0u8; STATUS_LEN];
        s[0] = up::STATUS;
        s[1] = PROTO_VERSION;
        s[2] = flags::VMU_PRESENT | flags::ENABLED | flags::IDLE;
        s[3] = 6;
        s[4..8].copy_from_slice(&0x0008_4BD0u32.to_le_bytes());
        s[8..12].copy_from_slice(&0xE3A7_4338u32.to_le_bytes());
        let Ok(Up::Status(st)) = Up::parse(&s) else {
            panic!("a 12-byte 0x83 is a STATUS")
        };
        assert_eq!(st.proto, PROTO_VERSION);
        assert_eq!(st.queue_free, 6);
        assert_eq!(st.epoch, 0x0008_4BD0);
        assert_eq!(st.card, 0xE3A7_4338);
        assert!(st.vmu_present() && st.enabled() && st.idle());
        assert!(!st.draining());
        assert!(st.serviceable());
    }

    /// The v302 Pulsar reports `queue_free` 0: it serves reads and has no write
    /// path. That is a serviceable peer, and the caller's in-flight rule is
    /// what must keep it from being written to.
    #[test]
    fn a_pulsar_with_no_write_queue_is_still_serviceable() {
        let mut s = [0u8; STATUS_LEN];
        s[0] = up::STATUS;
        s[1] = PROTO_VERSION;
        s[2] = flags::VMU_PRESENT | flags::ENABLED;
        s[3] = 0;
        let Ok(Up::Status(st)) = Up::parse(&s) else {
            panic!("a 12-byte 0x83 is a STATUS")
        };
        assert!(st.serviceable());
        assert_eq!(st.queue_free, 0);
    }

    #[test]
    fn a_pulsar_speaking_another_protocol_is_not_serviceable() {
        let mut s = [0u8; STATUS_LEN];
        s[0] = up::STATUS;
        s[1] = PROTO_VERSION + 1;
        s[2] = flags::VMU_PRESENT | flags::ENABLED;
        let Ok(Up::Status(st)) = Up::parse(&s) else {
            panic!("a 12-byte 0x83 is a STATUS")
        };
        assert!(!st.serviceable(), "slot 2 must not be exposed on v2 tables");
    }

    // ---------------------------------------------------------- malformed --

    #[test]
    fn malformed_notifications_are_rejected_by_shape() {
        assert_eq!(Up::parse(&[]), Err(ParseError::Empty));
        assert_eq!(Up::parse(&[0x42]), Err(ParseError::Unknown(0x42)));
        // The down ops are not up ops, however plausible they look.
        assert_eq!(Up::parse(&[down::READ, 3]), Err(ParseError::Unknown(0x01)));
        assert_eq!(Up::parse(&[up::ACK, 1, 2]), Err(ParseError::Length));
        assert_eq!(
            Up::parse(&[up::STATUS; STATUS_LEN - 1]),
            Err(ParseError::Length)
        );
        assert_eq!(
            Up::parse(&[up::STATUS; STATUS_LEN + 1]),
            Err(ParseError::Length)
        );
        assert_eq!(
            Up::parse(&[up::DATA, 1, PHASES, result::OK]),
            Err(ParseError::Phase)
        );
    }

    /// The one that would corrupt a save rather than fail loudly: a DATA whose
    /// body is short. Zero-padding it would put 128 zero bytes into the middle
    /// of a block and call the pull complete.
    #[test]
    fn a_short_data_body_is_refused_rather_than_padded() {
        let m = data_msg(1, 0, &phase_of(9));
        for n in [HEADER_LEN + 1, MSG_MAX - 1] {
            assert_eq!(Up::parse(&m[..n]), Err(ParseError::Length), "len {n}");
        }
        // And a terminal result must not carry a body either.
        let mut long_fail = m;
        long_fail[3] = result::FAILED;
        assert_eq!(Up::parse(&long_fail), Err(ParseError::Length));
    }

    // -------------------------------------------------- block ↔ four phases --

    #[test]
    fn four_phases_in_order_rebuild_the_block() {
        let want = block_of(0xA5);
        let mut asm = BlockAssembler::new();
        asm.start(7);
        assert_eq!(asm.pending(), Some(7));
        for phase in 0..PHASES {
            let m = data_msg(7, phase, write_phase(&want, phase));
            let up = Up::parse(&m).expect("a well-formed DATA");
            let want_progress = if phase == PHASES - 1 {
                Progress::Complete
            } else {
                Progress::Partial
            };
            assert_eq!(asm.accept(&up), want_progress);
        }
        assert_eq!(asm.block(), &want);
        assert_eq!(asm.pending(), None, "a complete block ends the read");
    }

    #[test]
    fn phases_out_of_order_rebuild_the_same_block() {
        let want = block_of(0x3C);
        let mut asm = BlockAssembler::new();
        asm.start(200);
        for phase in [2u8, 0, 3, 1] {
            let m = data_msg(200, phase, write_phase(&want, phase));
            asm.accept(&Up::parse(&m).expect("a well-formed DATA"));
        }
        assert_eq!(asm.block(), &want);
    }

    /// A resend after a notification the dongle missed: the same phase twice.
    /// It must overwrite and still complete, or one lost notification would
    /// strand the pull for ever.
    #[test]
    fn a_resent_phase_overwrites_and_the_block_still_completes() {
        let want = block_of(0x77);
        let mut asm = BlockAssembler::new();
        asm.start(3);
        let dupe = data_msg(3, 1, write_phase(&want, 1));
        assert_eq!(
            asm.accept(&Up::parse(&dupe).expect("well-formed")),
            Progress::Partial
        );
        assert_eq!(
            asm.accept(&Up::parse(&dupe).expect("well-formed")),
            Progress::Partial,
            "a repeat is not a fourth phase"
        );
        for phase in [0u8, 2, 3] {
            let m = data_msg(3, phase, write_phase(&want, phase));
            asm.accept(&Up::parse(&m).expect("well-formed"));
        }
        assert_eq!(asm.block(), &want);
    }

    /// A refused phase: a non-zero result ends the read, and the block is not
    /// delivered however many good phases preceded it.
    #[test]
    fn a_refused_phase_ends_the_read() {
        let want = block_of(0x01);
        let mut asm = BlockAssembler::new();
        asm.start(42);
        for phase in [0u8, 1, 2] {
            let m = data_msg(42, phase, write_phase(&want, phase));
            asm.accept(&Up::parse(&m).expect("well-formed"));
        }
        let fail = [up::DATA, 42, 3, result::FAILED];
        assert_eq!(
            asm.accept(&Up::parse(&fail).expect("a terminal DATA")),
            Progress::Failed(result::FAILED)
        );
        assert_eq!(asm.pending(), None);
        // And nothing further is taken until the caller re-READs.
        let m = data_msg(42, 3, write_phase(&want, 3));
        assert_eq!(
            asm.accept(&Up::parse(&m).expect("well-formed")),
            Progress::Ignored
        );
    }

    /// A DATA for another block — a reply from before the last READ — is
    /// dropped, not written into the block being collected.
    #[test]
    fn a_data_for_another_block_is_ignored() {
        let want = block_of(0x5F);
        let mut asm = BlockAssembler::new();
        asm.start(10);
        let stale = data_msg(11, 0, &phase_of(0xFF));
        assert_eq!(
            asm.accept(&Up::parse(&stale).expect("well-formed")),
            Progress::Ignored
        );
        for phase in 0..PHASES {
            let m = data_msg(10, phase, write_phase(&want, phase));
            asm.accept(&Up::parse(&m).expect("well-formed"));
        }
        assert_eq!(asm.block(), &want);
    }

    #[test]
    fn an_ack_or_status_never_feeds_the_assembly() {
        let mut asm = BlockAssembler::new();
        asm.start(1);
        let ack = Up::Ack {
            block: 1,
            seq: 0,
            result: result::OK,
        };
        assert_eq!(asm.accept(&ack), Progress::Ignored);
        assert_eq!(asm.pending(), Some(1));
    }

    #[test]
    fn write_phase_cuts_the_block_where_the_protocol_does() {
        let b = block_of(0x20);
        for phase in 0..PHASES {
            let at = usize::from(phase) * PHASE_BYTES;
            assert_eq!(&write_phase(&b, phase)[..], &b[at..at + PHASE_BYTES]);
        }
    }

    // -------------------------------------------------------- fingerprint --

    /// The published FNV-1a 32 vectors. The fingerprint is only worth anything
    /// if both ends compute the same hash, so it is pinned to the reference
    /// rather than to itself — the same three vectors the Pulsar pins.
    #[test]
    fn fnv1a32_matches_the_reference_vectors() {
        assert_eq!(fnv1a32(FNV_OFFSET_BASIS, b""), FNV_OFFSET_BASIS);
        assert_eq!(fnv1a32(FNV_OFFSET_BASIS, b"a"), 0xe40c_292c);
        assert_eq!(fnv1a32(FNV_OFFSET_BASIS, b"foobar"), 0xbf9c_f968);
    }

    /// Seeding continues the hash, which is what lets `card` be taken one block
    /// at a time as the pull passes 255 and then 254.
    #[test]
    fn seeding_continues_the_hash() {
        assert_eq!(
            fnv1a32(fnv1a32(FNV_OFFSET_BASIS, b"foo"), b"bar"),
            fnv1a32(FNV_OFFSET_BASIS, b"foobar")
        );
    }

    /// The fingerprint has to see the byte order, or a wire-order dongle and an
    /// image-order Pulsar would agree about a card they disagree about. Taken
    /// over a real formatted root block and its wire form, from this crate's own
    /// encoder — the same assertion the Pulsar makes against its own.
    #[test]
    fn the_two_byte_orders_fingerprint_differently() {
        use crate::vmu::{
            block, block_read_payload, format_image, Location, BLOCK_READ_PAYLOAD_WORDS,
            MEMORY_BYTES, SYSTEM_BLOCK,
        };
        let mut image = [0u8; MEMORY_BYTES];
        format_image(&mut image);
        let root = block(&image, SYSTEM_BLOCK);

        // The same block as it goes onto the Maple wire: each word least
        // significant byte first. This is what the link would carry if the
        // contract had stayed wire order.
        let mut payload = [0u32; BLOCK_READ_PAYLOAD_WORDS];
        block_read_payload(
            Location {
                partition: 0,
                phase: 0,
                block: SYSTEM_BLOCK,
            },
            root,
            &mut payload,
        );
        let mut wire = [0u8; BYTES_PER_BLOCK];
        for (bytes, word) in wire.as_chunks_mut::<4>().0.iter_mut().zip(&payload[2..]) {
            *bytes = word.to_le_bytes();
        }

        assert_ne!(
            root[..],
            wire[..],
            "the fixture is only worth having if they differ"
        );
        assert_ne!(
            fnv1a32(FNV_OFFSET_BASIS, root),
            fnv1a32(FNV_OFFSET_BASIS, &wire),
            "image order and wire order must not hash alike"
        );
    }

    /// And that the two-block helper is the incremental pull's own arithmetic.
    #[test]
    fn fingerprint_is_the_two_blocks_in_pull_order() {
        let root = block_of(0xAA);
        let fat = block_of(0x55);
        assert_eq!(
            fingerprint(&root, &fat),
            fnv1a32(fnv1a32(FNV_OFFSET_BASIS, &root), &fat)
        );
        assert_ne!(
            fingerprint(&root, &fat),
            fingerprint(&fat, &root),
            "255 then 254, not either way round"
        );
    }
}
