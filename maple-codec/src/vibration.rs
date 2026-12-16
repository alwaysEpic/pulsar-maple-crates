// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The vibration pack — Sega's Puru Puru Pack, sold as the Jump Pack — as the
//! console sees it: its identity, the condition word a game drives it with, the
//! auto-stop setting, its replies, and how long a real pack keeps running after
//! each command.
//!
//! Everything here is pure. Core 1 answers the console with [`Pack`]; core 0
//! runs [`Motor`] to turn those commands into one power level over time, which
//! the link forwards to the controller.
//!
//! # Where these values come from
//!
//! There is no capture of a real pack on file, so three sources, which agree
//! wherever they overlap. Formats only; no code from any of them.
//!
//! - **dreamcast.wiki, "Jump pack peripheral"**: the condition word field by
//!   field, the function-definition word, the frequency range and its Hz.
//! - **KallistiOS, `dc/maple/purupuru.h`**: the same word as a bit field, which
//!   settles the power byte's two nibbles and its two ramp bits, and that a
//!   continuous effect "will continue until stopped".
//! - **Flycast's model of the pack** (`maple_sega_purupuru`): the currents, the
//!   version string, the media-info word, the auto-stop block and its 5 s
//!   default, and that a continuous effect lasts until the auto-stop.
//!
//! # Word order
//!
//! As everywhere in this crate, a word here is the natural value: the first
//! byte on the wire is its low byte, and the console holds it byte-reversed.
//! The sources describe the console's memory, so a value they give as
//! `0x3B07E010` is [`u32::swap_bytes`] of the word here.

use crate::{
    command, encode, function,
    identity::{Identity, ALL_STATUS_WORDS, DEVICE_INFO_WORDS, SEGA_LICENCE},
    vmu::Request,
    EncodeError,
};

/// Bus address of the pack: sub-peripheral 3 of the main peripheral on port A.
///
/// A stock controller has two sockets, but the address byte carries five
/// sub-peripheral bits, and the first two hold the dongle's own card and the
/// Pulsar's. On a real console, Episode I Racer found a pack here and never
/// commanded it, so the firmware's pack sits in slot 2; the tests keep this one.
pub const SUB_SLOT_3: u8 = 0x04;

// ---------------------------------------------------------------- identity --

/// Function-definition word: one vibration source, one at a time. The wiki
/// numbers the bytes of the natural word: byte 3 is the number of sources,
/// byte 2 how many run concurrently, bytes 1 and 0 are zero.
pub const FUNCTION_DATA: u32 = 0x0101_0000;

/// Product name, 30 bytes, space padded.
pub const PRODUCT_NAME: &str = "Puru Puru Pack";
/// Free-form version string, 80 bytes, space padded; `ALL_STATUS` only. Its
/// `Fm:4 - 30Hz` and `Pow:7` are the frequency and power ranges below.
pub const VERSION: &str =
    "Version 1.000,1998/11/10,315-6211-AH   ,Vibration Motor:1,Fm:4 - 30Hz,Pow:7";
/// Standby and maximum current, in tenths of a milliamp: 20 mA and 160 mA.
pub const STANDBY_CURRENT: u16 = 200;
pub const MAX_CURRENT: u16 = 1600;

/// The pack as it describes itself. Vibration is its only function, so its
/// definition takes the first slot.
pub const IDENTITY: Identity = Identity {
    functions: function::VIBRATION,
    function_data: [FUNCTION_DATA, 0, 0],
    region: 0xFF,
    direction: 0x00,
    product_name: PRODUCT_NAME,
    licence: SEGA_LICENCE,
    version: VERSION,
    standby_current: STANDBY_CURRENT,
    max_current: MAX_CURRENT,
};

/// Payload of the pack's `DEVICE_STATUS` reply.
pub const DEVICE_INFO: [u32; DEVICE_INFO_WORDS] = IDENTITY.words();
/// Payload of the pack's `ALL_STATUS` reply.
pub const ALL_STATUS: [u32; ALL_STATUS_WORDS] = IDENTITY.words();

/// The vibration attributes `GET_MEDIA_INFO` returns, Flycast's `0x3B07E010` in
/// the console's memory. The low two bytes are the frequency range, 7 to 59, that
/// the wiki gives; the top byte names source 1 the way the mode byte does. `0xE0`
/// is passed on as the model has it, uninterpreted.
pub const MEDIA_INFO: u32 = 0x10E0_073B;

/// The lowest and highest frequency byte the pack takes. Its pulsation rate is
/// `(byte + 1) / 2` Hz, so 4 Hz to 30 Hz.
pub const FREQUENCY_MIN: u8 = 7;
pub const FREQUENCY_MAX: u8 = 59;

/// The strongest power the word can ask for: three bits.
pub const POWER_MAX: u8 = 7;

// --------------------------------------------------------------- condition --

/// How the power changes over an effect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ramp {
    /// Steady at the power.
    None,
    /// From the power up to the strongest: the `0xP8` form, KallistiOS's
    /// "divergent".
    Up,
    /// From the power down to nothing: the `0x8P` form, "convergent".
    Down,
}

/// One `SET_CONDITION` word, decoded.
///
/// Most significant byte first: the mode (source in the high nibble, bit 0
/// continuous), the power byte, the frequency, the cycles. On at full power is
/// `0x1170_1A00`; stop is `0x1000_0000`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Condition {
    /// Which vibration source, 1–15. Zero is invalid.
    pub source: u8,
    /// Run until stopped (or until the auto-stop), rather than for the cycles.
    pub continuous: bool,
    /// 0 is stop, 1–7 is the strength. A ramp's is where it starts.
    pub power: u8,
    pub ramp: Ramp,
    /// The pulsation frequency byte, as sent; see [`FREQUENCY_MIN`].
    pub frequency: u8,
    /// One cycle more than this runs. Zero unless there is a ramp.
    pub cycles: u8,
}

impl Condition {
    #[must_use]
    pub const fn parse(word: u32) -> Self {
        let mode = (word >> 24) as u8;
        let power = (word >> 16) as u8;
        // The power byte has a forward intensity in bits 6–4 and a backward one
        // in bits 2–0; a valid word sets only one, so the larger is the one that
        // was meant. Bit 3 ramps up, bit 7 ramps down.
        let forward = (power >> 4) & 0x07;
        let backward = power & 0x07;
        let ramp = if power & 0x80 != 0 {
            Ramp::Down
        } else if power & 0x08 != 0 {
            Ramp::Up
        } else {
            Ramp::None
        };
        Self {
            source: mode >> 4,
            continuous: mode & 0x01 != 0,
            power: if forward > backward {
                forward
            } else {
                backward
            },
            ramp,
            frequency: (word >> 8) as u8,
            cycles: word as u8,
        }
    }

    /// How long the effect lasts on its own, in milliseconds: one more cycle
    /// than [`Condition::cycles`] at the pulsation rate. The rate is clamped into
    /// the pack's range, since a byte outside it names no rate at all.
    #[must_use]
    pub const fn effect_ms(&self) -> u32 {
        let f = if self.frequency < FREQUENCY_MIN {
            FREQUENCY_MIN
        } else if self.frequency > FREQUENCY_MAX {
            FREQUENCY_MAX
        } else {
            self.frequency
        };
        // A cycle at (f + 1) / 2 Hz is 2000 / (f + 1) ms.
        (self.cycles as u32 + 1) * 2000 / (f as u32 + 1)
    }

    /// What this word asks of the motor, given the auto-stop in force. `None`
    /// for a word to ignore.
    ///
    /// - Power 0 is a stop, **whatever else the word says**. A stop with source
    ///   0 is malformed, but a motor left running is worse than obeying it.
    /// - A start with source 0 is malformed, and KallistiOS says a pack refuses
    ///   it, so it changes nothing.
    /// - Continuous with no ramp runs until the auto-stop. Anything else runs
    ///   its own length, never past the auto-stop. A ramp is played as its
    ///   starting power for its length: the link carries one level.
    #[must_use]
    pub const fn run(&self, auto_stop: AutoStop) -> Option<Run> {
        if self.power == 0 {
            return Some(Run::STOP);
        }
        if self.source == 0 {
            return None;
        }
        let limit = auto_stop.ms();
        let ms = if self.continuous && matches!(self.ramp, Ramp::None) {
            limit
        } else {
            let own = self.effect_ms();
            if own < limit {
                own
            } else {
                limit
            }
        };
        Some(Run {
            power: self.power,
            ms,
        })
    }
}

/// One command for the motor: run at `power` for `ms` unless told otherwise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Run {
    /// 0–7; 0 is stop.
    pub power: u8,
    pub ms: u32,
}

impl Run {
    pub const STOP: Self = Self { power: 0, ms: 0 };
}

// --------------------------------------------------------------- auto-stop --

/// The pack's auto-stop time, which a game sets with `BLOCK_WRITE` and reads
/// with `BLOCK_READ`: `(n + 1) × 250` ms, so 250 ms to 64 s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AutoStop(pub u8);

impl AutoStop {
    /// Flycast's default, 5 s. Unmeasured on a real pack.
    pub const DEFAULT: Self = Self(19);

    #[must_use]
    pub const fn ms(self) -> u32 {
        (self.0 as u32 + 1) * 250
    }

    /// The setting's word, as `BLOCK_READ` returns it and `BLOCK_WRITE` carries
    /// it: in the console's memory a 16-bit 2, then the setting as a 16-bit
    /// value. What the 2 means, no source says.
    #[must_use]
    pub const fn word(self) -> u32 {
        0x0200_0000 | (self.0 as u32) << 8
    }

    /// The setting out of a `BLOCK_WRITE`'s data word: its third byte in the
    /// console's memory, which is what Flycast reads.
    #[must_use]
    pub const fn from_word(word: u32) -> Self {
        Self((word >> 8) as u8)
    }
}

// ------------------------------------------------------------------ replies --

/// What answering one frame produced: the reply, and a command for the motor if
/// the frame carried one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    pub reply: Result<usize, EncodeError>,
    pub run: Option<Run>,
}

/// The pack's state on the console side: what it was last told.
#[derive(Clone, Copy, Debug)]
pub struct Pack {
    /// The last condition word, which `GET_CONDITION` reads back.
    last: u32,
    auto_stop: AutoStop,
}

impl Default for Pack {
    fn default() -> Self {
        Self::new()
    }
}

impl Pack {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last: 0,
            auto_stop: AutoStop::DEFAULT,
        }
    }

    #[must_use]
    pub const fn auto_stop(&self) -> AutoStop {
        self.auto_stop
    }

    /// Answer one request addressed to the pack at `me`.
    pub fn respond(&mut self, request: &Request<'_>, host: u8, me: u8, out: &mut [u32]) -> Reply {
        let ack = |out: &mut [u32]| encode(command::ACK, host, me, &[], out);
        let not_ours =
            |out: &mut [u32]| encode(command::FUNCTION_NOT_SUPPORTED, host, me, &[], out);
        let (reply, run) = match *request {
            Request::DeviceRequest => (
                encode(command::DEVICE_STATUS, host, me, &DEVICE_INFO, out),
                None,
            ),
            Request::AllStatusRequest => (
                encode(command::ALL_STATUS, host, me, &ALL_STATUS, out),
                None,
            ),
            // The console is starting over with this device: nothing it asked
            // for before still stands.
            Request::Reset | Request::Shutdown => (ack(out), Some(Run::STOP)),
            Request::SetCondition { function, data } if function == function::VIBRATION => {
                // One source, so one word; any more would be for sources this
                // pack said it does not have.
                let run = data.first().and_then(|&word| {
                    self.last = word;
                    Condition::parse(word).run(self.auto_stop)
                });
                (ack(out), run)
            }
            Request::GetCondition { function } if function == function::VIBRATION => (
                encode(
                    command::DATA_TRANSFER,
                    host,
                    me,
                    &[function::VIBRATION, self.last],
                    out,
                ),
                None,
            ),
            Request::MemoryInfo { function } if function == function::VIBRATION => (
                encode(
                    command::DATA_TRANSFER,
                    host,
                    me,
                    &[function::VIBRATION, MEDIA_INFO],
                    out,
                ),
                None,
            ),
            Request::BlockRead { function, .. } if function == function::VIBRATION => (
                encode(
                    command::DATA_TRANSFER,
                    host,
                    me,
                    &[function::VIBRATION, 0, self.auto_stop.word()],
                    out,
                ),
                None,
            ),
            Request::BlockWrite { function, data, .. } if function == function::VIBRATION => {
                if let Some(&word) = data.first() {
                    self.auto_stop = AutoStop::from_word(word);
                }
                (ack(out), None)
            }
            Request::SetCondition { .. }
            | Request::GetCondition { .. }
            | Request::MemoryInfo { .. }
            | Request::BlockRead { .. }
            | Request::BlockWrite { .. } => (not_ours(out), None),
            Request::Commit { .. } | Request::Unsupported => {
                (encode(command::UNKNOWN_COMMAND, host, me, &[], out), None)
            }
        };
        Reply { reply, run }
    }
}

// -------------------------------------------------------------------- motor --

/// No Maple frames for this long and the console is taken to have stopped
/// driving the bus — a hang, a reset — and the motor stops. A console polls
/// every video frame, so this is thirty polls missed.
pub const QUIET_MS: u64 = 500;

/// How often a running motor looks for frames. With [`QUIET_MS`] it bounds how
/// long a motor outlives its console: under 0.7 s.
pub const CHECK_MS: u64 = 100;

/// The power the controller should be playing, over time, from the commands the
/// console sends and whether it is still there.
///
/// A real pack stops itself when an effect ends; the controller at the other end
/// of the link holds whatever it was last told. So every way a real pack would
/// stop has to be a stop here: the console's own, the effect running out, and
/// the console going away.
#[derive(Clone, Copy, Debug)]
pub struct Motor {
    power: u8,
    /// When the running effect ends on its own.
    until_ms: u64,
    /// The console's frame count when last looked at, and when it last moved.
    frames: u32,
    frames_moved_ms: u64,
}

impl Default for Motor {
    fn default() -> Self {
        Self::new()
    }
}

impl Motor {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            power: 0,
            until_ms: 0,
            frames: 0,
            frames_moved_ms: 0,
        }
    }

    /// A command from the console. The same command again starts its time over,
    /// which is how a game keeps a continuous effect going past the auto-stop.
    pub const fn command(&mut self, run: Run, now_ms: u64) {
        self.power = run.power;
        self.until_ms = now_ms + run.ms as u64;
        // A command is a frame: the console is there.
        self.frames_moved_ms = now_ms;
    }

    /// The console's running frame count at `now_ms`.
    pub const fn frames(&mut self, count: u32, now_ms: u64) {
        if count != self.frames {
            self.frames = count;
            self.frames_moved_ms = now_ms;
        }
    }

    /// The power to play at `now_ms`, after any stop that has come due.
    pub const fn power(&mut self, now_ms: u64) -> u8 {
        if self.power != 0
            && (now_ms >= self.until_ms || now_ms.saturating_sub(self.frames_moved_ms) >= QUIET_MS)
        {
            self.power = 0;
        }
        self.power
    }

    /// When to look again, if anything can change without a command: `None`
    /// while stopped.
    #[must_use]
    pub const fn next_check_ms(&self, now_ms: u64) -> Option<u64> {
        if self.power == 0 {
            return None;
        }
        let check = now_ms + CHECK_MS;
        Some(if self.until_ms < check {
            self.until_ms
        } else {
            check
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{address, checksum, decode, frame_word, MAX_TX_WORDS};

    // ------------------------------------------------------------ identity --

    /// No capture of a real pack is on file. The function word and its
    /// definition are the wiki's; the strings and currents are Flycast's model.
    #[test]
    fn identity_is_a_single_source_vibration_pack() {
        // KallistiOS reads the function as 0x00010000: byte-reversed, as ever.
        assert_eq!(DEVICE_INFO[0], function::VIBRATION);
        assert_eq!(DEVICE_INFO[0].swap_bytes(), 0x0001_0000);
        // Flycast's 0x00000101 in the console's memory.
        assert_eq!(DEVICE_INFO[1], 0x0000_0101u32.swap_bytes());
        assert_eq!(DEVICE_INFO[1] >> 24, 1, "one vibration source");
        assert_eq!((DEVICE_INFO[1] >> 16) & 0xFF, 1, "one at a time");
        assert_eq!(&DEVICE_INFO[2..4], &[0, 0]);

        let mut m = [0u8; ALL_STATUS_WORDS * 4];
        for (chunk, word) in m.as_chunks_mut::<4>().0.iter_mut().zip(ALL_STATUS) {
            *chunk = word.to_be_bytes();
        }
        assert_eq!(m[16], 0xFF, "all regions");
        assert_eq!(&m[18..18 + PRODUCT_NAME.len()], PRODUCT_NAME.as_bytes());
        assert_eq!(m[18 + PRODUCT_NAME.len()], b' ', "space padded");
        assert_eq!(&m[48..48 + SEGA_LICENCE.len()], SEGA_LICENCE.as_bytes());
        assert_eq!(&m[112..112 + VERSION.len()], VERSION.as_bytes());
        // 20 mA and 160 mA in tenths, little-endian in the image.
        assert_eq!(
            DEVICE_INFO[27],
            u32::from_be_bytes([0xC8, 0x00, 0x40, 0x06])
        );
    }

    #[test]
    // The asserts spell the wiki's formula out; `div_ceil` would hide it.
    #[allow(clippy::manual_div_ceil)]
    fn media_info_is_the_models_word_and_the_wikis_frequency_range() {
        assert_eq!(MEDIA_INFO, 0x3B07_E010u32.swap_bytes());
        assert_eq!(MEDIA_INFO & 0xFF, u32::from(FREQUENCY_MAX));
        assert_eq!((MEDIA_INFO >> 8) & 0xFF, u32::from(FREQUENCY_MIN));
        // "Fm:4 - 30Hz": the rate is (byte + 1) / 2.
        assert_eq!((FREQUENCY_MIN + 1) / 2, 4);
        assert_eq!((FREQUENCY_MAX + 1) / 2, 30);
    }

    // ----------------------------------------------------------- condition --

    #[test]
    fn the_benched_on_and_off_words_decode() {
        // The words that turned a real pack on and off from the Pulsar's own
        // Maple host.
        let on = Condition::parse(0x1170_1A00);
        assert_eq!(
            on,
            Condition {
                source: 1,
                continuous: true,
                power: 7,
                ramp: Ramp::None,
                frequency: 0x1A,
                cycles: 0,
            }
        );
        let off = Condition::parse(0x1000_0000);
        assert_eq!(off.source, 1);
        assert!(!off.continuous);
        assert_eq!(off.power, 0);
    }

    #[test]
    fn every_steady_power_decodes_from_the_high_nibble() {
        for p in 0..=POWER_MAX {
            let word = 0x1100_1A00 | u32::from(p) << 20;
            assert_eq!(Condition::parse(word).power, p);
            assert_eq!(Condition::parse(word).ramp, Ramp::None);
        }
    }

    #[test]
    fn ramps_decode_with_their_starting_power() {
        // The wiki's forms: 0xP8 up from P, 0x8P down from P.
        let up = Condition::parse(0x1038_1A09);
        assert_eq!((up.power, up.ramp, up.cycles), (3, Ramp::Up, 9));
        let down = Condition::parse(0x1085_1A09);
        assert_eq!((down.power, down.ramp), (5, Ramp::Down));
        // And the three stops the wiki lists.
        for byte in [0x00u32, 0x08, 0x80] {
            assert_eq!(Condition::parse(0x1000_0000 | byte << 16).power, 0);
        }
    }

    #[test]
    fn a_stop_is_a_stop_whatever_else_the_word_says() {
        for word in [0x1000_0000, 0x1100_1A00, 0x0000_0000, 0x0180_3B05] {
            assert_eq!(
                Condition::parse(word).run(AutoStop::DEFAULT),
                Some(Run::STOP),
                "{word:#010x}"
            );
        }
    }

    #[test]
    fn a_start_for_source_zero_is_ignored() {
        assert_eq!(Condition::parse(0x0170_1A00).run(AutoStop::DEFAULT), None);
    }

    #[test]
    fn continuous_runs_until_the_auto_stop() {
        let run = Condition::parse(0x1170_1A00).run(AutoStop::DEFAULT);
        assert_eq!(
            run,
            Some(Run {
                power: 7,
                ms: 5_000
            })
        );
        let run = Condition::parse(0x1130_1A00).run(AutoStop(3));
        assert_eq!(
            run,
            Some(Run {
                power: 3,
                ms: 1_000
            })
        );
    }

    #[test]
    fn one_shot_runs_its_own_cycles() {
        // Not continuous, no ramp: one cycle. At 0x1A that is 13.5 Hz, 74 ms.
        let run = Condition::parse(0x1070_1A00).run(AutoStop::DEFAULT);
        assert_eq!(run, Some(Run { power: 7, ms: 74 }));
        // The slowest rate, 4 Hz: 250 ms.
        assert_eq!(Condition::parse(0x1070_0700).effect_ms(), 250);
        // The fastest, 30 Hz: 33 ms.
        assert_eq!(Condition::parse(0x1070_3B00).effect_ms(), 33);
    }

    #[test]
    fn a_ramp_runs_its_cycles_even_when_continuous() {
        // Ten cycles at 13.5 Hz.
        let run = Condition::parse(0x1138_1A09).run(AutoStop::DEFAULT);
        assert_eq!(run, Some(Run { power: 3, ms: 740 }));
    }

    #[test]
    fn nothing_outlasts_the_auto_stop() {
        // 256 cycles at 4 Hz would be 64 s.
        let run = Condition::parse(0x1038_07FF).run(AutoStop::DEFAULT);
        assert_eq!(
            run,
            Some(Run {
                power: 3,
                ms: 5_000
            })
        );
    }

    #[test]
    fn a_frequency_outside_the_range_is_clamped_into_it() {
        assert_eq!(Condition::parse(0x1070_0000).effect_ms(), 250);
        assert_eq!(Condition::parse(0x1070_FF00).effect_ms(), 33);
    }

    // ----------------------------------------------------------- auto-stop --

    #[test]
    fn auto_stop_spans_a_quarter_second_to_a_minute() {
        assert_eq!(AutoStop::DEFAULT.ms(), 5_000);
        assert_eq!(AutoStop(0).ms(), 250);
        assert_eq!(AutoStop(255).ms(), 64_000);
    }

    #[test]
    fn auto_stop_word_is_the_models_layout_both_ways() {
        // In the console's memory: 02 00, then the setting little-endian.
        assert_eq!(AutoStop(19).word().to_be_bytes(), [0x02, 0x00, 0x13, 0x00]);
        for n in [0u8, 1, 19, 200, 255] {
            assert_eq!(AutoStop::from_word(AutoStop(n).word()), AutoStop(n));
        }
    }

    // ------------------------------------------------------------- replies --

    fn request_of(cmd: u8, payload: &[u32]) -> ([u32; 64], usize) {
        let mut words = [0u32; 64];
        words[0] = frame_word(cmd, SUB_SLOT_3, address::HOST_A, payload.len() as u8);
        words[1..1 + payload.len()].copy_from_slice(payload);
        words[1 + payload.len()] = u32::from(checksum(&words[..1 + payload.len()]));
        (words, 2 + payload.len())
    }

    /// Send `cmd` to the pack and decode what it says back.
    fn ask(pack: &mut Pack, cmd: u8, payload: &[u32]) -> (u8, [u32; 64], usize, Option<Run>) {
        let (words, len) = request_of(cmd, payload);
        let frame = decode(&words[..len]).expect("a well-formed request");
        let mut out = [0u32; MAX_TX_WORDS];
        let r = pack.respond(
            &Request::parse(&frame),
            address::HOST_A,
            SUB_SLOT_3,
            &mut out,
        );
        let n = r.reply.expect("every reply fits");
        let mut rx = [0u32; MAX_TX_WORDS];
        for (slot, word) in rx.iter_mut().zip(&out[1..n]) {
            *slot = word.swap_bytes();
        }
        let reply = decode(&rx[..n - 1]).expect("our own encoding decodes");
        assert_eq!(reply.header.sender, SUB_SLOT_3);
        assert_eq!(reply.header.recipient, address::HOST_A);
        let mut payload = [0u32; 64];
        let k = reply.payload.len().min(64);
        payload[..k].copy_from_slice(&reply.payload[..k]);
        (reply.header.command, payload, reply.payload.len(), r.run)
    }

    #[test]
    fn the_pack_answers_identity_requests() {
        let mut pack = Pack::new();
        let (cmd, payload, n, run) = ask(&mut pack, command::DEVICE_REQUEST, &[]);
        assert_eq!(
            (cmd, n, run),
            (command::DEVICE_STATUS, DEVICE_INFO_WORDS, None)
        );
        assert_eq!(&payload[..n], &DEVICE_INFO[..]);
        let (cmd, _, n, _) = ask(&mut pack, command::ALL_STATUS_REQUEST, &[]);
        assert_eq!((cmd, n), (command::ALL_STATUS, ALL_STATUS_WORDS));
    }

    #[test]
    fn set_condition_is_acknowledged_and_handed_on() {
        let mut pack = Pack::new();
        let (cmd, _, n, run) = ask(
            &mut pack,
            command::SET_CONDITION,
            &[function::VIBRATION, 0x1150_1A00],
        );
        assert_eq!((cmd, n), (command::ACK, 0));
        assert_eq!(
            run,
            Some(Run {
                power: 5,
                ms: 5_000
            })
        );
        let (_, _, _, run) = ask(
            &mut pack,
            command::SET_CONDITION,
            &[function::VIBRATION, 0x1000_0000],
        );
        assert_eq!(run, Some(Run::STOP));
    }

    #[test]
    fn get_condition_reads_back_the_last_word() {
        let mut pack = Pack::new();
        let (cmd, payload, n, _) = ask(&mut pack, command::GET_CONDITION, &[function::VIBRATION]);
        assert_eq!(cmd, command::DATA_TRANSFER);
        assert_eq!(&payload[..n], &[function::VIBRATION, 0]);
        ask(
            &mut pack,
            command::SET_CONDITION,
            &[function::VIBRATION, 0x1170_1A00],
        );
        let (_, payload, n, _) = ask(&mut pack, command::GET_CONDITION, &[function::VIBRATION]);
        assert_eq!(&payload[..n], &[function::VIBRATION, 0x1170_1A00]);
    }

    #[test]
    fn media_info_is_the_vibration_attributes() {
        let mut pack = Pack::new();
        let (cmd, payload, n, _) = ask(
            &mut pack,
            command::GET_MEMORY_INFO,
            &[function::VIBRATION, 0],
        );
        assert_eq!(cmd, command::DATA_TRANSFER);
        assert_eq!(&payload[..n], &[function::VIBRATION, MEDIA_INFO]);
    }

    #[test]
    fn the_auto_stop_is_written_read_back_and_used() {
        let mut pack = Pack::new();
        let (_, payload, n, _) = ask(&mut pack, command::BLOCK_READ, &[function::VIBRATION, 0]);
        assert_eq!(
            &payload[..n],
            &[function::VIBRATION, 0, AutoStop::DEFAULT.word()]
        );

        let (cmd, _, _, run) = ask(
            &mut pack,
            command::BLOCK_WRITE,
            &[function::VIBRATION, 0, AutoStop(7).word()],
        );
        assert_eq!((cmd, run), (command::ACK, None));
        assert_eq!(pack.auto_stop(), AutoStop(7));
        let (_, payload, n, _) = ask(&mut pack, command::BLOCK_READ, &[function::VIBRATION, 0]);
        assert_eq!(&payload[..n], &[function::VIBRATION, 0, AutoStop(7).word()]);

        let (_, _, _, run) = ask(
            &mut pack,
            command::SET_CONDITION,
            &[function::VIBRATION, 0x1170_1A00],
        );
        assert_eq!(
            run,
            Some(Run {
                power: 7,
                ms: 2_000
            })
        );
    }

    #[test]
    fn a_reset_stops_the_motor() {
        let mut pack = Pack::new();
        for cmd in [command::RESET, command::SHUTDOWN] {
            let (reply, _, _, run) = ask(&mut pack, cmd, &[]);
            assert_eq!((reply, run), (command::ACK, Some(Run::STOP)));
        }
    }

    #[test]
    fn other_functions_and_commands_are_refused() {
        let mut pack = Pack::new();
        let (cmd, _, _, run) = ask(
            &mut pack,
            command::SET_CONDITION,
            &[function::TIMER, 0x1170_1A00],
        );
        assert_eq!((cmd, run), (command::FUNCTION_NOT_SUPPORTED, None));
        let (cmd, _, _, _) = ask(&mut pack, command::GET_CONDITION, &[function::STORAGE]);
        assert_eq!(cmd, command::FUNCTION_NOT_SUPPORTED);
        let (cmd, _, _, _) = ask(
            &mut pack,
            command::GET_LAST_ERROR,
            &[function::VIBRATION, 0],
        );
        assert_eq!(cmd, command::UNKNOWN_COMMAND);
        // And a refused word is not read back as the last one.
        let (_, payload, n, _) = ask(&mut pack, command::GET_CONDITION, &[function::VIBRATION]);
        assert_eq!(&payload[..n], &[function::VIBRATION, 0]);
    }

    // --------------------------------------------------------------- motor --

    const ON: Run = Run {
        power: 6,
        ms: 5_000,
    };

    #[test]
    fn a_stopped_motor_needs_no_looking_at() {
        let mut m = Motor::new();
        assert_eq!(m.power(1_000), 0);
        assert_eq!(m.next_check_ms(1_000), None);
    }

    #[test]
    fn the_consoles_own_stop_stops_at_once() {
        let mut m = Motor::new();
        m.command(ON, 1_000);
        assert_eq!(m.power(1_010), 6);
        m.command(Run::STOP, 1_020);
        assert_eq!(m.power(1_020), 0);
        assert_eq!(m.next_check_ms(1_020), None);
    }

    #[test]
    fn an_effect_ends_on_its_own_time() {
        let mut m = Motor::new();
        m.command(Run { power: 4, ms: 74 }, 1_000);
        m.frames(1, 1_050);
        assert_eq!(m.power(1_073), 4);
        // The check falls on the end, not a whole check period later.
        assert_eq!(m.next_check_ms(1_050), Some(1_074));
        assert_eq!(m.power(1_074), 0);
    }

    #[test]
    fn continuous_stops_at_the_auto_stop_with_no_new_command() {
        let mut m = Motor::new();
        m.command(ON, 1_000);
        let mut now = 1_000;
        // The console keeps polling; the game says nothing more.
        while now < 5_900 {
            now += CHECK_MS;
            m.frames(now as u32, now);
            assert_eq!(m.power(now), 6, "at {now}");
        }
        now = 6_000;
        m.frames(now as u32, now);
        assert_eq!(m.power(now), 0);
    }

    #[test]
    fn the_same_command_again_starts_its_time_over() {
        let mut m = Motor::new();
        m.command(ON, 1_000);
        m.command(ON, 4_000);
        m.frames(1, 5_500);
        assert_eq!(m.power(5_500), 6);
        assert_eq!(m.power(9_000), 0);
    }

    #[test]
    fn a_bus_that_goes_quiet_stops_the_motor() {
        let mut m = Motor::new();
        m.command(ON, 1_000);
        m.frames(7, 1_000);
        // Frames until 1 200, then nothing: the game has hung.
        m.frames(8, 1_200);
        let mut now = 1_200;
        while m.power(now) != 0 {
            now = m.next_check_ms(now).expect("running, so checked");
            m.frames(8, now);
        }
        assert!(now >= 1_200 + QUIET_MS);
        assert!(now <= 1_200 + QUIET_MS + CHECK_MS, "stopped at {now}");
    }

    #[test]
    fn a_console_still_polling_keeps_it_running() {
        let mut m = Motor::new();
        m.command(ON, 1_000);
        for (i, now) in (1_100..4_000).step_by(100).enumerate() {
            m.frames(i as u32 + 1, now);
            assert_eq!(m.power(now), 6);
        }
    }

    #[test]
    fn a_stale_frame_count_does_not_stop_a_fresh_command() {
        // The count was last read long ago; the command itself proves the
        // console is there.
        let mut m = Motor::new();
        m.frames(5, 0);
        m.command(ON, 60_000);
        m.frames(5, 60_000);
        assert_eq!(m.power(60_100), 6);
    }
}
