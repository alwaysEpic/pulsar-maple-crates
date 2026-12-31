// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The keyboard: its device-info block, its condition words and its replies.
//!
//! From Sega's "Maple Bus 1.0 Function Type Specifications FT6: Keyboard", revision
//! 0.90 (<https://segaretro.org/images/2/24/Ft6_090e.pdf>); figure numbers below are
//! its. Key codes are USB HID's keyboard usages, and so is the modifier byte, so a HID
//! keyboard's report needs no translation, only the order [`Held`] keeps.
//!
//! A keyboard is a peripheral of its own. The bus lets one peripheral name several
//! functions, but a game that looks for a keyboard may not find one inside a controller.

use crate::{
    command, encode, function,
    identity::{Identity, ALL_STATUS_WORDS, DEVICE_INFO_WORDS, SEGA_LICENCE},
    EncodeError, Frame,
};

/// Keys a condition can hold beside the modifiers.
pub const MAX_KEYS: usize = 6;
/// The code a keyboard puts in every place when more than [`MAX_KEYS`] are down.
pub const ROLLOVER: u8 = 0x01;

/// Bits of [`Condition::modifiers`] (figure 4-4). A set bit is a key held down.
pub mod modifier {
    pub const LEFT_CTRL: u8 = 1 << 0;
    pub const LEFT_SHIFT: u8 = 1 << 1;
    pub const LEFT_ALT: u8 = 1 << 2;
    /// S1, a PC keyboard's left GUI key.
    pub const S1: u8 = 1 << 3;
    pub const RIGHT_CTRL: u8 = 1 << 4;
    pub const RIGHT_SHIFT: u8 = 1 << 5;
    pub const RIGHT_ALT: u8 = 1 << 6;
    /// S2, a PC keyboard's right GUI key.
    pub const S2: u8 = 1 << 7;
}

/// Bits of [`Condition::leds`] (figure 4-5). The low three are a HID keyboard's too.
pub mod led {
    pub const NUM_LOCK: u8 = 1 << 0;
    pub const CAPS_LOCK: u8 = 1 << 1;
    pub const SCROLL_LOCK: u8 = 1 << 2;
    pub const KANA: u8 = 1 << 5;
    pub const POWER: u8 = 1 << 6;
    pub const SHIFT: u8 = 1 << 7;
}

/// Keyboard state, ready to answer `GET_CONDITION`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Condition {
    /// Mask of [`modifier`] bits.
    pub modifiers: u8,
    /// Mask of [`led`] bits: which are lit.
    pub leds: u8,
    /// The keys down, in the order they were pressed, with no gaps; 0 after the last.
    pub keys: [u8; MAX_KEYS],
}

impl Condition {
    /// No key down, no LED lit.
    pub const NEUTRAL: Self = Self {
        modifiers: 0,
        leds: 0,
        keys: [0; MAX_KEYS],
    };

    /// The two condition words, natural order: in the console's memory the bytes read
    /// modifiers, LEDs, then the six keys (figure 4-3).
    #[must_use]
    pub const fn to_words(&self) -> [u32; 2] {
        let k = self.keys;
        [
            u32::from_be_bytes([self.modifiers, self.leds, k[0], k[1]]),
            u32::from_be_bytes([k[2], k[3], k[4], k[5]]),
        ]
    }

    /// Payload of the `DATA_TRANSFER` reply to `GET_CONDITION`.
    #[must_use]
    pub const fn reply_payload(&self) -> [u32; 3] {
        condition_reply(self.to_words())
    }
}

/// The `DATA_TRANSFER` payload for two condition words: the function code first.
#[must_use]
pub const fn condition_reply(words: [u32; 2]) -> [u32; 3] {
    [function::KEYBOARD, words[0], words[1]]
}

/// The keys down, in the order they were pressed.
///
/// The console wants that order (figure 4-6), and at least one game reads a new key only
/// from the end of the list. Not every HID keyboard keeps it, so it is kept here: a
/// released key leaves and the later ones move up, then a new key joins at the end.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Held {
    keys: [u8; MAX_KEYS],
}

impl Held {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            keys: [0; MAX_KEYS],
        }
    }

    /// Take the keys a report says are down, in any order, zeros ignored, and return
    /// [`Condition::keys`]. More than [`MAX_KEYS`], or a report that is itself a rollover
    /// error, answers with [`ROLLOVER`] in every place and changes nothing here, so the
    /// order survives it.
    pub fn update(&mut self, down: &[u8]) -> [u8; MAX_KEYS] {
        let mut next = [0; MAX_KEYS];
        let mut n = 0;
        let still = self.keys.iter().filter(|k| down.contains(k));
        for &k in still.chain(down).filter(|&&k| k != 0) {
            if k == ROLLOVER {
                return [ROLLOVER; MAX_KEYS];
            }
            if next[..n].contains(&k) {
                continue;
            }
            if n == MAX_KEYS {
                return [ROLLOVER; MAX_KEYS];
            }
            next[n] = k;
            n += 1;
        }
        self.keys = next;
        next
    }
}

/// The [`led`] mask a `SET_CONDITION` for the keyboard carries (figure 4-1). `None` for
/// any other frame.
#[must_use]
pub fn leds_set(frame: &Frame<'_>) -> Option<u8> {
    match frame.payload {
        [function::KEYBOARD, word, ..] if frame.header.command == command::SET_CONDITION => {
            Some(word.to_be_bytes()[0])
        }
        _ => None,
    }
}

/// Answer one frame addressed to the keyboard at `me`, given its current condition
/// words. Writes the transmit stream to `out` and returns its length. `SET_CONDITION` is
/// acknowledged; what it sets is [`leds_set`]'s. Whether the frame was for `me` at all is
/// the caller's check.
pub fn respond(
    frame: &Frame<'_>,
    me: u8,
    condition: [u32; 2],
    out: &mut [u32],
) -> Result<usize, EncodeError> {
    let host = frame.header.sender;
    let ours = frame.payload.first() == Some(&function::KEYBOARD);
    match frame.header.command {
        command::DEVICE_REQUEST => encode(command::DEVICE_STATUS, host, me, &DEVICE_INFO, out),
        command::ALL_STATUS_REQUEST => encode(command::ALL_STATUS, host, me, &ALL_STATUS, out),
        command::RESET | command::SHUTDOWN => encode(command::ACK, host, me, &[], out),
        command::GET_CONDITION if ours => {
            let reply = condition_reply(condition);
            encode(command::DATA_TRANSFER, host, me, &reply, out)
        }
        command::SET_CONDITION if ours => encode(command::ACK, host, me, &[], out),
        command::GET_CONDITION | command::SET_CONDITION => {
            encode(command::FUNCTION_NOT_SUPPORTED, host, me, &[], out)
        }
        _ => encode(command::UNKNOWN_COMMAND, host, me, &[], out),
    }
}

/// Function data (figure 3-3), one field a byte: language 2, US; type 5, 104 keys; no
/// LEDs named; and the top bit of the last, the keyboard runs its own LEDs.
pub const FUNCTION_DATA: u32 = 0x0205_0080;

/// The keyboard as it describes itself. The currents are BlueRetro's. The version string
/// is the specification's own example: no real keyboard's was found.
pub const IDENTITY: Identity = Identity {
    functions: function::KEYBOARD,
    function_data: [FUNCTION_DATA, 0, 0],
    region: 0xFF,
    direction: 0x00,
    product_name: "Keyboard",
    licence: SEGA_LICENCE,
    version: "Version 1.000,1998/05/11,315-6125-AB   ,",
    standby_current: 350,
    max_current: 400,
};

/// Payload of the `DEVICE_STATUS` reply.
pub const DEVICE_INFO: [u32; DEVICE_INFO_WORDS] = IDENTITY.words();
/// Payload of the `ALL_STATUS` reply.
pub const ALL_STATUS: [u32; ALL_STATUS_WORDS] = IDENTITY.words();

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::{address, checksum, decode, frame_word, MAX_RX_WORDS, MAX_TX_WORDS};
    use std::{vec, vec::Vec};

    // HID usages of the keys in the specification's example.
    const A: u8 = 0x04;
    const H: u8 = 0x0B;
    const I: u8 = 0x0C;
    const M: u8 = 0x10;
    const O: u8 = 0x12;
    const Q: u8 = 0x14;
    const T: u8 = 0x17;
    const Y: u8 = 0x1C;

    /// Figure 4-6, step by step: the modifiers, the keys down (given out of order, as a
    /// keyboard that does not keep it would), and the eight bytes the console must read.
    #[test]
    fn the_specifications_example_holds() {
        let steps: &[(u8, &[u8], [u8; 8])] = &[
            (0x00, &[], [0; 8]),
            (0x40, &[], [0x40, 0, 0, 0, 0, 0, 0, 0]),
            (0x40, &[A], [0x40, 0, A, 0, 0, 0, 0, 0]),
            (0x40, &[H, A], [0x40, 0, A, H, 0, 0, 0, 0]),
            (0x40, &[I, H, A], [0x40, 0, A, H, I, 0, 0, 0]),
            (0x40, &[M, I, H, A], [0x40, 0, A, H, I, M, 0, 0]),
            (0x42, &[M, I, H, A], [0x42, 0, A, H, I, M, 0, 0]),
            (0x42, &[O, M, I, H, A], [0x42, 0, A, H, I, M, O, 0]),
            (0x42, &[T, O, M, I, H, A], [0x42, 0, A, H, I, M, O, T]),
            (0x42, &[T, Q, O, M, I, H, A], [0x42, 0, 1, 1, 1, 1, 1, 1]),
            // The figure's next row has no Q, so it came up with A.
            (0x42, &[T, O, M, I, H], [0x42, 0, H, I, M, O, T, 0]),
            (0x42, &[T, O, I], [0x42, 0, I, O, T, 0, 0, 0]),
            (0x02, &[T, O, I], [0x02, 0, I, O, T, 0, 0, 0]),
            (0x02, &[T, O], [0x02, 0, O, T, 0, 0, 0, 0]),
            (0x02, &[Y, T], [0x02, 0, T, Y, 0, 0, 0, 0]),
            (0x02, &[Y], [0x02, 0, Y, 0, 0, 0, 0, 0]),
            (0x00, &[Y], [0x00, 0, Y, 0, 0, 0, 0, 0]),
            (0x00, &[], [0; 8]),
        ];
        let mut held = Held::new();
        for (i, (modifiers, down, want)) in steps.iter().enumerate() {
            let c = Condition {
                modifiers: *modifiers,
                leds: 0,
                keys: held.update(down),
            };
            // What the console holds once its DMA has reversed each word.
            let [a, b] = c.to_words().map(u32::to_be_bytes);
            assert_eq!([a, b].concat(), want, "step {i}");
        }
    }

    #[test]
    fn a_keyboards_own_rollover_report_keeps_the_order() {
        let mut held = Held::new();
        held.update(&[T]);
        held.update(&[A, T]);
        assert_eq!(held.update(&[ROLLOVER; 6]), [ROLLOVER; 6]);
        assert_eq!(held.update(&[A, T, 0, 0, 0, 0]), [T, A, 0, 0, 0, 0]);
    }

    #[test]
    fn gaps_and_repeats_in_a_report_are_closed_up() {
        assert_eq!(Held::new().update(&[0, A, 0, A, H, 0]), [A, H, 0, 0, 0, 0]);
    }

    #[test]
    fn device_info_reads_as_the_specification_lays_it_out() {
        assert_eq!(DEVICE_INFO[0].to_be_bytes(), [0, 0, 0, 0x40]);
        assert_eq!(DEVICE_INFO[1].to_be_bytes(), [0x02, 0x05, 0x00, 0x80]);
        assert_eq!(&DEVICE_INFO[2..4], &[0, 0]);
        assert_eq!(DEVICE_INFO[4].to_be_bytes(), [0xFF, 0x00, b'K', b'e']);
        // 35.0 mA and 40.0 mA, each little-endian.
        assert_eq!(DEVICE_INFO[27].to_be_bytes(), [0x5E, 0x01, 0x90, 0x01]);
    }

    /// The reply to `cmd` as the console decodes it: its command and payload.
    fn reply_to(cmd: u8, payload: &[u32], condition: [u32; 2]) -> (u8, Vec<u32>) {
        let mut req = vec![frame_word(
            cmd,
            address::PORT_A_MAIN,
            address::HOST_A,
            payload.len() as u8,
        )];
        req.extend_from_slice(payload);
        req.push(u32::from(checksum(&req)));
        let frame = decode(&req).unwrap();
        let mut tx = [0u32; MAX_TX_WORDS];
        let len = respond(&frame, address::PORT_A_MAIN, condition, &mut tx).unwrap();
        let mut rx = [0u32; MAX_RX_WORDS];
        for (slot, w) in rx.iter_mut().zip(&tx[1..len - 1]) {
            *slot = w.swap_bytes();
        }
        rx[len - 2] = tx[len - 1] >> 24;
        let reply = decode(&rx[..len - 1]).unwrap();
        assert_eq!(reply.header.recipient, address::HOST_A);
        assert_eq!(reply.header.sender, address::PORT_A_MAIN);
        (reply.header.command, reply.payload.to_vec())
    }

    #[test]
    fn every_command_gets_the_specifications_reply() {
        let c = Condition {
            modifiers: modifier::LEFT_SHIFT,
            leds: led::CAPS_LOCK,
            keys: [A, 0, 0, 0, 0, 0],
        };
        let ask = |cmd, payload: &[u32]| reply_to(cmd, payload, c.to_words());
        assert_eq!(
            ask(command::DEVICE_REQUEST, &[]),
            (command::DEVICE_STATUS, DEVICE_INFO.to_vec())
        );
        assert_eq!(
            ask(command::ALL_STATUS_REQUEST, &[]),
            (command::ALL_STATUS, ALL_STATUS.to_vec())
        );
        assert_eq!(
            ask(command::GET_CONDITION, &[function::KEYBOARD]),
            (
                command::DATA_TRANSFER,
                vec![function::KEYBOARD, 0x0202_0400, 0]
            )
        );
        let ack = (command::ACK, vec![]);
        assert_eq!(ask(command::SET_CONDITION, &[function::KEYBOARD, 0]), ack);
        assert_eq!(ask(command::RESET, &[]), ack);
        assert_eq!(ask(command::SHUTDOWN, &[]), ack);
        let not_ours = (command::FUNCTION_NOT_SUPPORTED, vec![]);
        for cmd in [command::GET_CONDITION, command::SET_CONDITION] {
            assert_eq!(ask(cmd, &[function::CONTROLLER]), not_ours);
        }
        assert_eq!(
            ask(command::BLOCK_READ, &[function::KEYBOARD, 0]),
            (command::UNKNOWN_COMMAND, vec![])
        );
    }

    #[test]
    fn only_a_set_condition_for_the_keyboard_sets_leds() {
        let leds = |cmd, payload: &[u32]| {
            leds_set(&Frame {
                header: crate::Header::parse(frame_word(cmd, 0x20, 0, payload.len() as u8)),
                payload,
            })
        };
        let set = command::SET_CONDITION;
        assert_eq!(
            leds(set, &[function::KEYBOARD, 0x0300_0000]),
            Some(led::NUM_LOCK | led::CAPS_LOCK)
        );
        assert_eq!(leds(set, &[function::VIBRATION, 0x0300_0000]), None);
        assert_eq!(leds(set, &[function::KEYBOARD]), None);
        assert_eq!(leds(command::GET_CONDITION, &[function::KEYBOARD, 0]), None);
    }
}
