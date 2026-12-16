// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The standard controller: its device-info block and its condition words.
//!
//! The bridge presents itself as the OEM controller because that is what a
//! Pulsar relays: Pulsar reads a real Dreamcast controller and ships its state
//! over BLE (the Pulsar firmware's `maple_protocol::controller_state`,
//! <https://github.com/alwaysEpic/pulsar-dreamcast-ble/blob/main/maple-protocol/src/controller_state.rs>).
//! The [`Condition`] fields are that state's fields, so the BLE side maps one
//! onto the other without translation: buttons as an active-high mask in Maple bit order
//! (`ButtonState::to_raw`), triggers 0 to 255, stick 0 to 255 with 128 centred.

use crate::{
    command, encode, function,
    identity::{Identity, ALL_STATUS_WORDS, DEVICE_INFO_WORDS, SEGA_LICENCE},
    EncodeError, Frame,
};

/// Button bits, Maple order. In [`Condition::buttons`] a set bit means pressed;
/// on the wire the word is inverted (0 = pressed). Bits 12 to 15 are the second
/// D-pad, which the OEM controller does not have.
pub mod button {
    pub const C: u16 = 1 << 0;
    pub const B: u16 = 1 << 1;
    pub const A: u16 = 1 << 2;
    pub const START: u16 = 1 << 3;
    pub const UP: u16 = 1 << 4;
    pub const DOWN: u16 = 1 << 5;
    pub const LEFT: u16 = 1 << 6;
    pub const RIGHT: u16 = 1 << 7;
    pub const Z: u16 = 1 << 8;
    pub const Y: u16 = 1 << 9;
    pub const X: u16 = 1 << 10;
    pub const D: u16 = 1 << 11;
}

/// Controller state as Pulsar reports it, ready to answer `GET_CONDITION`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Condition {
    /// Active-high mask of [`button`] bits.
    pub buttons: u16,
    /// 0 released, 255 fully pressed.
    pub trigger_l: u8,
    pub trigger_r: u8,
    /// 0 left, 128 centre, 255 right.
    pub stick_x: u8,
    /// 0 up, 128 centre, 255 down.
    pub stick_y: u8,
}

impl Condition {
    /// Nothing pressed, stick centred. Not the all-zero value: a raw 0 stick is
    /// the upper-left corner.
    pub const NEUTRAL: Self = Self {
        buttons: 0,
        trigger_l: 0,
        trigger_r: 0,
        stick_x: 128,
        stick_y: 128,
    };

    /// The two condition words, natural order. Word 1 leaves the wire as
    /// L trigger, R trigger, then the inverted button mask high byte first;
    /// word 2 as the second stick (absent: centred) then Y, X. The console's
    /// byte-reversing DMA turns that into KallistiOS's `cont_cond_t`:
    /// `buttons` little-endian, `rtrig`, `ltrig`, `joyx`, `joyy`, `joy2x`, `joy2y`.
    #[must_use]
    pub const fn to_words(&self) -> [u32; 2] {
        let raw = !self.buttons;
        [
            u32::from_le_bytes([self.trigger_l, self.trigger_r, (raw >> 8) as u8, raw as u8]),
            u32::from_le_bytes([128, 128, self.stick_y, self.stick_x]),
        ]
    }

    /// Inverse of [`Self::to_words`]; the second stick is dropped.
    #[must_use]
    pub const fn from_words(words: [u32; 2]) -> Self {
        let [trigger_l, trigger_r, hi, lo] = words[0].to_le_bytes();
        let [_, _, stick_y, stick_x] = words[1].to_le_bytes();
        Self {
            buttons: !u16::from_be_bytes([hi, lo]),
            trigger_l,
            trigger_r,
            stick_x,
            stick_y,
        }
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
    [function::CONTROLLER, words[0], words[1]]
}

/// Answer one frame addressed to the controller at `me`, given its current
/// condition words. Writes the transmit stream to `out` and returns its length.
/// The reply table is DreamPicoPort's: identity for `DEVICE_REQUEST` and
/// `ALL_STATUS_REQUEST`, `ACK` for `RESET` and `SHUTDOWN`, the condition for a
/// `GET_CONDITION` naming the controller function, `FUNCTION_NOT_SUPPORTED` for
/// one naming anything else, and `UNKNOWN_COMMAND` for the rest. Whether the
/// frame was for `me` at all is the caller's check.
pub fn respond(
    frame: &Frame<'_>,
    me: u8,
    condition: [u32; 2],
    out: &mut [u32],
) -> Result<usize, EncodeError> {
    let host = frame.header.sender;
    match frame.header.command {
        command::DEVICE_REQUEST => encode(command::DEVICE_STATUS, host, me, &DEVICE_INFO, out),
        command::ALL_STATUS_REQUEST => encode(command::ALL_STATUS, host, me, &ALL_STATUS, out),
        command::RESET | command::SHUTDOWN => encode(command::ACK, host, me, &[], out),
        command::GET_CONDITION => {
            if frame.payload.first() == Some(&function::CONTROLLER) {
                let reply = condition_reply(condition);
                encode(command::DATA_TRANSFER, host, me, &reply, out)
            } else {
                encode(command::FUNCTION_NOT_SUPPORTED, host, me, &[], out)
            }
        }
        _ => encode(command::UNKNOWN_COMMAND, host, me, &[], out),
    }
}

/// Function data for the OEM controller: which controls it has. Bit order as the
/// Maple docs list it: 0 C, 1 B, 2 A, 3 Start, 4-7 D-pad, 8 Z, 9 Y, 10 X, 11 D,
/// 12-15 second D-pad, 16 R, 17 L, 18 X axis, 19 Y axis, 20-21 second stick.
/// The OEM pad has B, A, Start, the D-pad, Y, X, both triggers and one stick.
pub const FUNCTION_DATA: u32 = 0x000F_06FE;

/// Region byte: all regions.
pub const REGION: u8 = 0xFF;
/// Connector direction byte.
pub const DIRECTION: u8 = 0x00;
/// Product name, 30 bytes, space padded.
pub const PRODUCT_NAME: &str = "Dreamcast Controller";
/// Licence string, 60 bytes, space padded.
pub const LICENCE: &str = SEGA_LICENCE;
/// Free-form version string, 80 bytes, space padded; only in the `ALL_STATUS`
/// reply. This is the OEM controller's own.
pub const VERSION: &str =
    "Version 1.010,1998/09/28,315-6211-AB   ,Analog Module : The 4th Edition.5/8  +DF";
/// Standby and maximum current, in tenths of a milliamp.
pub const STANDBY_CURRENT: u16 = 430;
pub const MAX_CURRENT: u16 = 500;

/// The OEM controller as it describes itself. The strings and currents are the
/// real pad's, as DreamPicoPort's client reproduces them.
pub const IDENTITY: Identity = Identity {
    functions: function::CONTROLLER,
    function_data: [FUNCTION_DATA, 0, 0],
    region: REGION,
    direction: DIRECTION,
    product_name: PRODUCT_NAME,
    licence: LICENCE,
    version: VERSION,
    standby_current: STANDBY_CURRENT,
    max_current: MAX_CURRENT,
};

/// Payload of the `DEVICE_STATUS` reply.
pub const DEVICE_INFO: [u32; DEVICE_INFO_WORDS] = IDENTITY.words();
/// Payload of the `ALL_STATUS` reply.
pub const ALL_STATUS: [u32; ALL_STATUS_WORDS] = IDENTITY.words();

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{address, checksum, decode, frame_word, tx_bit_count, MAX_RX_WORDS, MAX_TX_WORDS};

    #[test]
    fn neutral_condition_words_are_the_known_idle_frame() {
        // Triggers 0, all buttons released (0xFFFF), both sticks centred.
        assert_eq!(Condition::NEUTRAL.to_words(), [0xFFFF_0000, 0x8080_8080]);
        assert_eq!(
            Condition::NEUTRAL.reply_payload(),
            [function::CONTROLLER, 0xFFFF_0000, 0x8080_8080]
        );
    }

    #[test]
    fn pressed_buttons_clear_bits_in_the_wire_order_kallistios_reads() {
        // A + Down, L half pulled, stick right.
        let c = Condition {
            buttons: button::A | button::DOWN,
            trigger_l: 0x7F,
            trigger_r: 0,
            stick_x: 0xFF,
            stick_y: 0x80,
        };
        let [w1, w2] = c.to_words();
        // Wire bytes of word 1: L, R, buttons high byte, buttons low byte.
        assert_eq!(w1.to_le_bytes(), [0x7F, 0x00, 0xFF, !(0x04 | 0x20)]);
        // Wire bytes of word 2: joy2 y, joy2 x, joy y, joy x.
        assert_eq!(w2.to_le_bytes(), [0x80, 0x80, 0x80, 0xFF]);
        assert_eq!(Condition::from_words([w1, w2]), c);
    }

    #[test]
    fn device_info_head_and_tail() {
        assert_eq!(DEVICE_INFO[0], function::CONTROLLER);
        assert_eq!(DEVICE_INFO[1], FUNCTION_DATA);
        assert_eq!(DEVICE_INFO[2], 0);
        assert_eq!(DEVICE_INFO[3], 0);
        // Region, direction, then "Dr" of the product name.
        assert_eq!(DEVICE_INFO[4], u32::from_be_bytes([0xFF, 0x00, b'D', b'r']));
        assert_eq!(DEVICE_INFO[5], u32::from_be_bytes(*b"eamc"));
        // Standby 430 = 0x01AE, max 500 = 0x01F4, both little-endian in memory.
        assert_eq!(DEVICE_INFO[27], 0xAE01_F401);
        assert_eq!(&ALL_STATUS[..28], &DEVICE_INFO[..]);
        assert_eq!(ALL_STATUS[28], u32::from_be_bytes(*b"Vers"));
        assert_eq!(ALL_STATUS[47], u32::from_be_bytes(*b" +DF"));
    }

    #[test]
    fn strings_read_straight_in_the_memory_image() {
        // The image is what the console holds after its DMA reverses each word,
        // so rebuilding it from the natural words is the round trip the BIOS does.
        let mut m = [0u8; ALL_STATUS_WORDS * 4];
        for (chunk, word) in m.as_chunks_mut::<4>().0.iter_mut().zip(ALL_STATUS) {
            *chunk = word.to_be_bytes();
        }
        assert_eq!(&m[18..38], PRODUCT_NAME.as_bytes());
        assert_eq!(&m[38..48], b"          ");
        assert_eq!(&m[48..103], LICENCE.as_bytes());
        assert_eq!(&m[112..192], VERSION.as_bytes());
        assert_eq!(VERSION.len(), 80);
    }

    #[test]
    fn condition_words_round_trip() {
        let c = Condition {
            buttons: button::A | button::DOWN | button::Z,
            trigger_l: 3,
            trigger_r: 250,
            stick_x: 17,
            stick_y: 200,
        };
        assert_eq!(Condition::from_words(c.to_words()), c);
        assert_eq!(c.reply_payload(), condition_reply(c.to_words()));
    }

    /// Send `cmd` with `payload` from the port A host to the controller, run the
    /// reply back through what the wire and the receiver do, and decode it.
    fn reply_to<'a>(
        cmd: u8,
        payload: &[u32],
        condition: [u32; 2],
        rx: &'a mut [u32; MAX_RX_WORDS],
    ) -> Frame<'a> {
        let mut req = [0u32; 4];
        let n = 1 + payload.len();
        req[0] = frame_word(
            cmd,
            address::PORT_A_MAIN,
            address::HOST_A,
            payload.len() as u8,
        );
        req[1..n].copy_from_slice(payload);
        req[n] = checksum(&req[..n]) as u32;
        let frame = decode(&req[..=n]).unwrap();
        let mut tx = [0u32; MAX_TX_WORDS];
        let len = respond(&frame, address::PORT_A_MAIN, condition, &mut tx).unwrap();
        assert_eq!(tx[0], tx_bit_count(len - 3));
        for (slot, w) in rx.iter_mut().zip(&tx[1..len - 1]) {
            *slot = w.swap_bytes();
        }
        rx[len - 2] = tx[len - 1] >> 24;
        let reply = decode(&rx[..len - 1]).unwrap();
        assert_eq!(reply.header.recipient, address::HOST_A);
        assert_eq!(reply.header.sender, address::PORT_A_MAIN);
        reply
    }

    #[test]
    fn identity_requests_get_the_identity_blocks() {
        let mut rx = [0u32; MAX_RX_WORDS];
        let r = reply_to(
            command::DEVICE_REQUEST,
            &[],
            Condition::NEUTRAL.to_words(),
            &mut rx,
        );
        assert_eq!(r.header.command, command::DEVICE_STATUS);
        assert_eq!(r.payload, &DEVICE_INFO);
        let r = reply_to(
            command::ALL_STATUS_REQUEST,
            &[],
            Condition::NEUTRAL.to_words(),
            &mut rx,
        );
        assert_eq!(r.header.command, command::ALL_STATUS);
        assert_eq!(r.payload, &ALL_STATUS);
    }

    #[test]
    fn reset_and_shutdown_are_acknowledged_empty() {
        let mut rx = [0u32; MAX_RX_WORDS];
        for cmd in [command::RESET, command::SHUTDOWN] {
            let r = reply_to(cmd, &[], Condition::NEUTRAL.to_words(), &mut rx);
            assert_eq!(r.header.command, command::ACK);
            assert!(r.payload.is_empty());
        }
    }

    #[test]
    fn get_condition_returns_the_current_words() {
        let c = Condition {
            buttons: button::START,
            stick_x: 0,
            ..Condition::NEUTRAL
        };
        let mut rx = [0u32; MAX_RX_WORDS];
        let r = reply_to(
            command::GET_CONDITION,
            &[function::CONTROLLER],
            c.to_words(),
            &mut rx,
        );
        assert_eq!(r.header.command, command::DATA_TRANSFER);
        assert_eq!(r.payload, &c.reply_payload());
        assert_eq!(Condition::from_words([r.payload[1], r.payload[2]]), c);
    }

    #[test]
    fn get_condition_for_another_function_is_refused() {
        let mut rx = [0u32; MAX_RX_WORDS];
        for f in [function::STORAGE, function::LCD, function::VIBRATION] {
            let r = reply_to(
                command::GET_CONDITION,
                &[f],
                Condition::NEUTRAL.to_words(),
                &mut rx,
            );
            assert_eq!(r.header.command, command::FUNCTION_NOT_SUPPORTED);
            assert!(r.payload.is_empty());
        }
        // No function word at all is not the controller either.
        let r = reply_to(
            command::GET_CONDITION,
            &[],
            Condition::NEUTRAL.to_words(),
            &mut rx,
        );
        assert_eq!(r.header.command, command::FUNCTION_NOT_SUPPORTED);
    }

    #[test]
    fn everything_else_is_unknown() {
        let mut rx = [0u32; MAX_RX_WORDS];
        for cmd in [
            command::GET_MEMORY_INFO,
            command::BLOCK_READ,
            command::BLOCK_WRITE,
            command::SET_CONDITION,
            command::DEVICE_STATUS,
            0x7F,
        ] {
            let r = reply_to(
                cmd,
                &[function::CONTROLLER],
                Condition::NEUTRAL.to_words(),
                &mut rx,
            );
            assert_eq!(
                r.header.command,
                command::UNKNOWN_COMMAND,
                "command {cmd:#04x}"
            );
            assert!(r.payload.is_empty());
        }
    }

    #[test]
    fn reply_goes_back_to_whoever_asked() {
        // A port B host (0x40) asking port A's controller by address still gets its
        // answer addressed to itself; the recipient filter lives in the loop.
        let req = [frame_word(command::RESET, address::PORT_A_MAIN, 0x40, 0), 0];
        let req = [req[0], checksum(&req[..1]) as u32];
        let frame = decode(&req).unwrap();
        let mut tx = [0u32; MAX_TX_WORDS];
        let len = respond(
            &frame,
            address::PORT_A_MAIN,
            Condition::NEUTRAL.to_words(),
            &mut tx,
        )
        .unwrap();
        assert_eq!(len, 3);
        assert_eq!(
            tx[1].swap_bytes(),
            frame_word(command::ACK, 0x40, address::PORT_A_MAIN, 0)
        );
    }
}
