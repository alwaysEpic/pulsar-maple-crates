// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Pulsar's HID input report, parsed back into the Maple controller condition.
//!
//! Pulsar reads a real Dreamcast controller and ships it as an Xbox One S BLE
//! gamepad report (the Pulsar firmware's `maple_protocol::xbox_hid`), 16 bytes
//! with Report ID 1: left stick X and Y as unsigned 16-bit, right stick centred,
//! two 10-bit triggers, a hat nibble, then the buttons. This crate is the inverse
//! of Pulsar's default map (`maple_protocol::remap::RemapTable::DEFAULT`): A, B,
//! X, Y, Start, the D-pad as the hat, the triggers as axes, the stick as the left
//! stick. C, Z and D are not carried, so they come back released.
//!
//! Pulsar has two profiles that differ only in where the button bits sit, and it
//! names the profile in the Device Information Service's PnP ID.
//!
//! # The stick axes look transposed and are not
//!
//! Report bytes 0..1 are the physical horizontal axis, so they become
//! [`Condition::stick_x`]. Reading only Pulsar's report-building code suggests
//! the opposite, because its default remap sets `flags::SWAP_XY`
//! (`maple_protocol::remap`) and so puts its `ControllerState::stick_y` in
//! `left_x`. Two facts cancel that:
//!
//! 1. Pulsar's `ControllerState::from_payload` reads condition word 2 as
//!    `[_, _, stick_x, stick_y]` little-endian, i.e. its `stick_x` is the
//!    *third* wire byte. [`Condition::to_words`] emits X in the *fourth*,
//!    following KallistiOS and DreamPicoPort. The two labels are mirror images,
//!    so Pulsar's `stick_x` is our `stick_y`.
//! 2. `SWAP_XY` transposes them again on the way into the report.
//!
//! Two transpositions, so the axis that leaves a Pulsar in report bytes 0..1 is
//! the one that must come back as `stick_x`, and this holds whichever byte
//! convention is objectively right: our encoder and Pulsar's decoder are wrong
//! together or right together. Pulsar's own comment on `SWAP_XY` says the
//! transposition is kept as data until it is A/B'd on hardware; a game that shows
//! the stick confirmed the axes are not crossed (2026-09-09).
//!
//! What this does **not** survive is a Pulsar running a remap table other than
//! `RemapTable::DEFAULT`: clearing `SWAP_XY` there crosses the axes, and
//! nothing in the report says which table is live. One controller, default
//! table, is all this parser supports.

#![no_std]
#![deny(unsafe_code)]

use maple_codec::controller::{button, Condition};

pub mod chord;
pub mod rumble;

/// Bytes in Report ID 1, without the ID byte (the Report Reference descriptor
/// carries it).
pub const REPORT_LEN: usize = 16;

/// Xbox One S centre value for a 16-bit stick axis.
pub const STICK_CENTRE: u16 = 32768;

/// Where the button bits sit in bytes 13 and 14.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Xbox profile, PnP ID `045E:0B20`: Microsoft's own positions with gaps.
    /// Byte 13: A 0, B 1, X 3, Y 4, LB 6, RB 7. Byte 14: View 2, Menu 3,
    /// Guide 4, L3 5, R3 6.
    Xbox,
    /// Generic profile, PnP ID `1209:DC01`: buttons 1 to 15 contiguous.
    /// Byte 13: A 0, B 1, X 2, Y 3, LB 4, RB 5, Back 6, Start 7. Byte 14: L3 0,
    /// R3 1, Guide 2.
    Generic,
}

impl Layout {
    pub const XBOX_VID: u16 = 0x045E;
    pub const XBOX_PID: u16 = 0x0B20;
    pub const GENERIC_VID: u16 = 0x1209;
    pub const GENERIC_PID: u16 = 0xDC01;

    /// From the PnP ID characteristic (`2A50`): vendor ID source, then vendor,
    /// product and version, each little-endian. Unknown identities are `None`;
    /// the caller picks the default.
    /// The characteristic is always seven bytes; a short read is a bad read,
    /// not a shorter identity.
    #[must_use]
    pub fn from_pnp_id(pnp: &[u8]) -> Option<Self> {
        if pnp.len() < 7 {
            return None;
        }
        let vid = u16::from_le_bytes([pnp[1], pnp[2]]);
        let pid = u16::from_le_bytes([pnp[3], pnp[4]]);
        match (vid, pid) {
            (Self::XBOX_VID, Self::XBOX_PID) => Some(Self::Xbox),
            (Self::GENERIC_VID, Self::GENERIC_PID) => Some(Self::Generic),
            _ => None,
        }
    }

    /// The Maple buttons set by report bytes 13 and 14.
    const fn buttons(self, b13: u8, b14: u8) -> u16 {
        let (a, b, x, y, start) = match self {
            Layout::Xbox => (
                b13 & 1 != 0,
                b13 & 2 != 0,
                b13 & 8 != 0,
                b13 & 16 != 0,
                b14 & 8 != 0,
            ),
            Layout::Generic => (
                b13 & 1 != 0,
                b13 & 2 != 0,
                b13 & 4 != 0,
                b13 & 8 != 0,
                b13 & 128 != 0,
            ),
        };
        let mut m = 0;
        if a {
            m |= button::A;
        }
        if b {
            m |= button::B;
        }
        if x {
            m |= button::X;
        }
        if y {
            m |= button::Y;
        }
        if start {
            m |= button::START;
        }
        m
    }
}

/// Hat nibble to D-pad bits: 0 is released, 1 north, clockwise to 8 north-west.
#[must_use]
pub const fn hat_to_dpad(hat: u8) -> u16 {
    match hat & 0x0F {
        1 => button::UP,
        2 => button::UP | button::RIGHT,
        3 => button::RIGHT,
        4 => button::DOWN | button::RIGHT,
        5 => button::DOWN,
        6 => button::DOWN | button::LEFT,
        7 => button::LEFT,
        8 => button::UP | button::LEFT,
        _ => 0,
    }
}

/// Parse one input report. `None` if it is too short.
///
/// Pulsar scales the Dreamcast's 8-bit trigger to 10 bits as `v * 1023 / 255`
/// and the stick to 16 bits as `v * 257`; the top bits undo both exactly for
/// every value. What does not come back is a stick inside Pulsar's deadzone
/// (5 counts by default): it sends the centre, so 124..=132 all read 128 here.
#[must_use]
pub fn parse(layout: Layout, report: &[u8]) -> Option<Condition> {
    if report.len() < REPORT_LEN {
        return None;
    }
    let lx = u16::from_le_bytes([report[0], report[1]]);
    let ly = u16::from_le_bytes([report[2], report[3]]);
    let lt = u16::from_le_bytes([report[8], report[9]]) & 0x03FF;
    let rt = u16::from_le_bytes([report[10], report[11]]) & 0x03FF;
    Some(Condition {
        buttons: layout.buttons(report[13], report[14]) | hat_to_dpad(report[12]),
        trigger_l: (lt >> 2) as u8,
        trigger_r: (rt >> 2) as u8,
        stick_x: (lx >> 8) as u8,
        stick_y: (ly >> 8) as u8,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pulsar's serialiser for a report with the given fields (its
    /// `GamepadReport::to_bytes_ms` / `to_bytes`), so the tests speak its bytes.
    fn report(lx: u16, ly: u16, lt: u16, rt: u16, hat: u8, b13: u8, b14: u8) -> [u8; 16] {
        let mut r = [0u8; 16];
        r[0..2].copy_from_slice(&lx.to_le_bytes());
        r[2..4].copy_from_slice(&ly.to_le_bytes());
        r[4..6].copy_from_slice(&STICK_CENTRE.to_le_bytes());
        r[6..8].copy_from_slice(&STICK_CENTRE.to_le_bytes());
        r[8..10].copy_from_slice(&(lt & 0x3FF).to_le_bytes());
        r[10..12].copy_from_slice(&(rt & 0x3FF).to_le_bytes());
        r[12] = hat & 0x0F;
        r[13] = b13;
        r[14] = b14;
        r
    }

    #[test]
    fn idle_report_is_the_neutral_condition() {
        let r = report(STICK_CENTRE, STICK_CENTRE, 0, 0, 0, 0, 0);
        assert_eq!(parse(Layout::Xbox, &r), Some(Condition::NEUTRAL));
        assert_eq!(parse(Layout::Generic, &r), Some(Condition::NEUTRAL));
    }

    #[test]
    fn xbox_layout_buttons_land_on_maple_bits() {
        // A + Y + Menu, plus LB and Guide which the Dreamcast pad has no name for.
        let r = report(STICK_CENTRE, STICK_CENTRE, 0, 0, 0, 1 | 16 | 64, 8 | 16);
        let c = parse(Layout::Xbox, &r).unwrap();
        assert_eq!(c.buttons, button::A | button::Y | button::START);
        // X in the Xbox layout is bit 3, and bit 2 is a gap.
        let r = report(STICK_CENTRE, STICK_CENTRE, 0, 0, 0, 4, 0);
        assert_eq!(parse(Layout::Xbox, &r).unwrap().buttons, 0);
        let r = report(STICK_CENTRE, STICK_CENTRE, 0, 0, 0, 8, 0);
        assert_eq!(parse(Layout::Xbox, &r).unwrap().buttons, button::X);
    }

    #[test]
    fn generic_layout_buttons_are_contiguous() {
        let r = report(STICK_CENTRE, STICK_CENTRE, 0, 0, 0, 1 | 2 | 4 | 8 | 128, 0);
        let c = parse(Layout::Generic, &r).unwrap();
        assert_eq!(
            c.buttons,
            button::A | button::B | button::X | button::Y | button::START
        );
        // Byte 14 carries only L3, R3 and Guide here.
        let r = report(STICK_CENTRE, STICK_CENTRE, 0, 0, 0, 0, 0xFF);
        assert_eq!(parse(Layout::Generic, &r).unwrap().buttons, 0);
    }

    #[test]
    fn hat_turns_into_the_dpad() {
        assert_eq!(hat_to_dpad(0), 0);
        assert_eq!(hat_to_dpad(1), button::UP);
        assert_eq!(hat_to_dpad(3), button::RIGHT);
        assert_eq!(hat_to_dpad(5), button::DOWN);
        assert_eq!(hat_to_dpad(7), button::LEFT);
        assert_eq!(hat_to_dpad(2), button::UP | button::RIGHT);
        assert_eq!(hat_to_dpad(6), button::DOWN | button::LEFT);
        // The high nibble is padding.
        assert_eq!(hat_to_dpad(0xF5), button::DOWN);
        let r = report(STICK_CENTRE, STICK_CENTRE, 0, 0, 8, 0, 0);
        assert_eq!(
            parse(Layout::Xbox, &r).unwrap().buttons,
            button::UP | button::LEFT
        );
    }

    /// The axes must not be symmetric, or a transposition is invisible.
    /// Byte 0..1 is the physical horizontal axis: see the module doc for why
    /// Pulsar's `SWAP_XY` does not make it the vertical one.
    #[test]
    fn the_first_stick_axis_is_x() {
        // Full right, vertically centred: 255 * 257 = 65535, 128 * 257 = 32896.
        let r = report(65535, 32896, 0, 0, 0, 0, 0);
        let c = parse(Layout::Xbox, &r).unwrap();
        assert_eq!((c.stick_x, c.stick_y), (255, 128));
        // Full up, horizontally centred. Raw 0 is up on both sides.
        let r = report(32896, 0, 0, 0, 0, 0, 0);
        let c = parse(Layout::Xbox, &r).unwrap();
        assert_eq!((c.stick_x, c.stick_y), (128, 0));
    }

    /// Literal bytes, so a bit position cannot move in step with the parser and
    /// stay green. These are what `GamepadReport::to_bytes_ms` (Xbox) and
    /// `to_bytes` (generic) emit for the same press.
    #[test]
    fn literal_reports_off_the_wire() {
        // Xbox profile: A and Menu held, hat south-east, left trigger full.
        let xbox = [
            0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0xFF, 0x03, 0x00, 0x00, 0x04, 0x01,
            0x08, 0x00,
        ];
        let c = parse(Layout::Xbox, &xbox).unwrap();
        assert_eq!(
            c.buttons,
            button::A | button::START | button::DOWN | button::RIGHT
        );
        assert_eq!(c.trigger_l, 255);
        assert_eq!(c.trigger_r, 0);
        assert_eq!((c.stick_x, c.stick_y), (128, 128));
        // Generic profile: the same press, Start at byte 13 bit 7 instead.
        let generic = [
            0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0xFF, 0x03, 0x00, 0x00, 0x04, 0x81,
            0x00, 0x00,
        ];
        assert_eq!(parse(Layout::Generic, &generic).unwrap(), c);
        // Read with the wrong profile the same bytes mean something else, which
        // is why the PnP ID picks the layout.
        assert_ne!(parse(Layout::Xbox, &generic).unwrap(), c);
    }

    #[test]
    fn triggers_and_stick_undo_pulsars_scaling() {
        for v in [0u8, 1, 100, 127, 128, 200, 254, 255] {
            let t = (u32::from(v) * 1023 / 255) as u16;
            let s = u16::from(v) * 257;
            let r = report(s, s, t, t, 0, 0, 0);
            let c = parse(Layout::Xbox, &r).unwrap();
            assert_eq!((c.trigger_l, c.trigger_r), (v, v), "trigger {v}");
            assert_eq!((c.stick_x, c.stick_y), (v, v), "stick {v}");
        }
    }

    #[test]
    fn trigger_padding_bits_are_ignored() {
        let mut r = report(STICK_CENTRE, STICK_CENTRE, 1023, 0, 0, 0, 0);
        r[9] |= 0xFC;
        assert_eq!(parse(Layout::Xbox, &r).unwrap().trigger_l, 255);
    }

    #[test]
    fn short_reports_are_rejected() {
        assert_eq!(parse(Layout::Xbox, &[0u8; 15]), None);
    }

    #[test]
    fn pnp_id_names_the_layout() {
        assert_eq!(
            Layout::from_pnp_id(&[0x02, 0x5E, 0x04, 0x20, 0x0B, 0x00, 0x01]),
            Some(Layout::Xbox)
        );
        assert_eq!(
            Layout::from_pnp_id(&[0x02, 0x09, 0x12, 0x01, 0xDC, 0x00, 0x01]),
            Some(Layout::Generic)
        );
        // The USB/dongle PID is not the BLE one.
        assert_eq!(
            Layout::from_pnp_id(&[0x02, 0x5E, 0x04, 0xE0, 0x02, 0x00, 0x01]),
            None
        );
        // A truncated read is refused even when its first bytes match.
        assert_eq!(Layout::from_pnp_id(&[0x02, 0x5E, 0x04, 0x20, 0x0B]), None);
        assert_eq!(Layout::from_pnp_id(&[0x02, 0x5E]), None);
    }
}
