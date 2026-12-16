// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Rumble out to the Pulsar: the Xbox rumble Output report, and what is owed
//! on the link.
//!
//! The Pulsar presents itself as an Xbox Wireless Controller, so it takes rumble
//! the way that pad does from a PC: an Output report, ID 3, of eight bytes — an
//! enable mask, four motor magnitudes 0–100, a duration, a start delay and a
//! repeat count. The Pulsar plays the largest magnitude as one level and **holds
//! it until told otherwise**; it ignores the timing bytes. A zero mask stops it.
//!
//! # The level for each power
//!
//! A game asks for power 1–7. The Pulsar turns a level back into seven steps
//! for a Jump Pack, rounding up, and into a duty for a motor of its own. So each
//! power goes out as the **highest** level that rounds up to it:
//! `floor(P × 100 / 7)`. The lowest would sit on the step below the moment the
//! Pulsar rounded to nearest instead; the highest is right under both.

/// The Report Reference of the characteristic to write: ID 3, type Output.
pub const REPORT_REFERENCE: [u8; 2] = [3, 2];

/// Bytes in the report, without its ID: a BLE write names the report by its
/// characteristic, not by a leading byte.
pub const REPORT_LEN: usize = 8;

/// All four motors. Byte 0's top bit means something else to a Pulsar bench
/// build, so it is never set.
const ENABLE_ALL: u8 = 0x0F;

/// The longest duration the byte can say, 2.55 s in 10 ms units. The Pulsar
/// ignores it; a real Xbox pad, which the dongle can also be bonded to, stops
/// itself after it.
const DURATION_MAX: u8 = 0xFF;

/// The report's magnitude for a Maple power 0–7.
#[must_use]
pub const fn level(power: u8) -> u8 {
    let p = if power > 7 { 7 } else { power };
    (p as u16 * 100 / 7) as u8
}

/// The eight bytes for `power`; power 0 is the stop.
#[must_use]
pub const fn report(power: u8) -> [u8; REPORT_LEN] {
    if power == 0 {
        return [0; REPORT_LEN];
    }
    let l = level(power);
    [ENABLE_ALL, l, l, l, l, DURATION_MAX, 0, 0]
}

/// What the Pulsar is playing, as far as this link knows, and so what it is
/// owed.
///
/// A new link starts not knowing — the Pulsar held whatever the last link left
/// it — so the first thing it is owed is a stop, whatever is wanted; then the
/// wanted power if that is not a stop. After that only a change is sent: games
/// repeat their commands, and each write costs a connection event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mirror {
    /// The power the Pulsar last took from us. `None` until a stop has landed.
    sent: Option<u8>,
}

impl Default for Mirror {
    fn default() -> Self {
        Self::new()
    }
}

impl Mirror {
    /// A new link.
    #[must_use]
    pub const fn new() -> Self {
        Self { sent: None }
    }

    /// The power to write now, if any, for `want`.
    #[must_use]
    pub const fn owed(&self, want: u8) -> Option<u8> {
        match self.sent {
            None => Some(0),
            Some(p) if p == want => None,
            Some(_) => Some(want),
        }
    }

    /// The write of `power` landed.
    pub const fn sent(&mut self, power: u8) {
        self.sent = Some(power);
    }

    /// A write failed, so it may or may not have landed: back to not knowing,
    /// which owes a stop again before anything else.
    pub const fn failed(&mut self) {
        self.sent = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Pulsar's rule for a Jump Pack, a level rounded up onto seven steps.
    fn pulsar_step(level: u8) -> u8 {
        (u16::from(level.min(100)) * 7).div_ceil(100) as u8
    }

    /// The same rule rounded to nearest, which a later Pulsar could use.
    fn nearest_step(level: u8) -> u8 {
        ((u16::from(level.min(100)) * 7 + 50) / 100) as u8
    }

    #[test]
    fn each_power_has_its_own_level() {
        let levels: [u8; 8] = core::array::from_fn(|p| level(p as u8));
        assert_eq!(levels, [0, 14, 28, 42, 57, 71, 85, 100]);
        assert_eq!(level(9), 100);
    }

    #[test]
    fn every_level_comes_back_as_its_power() {
        for p in 0..=7 {
            assert_eq!(pulsar_step(level(p)), p, "rounded up, power {p}");
            assert_eq!(nearest_step(level(p)), p, "to nearest, power {p}");
        }
    }

    #[test]
    fn the_obvious_inverse_does_not_round_trip() {
        // ceil(P × 100 / 7) is one step high under rounding up, and 6 and 7 both
        // come back as 7 — which is why the levels are floored.
        let ceil = |p: u16| (p * 100).div_ceil(7) as u8;
        assert_eq!(pulsar_step(ceil(1)), 2);
        assert_eq!(pulsar_step(ceil(6)), pulsar_step(ceil(7)));
    }

    #[test]
    fn a_start_is_all_four_motors_and_a_stop_is_all_zero() {
        assert_eq!(report(7), [0x0F, 100, 100, 100, 100, 0xFF, 0, 0]);
        assert_eq!(report(2), [0x0F, 28, 28, 28, 28, 0xFF, 0, 0]);
        assert_eq!(report(0), [0; 8]);
        for p in 0..=7 {
            assert_eq!(report(p)[0] & 0x80, 0, "never the bench build's flag");
        }
    }

    #[test]
    fn a_new_link_owes_a_stop_first() {
        let m = Mirror::new();
        assert_eq!(m.owed(0), Some(0));
        assert_eq!(m.owed(5), Some(0));
    }

    #[test]
    fn then_the_wanted_power_and_then_only_changes() {
        let mut m = Mirror::new();
        m.sent(0);
        assert_eq!(m.owed(0), None);
        assert_eq!(m.owed(5), Some(5));
        m.sent(5);
        assert_eq!(m.owed(5), None, "a repeat costs nothing");
        assert_eq!(m.owed(2), Some(2));
        assert_eq!(m.owed(0), Some(0));
    }

    #[test]
    fn a_failed_write_owes_a_stop_before_anything_else() {
        let mut m = Mirror::new();
        m.sent(0);
        m.sent(5);
        m.failed();
        assert_eq!(m.owed(5), Some(0));
        m.sent(0);
        assert_eq!(m.owed(5), Some(5));
    }
}
