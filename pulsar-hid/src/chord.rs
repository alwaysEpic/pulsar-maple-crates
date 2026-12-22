// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The chords the dongle answers to: both triggers and one D-pad direction,
//! held.
//!
//! D-pad down for three seconds toggles the dongle's diagnostic panel while a
//! Pulsar is connected, when BOOTSEL cannot be read (every read pauses the Maple
//! loop). D-pad left or right for one second steps slot 1 down or up through the
//! microSD's banks and the Pulsar's VMU; D-pad up for one second swaps slot 2
//! between the vibration pack and a memory card (ADR 005), and held for three
//! seconds it asks for the mode in which a web page reaches the dongle. The
//! buttons still reach the console while they are held — suppressing them would
//! cost the pad latency — so the chords are ones that are harmless to hold in
//! most games, and never A+B+X+Y+Start, which is the
//! console's soft reset.
//!
//! The direction must be the only button: a player holding both triggers and a
//! direction while pressing anything else is playing, not asking. The stick is
//! ignored, because a thumb resting on it drifts.
//!
//! The three-second chords, D-pad down and up, may have left or right beside
//! them: a thumb held there rolls onto the diagonal without its owner knowing,
//! and a hold that then does nothing says nothing either. No other chord is that
//! lenient, so a diagonal is never two chords.
//!
//! D-pad up alone is two chords, [`Chord::Slot2`] at one second and
//! [`Chord::Page`] at three: a firmware that watches both sees both fire in a
//! hold that goes on.

use maple_codec::controller::{button, Condition};

/// A trigger counts as held from three quarters of its travel. Not all the way:
/// a worn trigger may never read 255.
pub const TRIGGER_HELD: u8 = 192;

/// One of the dongle's chords.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chord {
    /// D-pad down, 3 s: diagnostic mode (ADR 004).
    Diagnostic,
    /// D-pad left, 1 s: the previous bank.
    BankDown,
    /// D-pad right, 1 s: the next bank.
    BankUp,
    /// D-pad up, 1 s: slot 2 between the pack and a memory card.
    Slot2,
    /// D-pad up, 3 s: the mode that serves a web page.
    Page,
}

impl Chord {
    /// Every chord, for a caller that watches them all.
    pub const ALL: [Chord; 5] = [
        Chord::Diagnostic,
        Chord::BankDown,
        Chord::BankUp,
        Chord::Slot2,
        Chord::Page,
    ];

    /// The button held with both triggers.
    #[must_use]
    pub const fn button(self) -> u16 {
        match self {
            Chord::Diagnostic => button::DOWN,
            Chord::BankDown => button::LEFT,
            Chord::BankUp => button::RIGHT,
            Chord::Slot2 | Chord::Page => button::UP,
        }
    }

    /// How long it must be held, unbroken. The diagnostic chord and the page's
    /// are long because nobody needs them quickly; a bank step is short because a player stepping
    /// through ten banks holds it ten times, and slot 2's swap is a step too.
    #[must_use]
    pub const fn hold_ms(self) -> u64 {
        match self {
            Chord::Diagnostic | Chord::Page => 3_000,
            Chord::BankDown | Chord::BankUp | Chord::Slot2 => 1_000,
        }
    }

    /// Whether `c` is this chord.
    #[must_use]
    pub const fn matches(self, c: &Condition) -> bool {
        // Left or right beside it, never both: no D-pad presses opposites.
        let direction = c.buttons == self.button()
            || (matches!(self, Chord::Diagnostic | Chord::Page)
                && (c.buttons == self.button() | button::LEFT
                    || c.buttons == self.button() | button::RIGHT));
        direction && c.trigger_l >= TRIGGER_HELD && c.trigger_r >= TRIGGER_HELD
    }
}

/// Watches reports for one chord held its [`Chord::hold_ms`]. Fires once per
/// hold: the chord must be let go before it can fire again.
///
/// Time is milliseconds from any fixed origin. Pulsar sends a report when the
/// input changes, so a perfectly still hold may send nothing for the whole
/// hold: the caller also calls [`Detector::tick`] at [`Detector::deadline`].
#[derive(Debug)]
pub struct Detector {
    chord: Chord,
    /// When the current unbroken hold began.
    since: Option<u64>,
    /// This hold has already fired.
    fired: bool,
}

impl Detector {
    #[must_use]
    pub const fn new(chord: Chord) -> Self {
        Self {
            chord,
            since: None,
            fired: false,
        }
    }

    #[must_use]
    pub const fn chord(&self) -> Chord {
        self.chord
    }

    /// A report arrived at `now_ms`. True when this report completes the hold.
    pub fn report(&mut self, c: &Condition, now_ms: u64) -> bool {
        if !self.chord.matches(c) {
            self.since = None;
            self.fired = false;
            return false;
        }
        if self.since.is_none() {
            self.since = Some(now_ms);
        }
        self.tick(now_ms)
    }

    /// No report since the last call; true when the hold has now lasted long
    /// enough.
    pub fn tick(&mut self, now_ms: u64) -> bool {
        match self.since {
            Some(at) if !self.fired && now_ms.saturating_sub(at) >= self.chord.hold_ms() => {
                self.fired = true;
                true
            }
            _ => false,
        }
    }

    /// When the hold in progress will fire if nothing changes; `None` when no
    /// hold is in progress or it has already fired.
    #[must_use]
    pub fn deadline(&self) -> Option<u64> {
        match self.since {
            Some(at) if !self.fired => Some(at + self.chord.hold_ms()),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use Chord::Diagnostic;

    fn is_chord(c: &Condition) -> bool {
        Diagnostic.matches(c)
    }

    fn chord() -> Condition {
        Condition {
            buttons: button::DOWN,
            trigger_l: 255,
            trigger_r: 255,
            ..Condition::NEUTRAL
        }
    }

    #[test]
    fn a_three_second_hold_fires_once() {
        let mut d = Detector::new(Diagnostic);
        assert!(!d.report(&chord(), 1_000));
        assert!(!d.report(&chord(), 3_999));
        assert!(d.report(&chord(), 4_000));
        assert!(!d.report(&chord(), 5_000));
        assert!(!d.tick(60_000));
    }

    #[test]
    fn a_still_hold_fires_on_the_tick_at_its_deadline() {
        let mut d = Detector::new(Diagnostic);
        d.report(&chord(), 500);
        assert_eq!(d.deadline(), Some(3_500));
        assert!(!d.tick(3_499));
        assert!(d.tick(3_500));
        assert_eq!(d.deadline(), None);
    }

    #[test]
    fn letting_go_rearms_and_restarts_the_clock() {
        let mut d = Detector::new(Diagnostic);
        d.report(&chord(), 0);
        assert!(d.tick(3_000));
        assert!(!d.report(&Condition::NEUTRAL, 3_100));
        assert!(!d.report(&chord(), 3_200));
        assert!(!d.tick(6_199));
        assert!(d.tick(6_200));
    }

    #[test]
    fn a_break_in_the_hold_restarts_it() {
        let mut d = Detector::new(Diagnostic);
        d.report(&chord(), 0);
        d.report(&Condition::NEUTRAL, 2_900);
        assert_eq!(d.deadline(), None);
        d.report(&chord(), 3_000);
        assert!(!d.tick(5_999));
        assert!(d.tick(6_000));
    }

    #[test]
    fn any_other_button_is_not_the_chord() {
        for extra in [
            button::A,
            button::START,
            button::UP,
            button::LEFT | button::RIGHT,
            button::LEFT | button::A,
        ] {
            let c = Condition {
                buttons: button::DOWN | extra,
                ..chord()
            };
            assert!(!is_chord(&c));
        }
    }

    #[test]
    fn a_long_chord_takes_a_diagonal_and_is_the_only_chord_it_is() {
        for long in [Diagnostic, Chord::Page] {
            for side in [button::LEFT, button::RIGHT] {
                let c = bank(long.button() | side);
                for chord in Chord::ALL {
                    assert_eq!(chord.matches(&c), chord == long, "{chord:?}");
                }
            }
        }
    }

    #[test]
    fn rolling_onto_a_diagonal_does_not_restart_the_hold() {
        let mut d = Detector::new(Diagnostic);
        assert!(!d.report(&bank(button::DOWN), 0));
        assert!(!d.report(&bank(button::DOWN | button::RIGHT), 1_000));
        assert!(!d.report(&bank(button::DOWN), 2_000));
        assert!(!d.report(&bank(button::DOWN | button::LEFT), 2_999));
        assert!(d.tick(3_000));
    }

    #[test]
    fn soft_reset_is_not_the_chord() {
        let c = Condition {
            buttons: button::A | button::B | button::X | button::Y | button::START,
            ..chord()
        };
        assert!(!is_chord(&c));
    }

    #[test]
    fn half_pulled_triggers_are_not_the_chord() {
        assert!(!is_chord(&Condition {
            trigger_l: TRIGGER_HELD - 1,
            ..chord()
        }));
        assert!(!is_chord(&Condition {
            trigger_r: TRIGGER_HELD - 1,
            ..chord()
        }));
        assert!(is_chord(&Condition {
            trigger_l: TRIGGER_HELD,
            trigger_r: TRIGGER_HELD,
            ..chord()
        }));
    }

    #[test]
    fn the_stick_is_ignored() {
        assert!(is_chord(&Condition {
            stick_x: 0,
            stick_y: 255,
            ..chord()
        }));
    }

    fn bank(b: u16) -> Condition {
        Condition {
            buttons: b,
            ..chord()
        }
    }

    #[test]
    fn a_one_second_hold_steps_a_bank() {
        let mut d = Detector::new(Chord::BankUp);
        assert!(!d.report(&bank(button::RIGHT), 0));
        assert_eq!(d.deadline(), Some(1_000));
        assert!(d.tick(1_000));
        // Held on, it does not step again; let go and hold again, it does.
        assert!(!d.tick(5_000));
        assert!(!d.report(&Condition::NEUTRAL, 5_100));
        assert!(!d.report(&bank(button::RIGHT), 5_200));
        assert!(d.tick(6_200));
    }

    #[test]
    fn each_chord_is_its_own_direction() {
        assert!(Chord::BankDown.matches(&bank(button::LEFT)));
        assert!(!Chord::BankDown.matches(&bank(button::RIGHT)));
        assert!(Chord::BankUp.matches(&bank(button::RIGHT)));
        assert!(!Chord::BankUp.matches(&bank(button::LEFT)));
        assert!(!Chord::BankUp.matches(&bank(button::RIGHT | button::DOWN)));
        assert!(!Diagnostic.matches(&bank(button::LEFT)));
        assert!(Chord::Slot2.matches(&bank(button::UP)));
        assert!(!Chord::Slot2.matches(&bank(button::DOWN)));
        assert!(!Diagnostic.matches(&bank(button::UP)));
    }

    #[test]
    fn the_page_takes_three_seconds_of_up() {
        let mut d = Detector::new(Chord::Page);
        assert!(!d.report(&bank(button::UP), 0));
        assert!(!d.report(&bank(button::UP | button::LEFT), 1_000));
        assert_eq!(d.deadline(), Some(3_000));
        assert!(!d.tick(2_999));
        assert!(d.tick(3_000));
        assert!(!d.tick(9_000));
    }

    /// Two chords share a button only where one hold is meant to be both, slot 2's
    /// swap and then the page.
    #[test]
    fn only_slot_2_and_the_page_share_a_button() {
        for (i, a) in Chord::ALL.iter().enumerate() {
            for b in &Chord::ALL[i + 1..] {
                assert_eq!(
                    a.button() == b.button(),
                    (*a, *b) == (Chord::Slot2, Chord::Page),
                    "{a:?} and {b:?}"
                );
            }
        }
    }
}
