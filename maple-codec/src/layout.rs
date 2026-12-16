// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Which card each of slots 1 and 2 holds (ADR 005): slot 1's stops on the
//! bank chord, the Pulsar's VMU last among them; slot 2's swap between the
//! vibration pack and a card, which of the two the player chose for it; and
//! what each slot falls back to when its card goes.
//!
//! Decisions only, on top of [`crate::banks`]'s rotation. The firmware's
//! `vmu::banks` makes each change as a hidden switch.
//!
//! # Two images
//!
//! The dongle has RAM for two card images: slot 1's, which flash backs, and
//! the one the BLE link pulls the Pulsar's VMU into. Together they are half
//! of RAM, and a third would leave almost nothing for everything else. Every
//! card either slot shows is in one of them, which shapes the slot-2 chord:
//!
//! - It shows a microSD card only while no Pulsar VMU is pulled, from the
//!   pulled image's buffer. While it does, that buffer is the card's, and a
//!   pull must not fill it.
//! - It does nothing while slot 1 holds the Pulsar's VMU: slot 1's image is
//!   the only one left, and it is still the card slot 1 stepped away from. No
//!   copy is lost, since the same pair is slot 1 on that card and the Pulsar's
//!   VMU in slot 2.
//!
//! # Not in the record
//!
//! The bank record says which microSD card flash caches, and the Pulsar's VMU
//! is never that card: its image is in RAM. [`recorded`] keeps the record on
//! the card flash still holds, so a dongle reset with the Pulsar's VMU
//! selected comes back on the dongle's card.

use crate::banks::{self, HeldSet, Slot};

/// A card a slot can show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Card {
    /// One of the dongle's: this slot on the microSD. With no microSD in,
    /// slot 1's is the flash image alone, and the slot only names what flash
    /// last cached.
    Dongle(Slot),
    /// The VMU docked in the Pulsar, from the pulled image.
    Pulsar,
}

/// What there is to show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cards {
    /// The microSD's held cards, or `None` with no microSD mounted.
    pub sd: Option<HeldSet>,
    /// The Pulsar's image is pulled whole, so its VMU can be shown. False
    /// while the pull runs, with no VMU docked, and with no link.
    pub pulsar: bool,
}

/// The Pulsar's VMU's position on slot 1's chord: after every bank and held
/// card, so one step left of bank 0.
const PULSAR_POSITION: u16 = banks::POSITIONS;
/// Every position slot 1's chord has.
const STOPS: u16 = banks::POSITIONS + 1;

/// Where slot 1's chord lands from `from`: [`banks::step`]'s order with the
/// Pulsar's VMU after the last held card, then round to bank 0. A stop exists
/// only while its card does, and the card slot 2 holds is skipped, since a
/// card is never in both slots. Without a microSD the stops are the dongle's
/// card, `home`, and the Pulsar's VMU. `home` is the slot flash caches. `from`
/// again when there is nowhere else to go.
#[must_use]
pub fn step(from: Card, up: bool, cards: Cards, slot2: Option<Card>, home: Slot) -> Card {
    let pulsar = cards.pulsar && slot2 != Some(Card::Pulsar);
    let Some(held) = cards.sd else {
        return match from {
            Card::Dongle(_) if pulsar => Card::Pulsar,
            Card::Dongle(_) => from,
            Card::Pulsar => Card::Dongle(home),
        };
    };
    let position = |c: Card| match c {
        Card::Dongle(s) => banks::position(s),
        Card::Pulsar => PULSAR_POSITION,
    };
    let at = |p: u16| -> Option<Card> {
        let card = if p == PULSAR_POSITION {
            pulsar.then_some(Card::Pulsar)?
        } else {
            Card::Dongle(banks::at(p, held)?)
        };
        (Some(card) != slot2).then_some(card)
    };
    let mut p = position(from);
    for _ in 0..STOPS {
        p = if up {
            (p + 1) % STOPS
        } else {
            (p + STOPS - 1) % STOPS
        };
        if let Some(c) = at(p) {
            return c;
        }
    }
    from
}

/// What the slot-2 chord leaves in slot 2, `None` being the pack. From a
/// card, the pack. From the pack: the Pulsar's VMU once pulled; with none, the
/// microSD card slot 1's chord would step to next; with neither, still the
/// pack. Still the pack, too, while slot 1 holds the Pulsar's VMU, there being
/// no image left for another card (the module's note).
#[must_use]
pub fn swap(slot1: Card, slot2: Option<Card>, cards: Cards) -> Option<Card> {
    if slot2.is_some() {
        return None;
    }
    match slot1 {
        Card::Pulsar => None,
        Card::Dongle(_) if cards.pulsar => Some(Card::Pulsar),
        Card::Dongle(s) => cards
            .sd
            .map(|held| Card::Dongle(banks::step(s, true, held))),
    }
}

/// Whether the player has chosen the pack for slot 2, once its chord has
/// taken slot 2 from `from` to `to`. Only a swap to or from the Pulsar's VMU
/// is a choice: taking it out chooses the pack, putting it in the VMU. A
/// microSD card lent into slot 2 is there for one copy, and changes nothing.
#[must_use]
pub fn choice_after(from: Option<Card>, to: Option<Card>, pack_chosen: bool) -> bool {
    match (from, to) {
        (Some(Card::Pulsar), None) => true,
        (None, Some(Card::Pulsar)) => false,
        _ => pack_chosen,
    }
}

/// What the slots hold once `cards` is what there is: slot 1 on a Pulsar VMU
/// that has gone goes back to the dongle's card, `home`, and slot 2 on a card
/// that has gone goes back to the pack. A slot whose card is still there is
/// left alone.
///
/// Slot 1 never moves back when the Pulsar's VMU returns, so a reconnect never
/// swaps its card under a running game. Slot 2 does, unless the player chose
/// the pack (`pack_chosen`): a Pulsar without a motor has no use for a pack,
/// so its VMU goes into slot 2 whenever it is pulled and slot 2 is the pack.
/// Not while slot 1 holds it, a card never being in both slots, and one move
/// at a time: a card that has just gone leaves the pack first.
#[must_use]
pub fn settle(
    slot1: Card,
    slot2: Option<Card>,
    cards: Cards,
    home: Slot,
    pack_chosen: bool,
) -> (Card, Option<Card>) {
    let one = match slot1 {
        Card::Pulsar if !cards.pulsar => Card::Dongle(home),
        c => c,
    };
    let two = match slot2 {
        Some(Card::Pulsar) if !cards.pulsar => None,
        Some(Card::Dongle(_)) if cards.sd.is_none() => None,
        None if cards.pulsar && !pack_chosen && one != Card::Pulsar => Some(Card::Pulsar),
        c => c,
    };
    (one, two)
}

/// The slot the bank record names once slot 1 holds `slot1`: its own, or
/// `home`, the one flash still caches, for the Pulsar's VMU (the module's
/// note).
#[must_use]
pub const fn recorded(slot1: Card, home: Slot) -> Slot {
    match slot1 {
        Card::Dongle(s) => s,
        Card::Pulsar => home,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::banks::Slot::{Bank, Held};

    const HOME: Slot = Bank(3);
    /// Slot 2's choice, for `settle`.
    const PACK: bool = true;
    const VMU: bool = false;

    fn d(s: Slot) -> Card {
        Card::Dongle(s)
    }

    fn held(ns: &[u8]) -> HeldSet {
        let mut h = HeldSet::EMPTY;
        for &n in ns {
            h.insert(n);
        }
        h
    }

    /// A microSD with nothing held.
    fn sd(pulsar: bool) -> Cards {
        Cards {
            sd: Some(HeldSet::EMPTY),
            pulsar,
        }
    }

    fn no_sd(pulsar: bool) -> Cards {
        Cards { sd: None, pulsar }
    }

    #[test]
    fn the_pulsar_is_the_last_stop_one_left_of_bank_0() {
        let c = sd(true);
        assert_eq!(step(d(Bank(9)), true, c, None, HOME), Card::Pulsar);
        assert_eq!(step(Card::Pulsar, true, c, None, HOME), d(Bank(0)));
        assert_eq!(step(d(Bank(0)), false, c, None, HOME), Card::Pulsar);
        assert_eq!(step(Card::Pulsar, false, c, None, HOME), d(Bank(9)));
    }

    #[test]
    fn the_pulsar_comes_after_the_held_cards() {
        let c = Cards {
            sd: Some(held(&[2])),
            pulsar: true,
        };
        assert_eq!(step(d(Bank(9)), true, c, None, HOME), d(Held(2)));
        assert_eq!(step(d(Held(2)), true, c, None, HOME), Card::Pulsar);
        assert_eq!(step(Card::Pulsar, false, c, None, HOME), d(Held(2)));
    }

    /// Until the pull ends the chord is the banks' own, every stop.
    #[test]
    fn no_pulsar_stop_until_the_pull_ends() {
        let h = held(&[0, 7]);
        let c = Cards {
            sd: Some(h),
            pulsar: false,
        };
        for p in 0..banks::POSITIONS {
            let Some(s) = banks::at(p, h) else { continue };
            for up in [true, false] {
                assert_eq!(step(d(s), up, c, None, HOME), d(banks::step(s, up, h)));
            }
        }
    }

    #[test]
    fn without_a_microsd_the_chord_steps_between_two_cards() {
        for up in [true, false] {
            assert_eq!(step(d(HOME), up, no_sd(true), None, HOME), Card::Pulsar);
            assert_eq!(step(Card::Pulsar, up, no_sd(true), None, HOME), d(HOME));
            // Nothing pulled: nowhere to go.
            assert_eq!(step(d(HOME), up, no_sd(false), None, HOME), d(HOME));
        }
    }

    #[test]
    fn slot_1_skips_the_card_in_slot_2() {
        let two = Some(Card::Pulsar);
        assert_eq!(step(d(Bank(9)), true, sd(true), two, HOME), d(Bank(0)));
        assert_eq!(step(d(Bank(0)), false, sd(true), two, HOME), d(Bank(9)));
        assert_eq!(step(d(HOME), true, no_sd(true), two, HOME), d(HOME));
        let two = Some(d(Bank(4)));
        assert_eq!(step(d(Bank(3)), true, sd(false), two, HOME), d(Bank(5)));
        assert_eq!(step(d(Bank(5)), false, sd(false), two, HOME), d(Bank(3)));
    }

    #[test]
    fn the_slot_2_chord_shows_the_pulsar_else_the_next_card() {
        assert_eq!(swap(d(Bank(3)), None, sd(true)), Some(Card::Pulsar));
        assert_eq!(swap(d(HOME), None, no_sd(true)), Some(Card::Pulsar));
        // No Pulsar VMU: the card slot 1's chord would reach next.
        assert_eq!(swap(d(Bank(3)), None, sd(false)), Some(d(Bank(4))));
        let c = Cards {
            sd: Some(held(&[5])),
            pulsar: false,
        };
        assert_eq!(swap(d(Bank(9)), None, c), Some(d(Held(5))));
        assert_eq!(swap(d(Held(5)), None, c), Some(d(Bank(0))));
        // Neither.
        assert_eq!(swap(d(HOME), None, no_sd(false)), None);
    }

    #[test]
    fn the_slot_2_chord_from_a_card_is_the_pack() {
        assert_eq!(swap(d(Bank(3)), Some(Card::Pulsar), sd(true)), None);
        assert_eq!(swap(d(Bank(3)), Some(d(Bank(4))), sd(false)), None);
    }

    #[test]
    fn the_slot_2_chord_does_nothing_while_slot_1_holds_the_pulsar() {
        assert_eq!(swap(Card::Pulsar, None, sd(true)), None);
        assert_eq!(swap(Card::Pulsar, None, no_sd(true)), None);
    }

    /// From every start, whatever slot 2 is swapped to, slot 1's chord never
    /// lands on it.
    #[test]
    fn a_card_is_never_in_both_slots() {
        let all = [
            sd(true),
            sd(false),
            no_sd(true),
            no_sd(false),
            Cards {
                sd: Some(held(&[1, 40])),
                pulsar: true,
            },
            Cards {
                sd: Some(held(&[1, 40])),
                pulsar: false,
            },
        ];
        for cards in all {
            let starts = (0..banks::BANKS)
                .map(|n| d(Bank(n)))
                .chain(cards.pulsar.then_some(Card::Pulsar));
            for start in starts {
                let two = swap(start, None, cards);
                for up in [true, false] {
                    let mut one = start;
                    for _ in 0..STOPS {
                        one = step(one, up, cards, two, HOME);
                        assert_ne!(Some(one), two, "{cards:?} from {start:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_lost_link_sends_slot_1_home_for_good() {
        let (one, two) = settle(Card::Pulsar, None, sd(false), HOME, PACK);
        assert_eq!((one, two), (d(HOME), None));
        // The link is back and the pull done: nothing moves.
        assert_eq!(settle(one, two, sd(true), HOME, PACK), (d(HOME), None));
        assert_eq!(
            settle(Card::Pulsar, None, no_sd(false), HOME, PACK),
            (d(HOME), None)
        );
    }

    #[test]
    fn a_card_gone_from_slot_2_hands_it_back_to_the_pack() {
        assert_eq!(
            settle(d(Bank(3)), Some(Card::Pulsar), sd(false), HOME, PACK),
            (d(Bank(3)), None)
        );
        // The microSD came out while slot 2 showed one of its cards.
        assert_eq!(
            settle(d(Bank(3)), Some(d(Bank(4))), no_sd(false), HOME, PACK),
            (d(Bank(3)), None)
        );
    }

    #[test]
    fn settle_leaves_a_card_that_is_still_there() {
        assert_eq!(
            settle(Card::Pulsar, None, sd(true), HOME, PACK),
            (Card::Pulsar, None)
        );
        assert_eq!(
            settle(d(Bank(3)), Some(Card::Pulsar), sd(true), HOME, PACK),
            (d(Bank(3)), Some(Card::Pulsar))
        );
        assert_eq!(
            settle(d(Bank(3)), Some(d(Bank(4))), sd(false), HOME, PACK),
            (d(Bank(3)), Some(d(Bank(4))))
        );
        // Slot 1 without the microSD is flash alone, as it always was.
        assert_eq!(
            settle(d(Bank(3)), None, no_sd(false), HOME, PACK),
            (d(Bank(3)), None)
        );
    }

    #[test]
    fn the_pulsar_vmu_takes_slot_2_unless_the_pack_was_chosen() {
        for cards in [sd(true), no_sd(true)] {
            assert_eq!(
                settle(d(HOME), None, cards, HOME, VMU),
                (d(HOME), Some(Card::Pulsar))
            );
            assert_eq!(settle(d(HOME), None, cards, HOME, PACK), (d(HOME), None));
        }
        // Nothing pulled: the pack, whichever was chosen.
        for cards in [sd(false), no_sd(false)] {
            assert_eq!(settle(d(HOME), None, cards, HOME, VMU), (d(HOME), None));
        }
    }

    /// Dropped and back: slot 2 returns to the pack, then to the VMU at the
    /// next pull, and then stays.
    #[test]
    fn the_pulsar_vmu_returns_to_slot_2_after_a_reconnect() {
        let (one, two) = settle(d(HOME), Some(Card::Pulsar), no_sd(false), HOME, VMU);
        assert_eq!((one, two), (d(HOME), None));
        let (one, two) = settle(one, two, no_sd(true), HOME, VMU);
        assert_eq!((one, two), (d(HOME), Some(Card::Pulsar)));
        assert_eq!(settle(one, two, no_sd(true), HOME, VMU), (one, two));
    }

    /// A card is never in both slots: slot 1 holding the Pulsar's VMU keeps
    /// it, and slot 2 takes it only once slot 1 has stepped away.
    #[test]
    fn slot_2_leaves_the_pulsar_vmu_to_slot_1() {
        assert_eq!(
            settle(Card::Pulsar, None, sd(true), HOME, VMU),
            (Card::Pulsar, None)
        );
        assert_eq!(
            settle(d(Bank(0)), None, sd(true), HOME, VMU),
            (d(Bank(0)), Some(Card::Pulsar))
        );
        // Slot 1's VMU has gone: it goes home, and slot 2 stays the pack.
        assert_eq!(
            settle(Card::Pulsar, None, sd(false), HOME, VMU),
            (d(HOME), None)
        );
    }

    /// A lent bank is slot 2's until its chord, pulled VMU or not, and one
    /// that has gone leaves the pack before anything else moves in.
    #[test]
    fn a_lent_bank_is_not_displaced() {
        assert_eq!(
            settle(d(Bank(3)), Some(d(Bank(4))), sd(true), HOME, VMU),
            (d(Bank(3)), Some(d(Bank(4))))
        );
        assert_eq!(
            settle(d(Bank(3)), Some(d(Bank(4))), no_sd(true), HOME, VMU),
            (d(Bank(3)), None)
        );
    }

    #[test]
    fn only_a_swap_with_the_pulsar_vmu_is_a_choice() {
        let p = Some(Card::Pulsar);
        let lent = Some(d(Bank(4)));
        for was in [PACK, VMU] {
            assert_eq!(choice_after(p, None, was), PACK);
            assert_eq!(choice_after(None, p, was), VMU);
            // Lending a bank, giving it back, and a chord that did nothing.
            assert_eq!(choice_after(None, lent, was), was);
            assert_eq!(choice_after(lent, None, was), was);
            assert_eq!(choice_after(None, None, was), was);
        }
    }

    /// With the VMU chosen, the chord from it and settle agree: the pack is
    /// chosen, so settle leaves it; chosen back, the VMU stays.
    #[test]
    fn the_chord_and_settle_do_not_fight() {
        let c = sd(true);
        let to = swap(d(HOME), Some(Card::Pulsar), c);
        let chosen = choice_after(Some(Card::Pulsar), to, VMU);
        assert_eq!(settle(d(HOME), to, c, HOME, chosen), (d(HOME), None));
        let back = swap(d(HOME), to, c);
        let chosen = choice_after(to, back, chosen);
        assert_eq!(
            settle(d(HOME), back, c, HOME, chosen),
            (d(HOME), Some(Card::Pulsar))
        );
    }

    #[test]
    fn the_record_never_names_the_pulsar() {
        assert_eq!(recorded(Card::Pulsar, HOME), HOME);
        assert_eq!(recorded(d(Bank(0)), HOME), Bank(0));
        assert_eq!(recorded(d(Held(2)), HOME), Held(2));
    }
}
