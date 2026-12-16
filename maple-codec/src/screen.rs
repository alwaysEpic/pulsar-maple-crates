// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The screens a host draws on the Pulsar's VMU while it reads the card: "NOT READY",
//! what it is waiting on, and a bar with a count. Then a line or two when it is done.
//!
//! Two hosts read a Pulsar's card before they can serve it — this dongle and
//! `pulsar-link` on a PC — and a player should see the same screens from both
//! (2026-09-28). They live here so both draw them from one copy. While the card is
//! being read these outrank the console's art (2026-09-28): the read is a few
//! seconds at connect, and the art is back when it ends.
//!
//! This is the Pulsar's VMU, not the dongle's panel. The panel keeps its own bar
//! (`progress.rs`), under ADR 001.
//!
//! **Orientation: as viewed.** Like the logo these never cross the Maple wire, so
//! they are drawn the right way up. The Pulsar turns what it is sent for its
//! upside-down VMU; a console frame needs [`crate::vmu::rotate_180`] first, these
//! do not.

use crate::vmu::{LCD_BYTES, LCD_HEIGHT, LCD_WIDTH};

/// What the host is waiting on, for the second line of [`not_ready`].
pub const READING_CARD: &str = "READING CARD";
/// The Pulsar serves card reads only while its pad is idle.
pub const PUT_PAD_DOWN: &str = "PUT PAD DOWN";

const ROW_BYTES: usize = LCD_WIDTH / 8;

/// Glyph and gap: twelve characters fit across the screen.
const ADVANCE: usize = 4;

/// Glyphs 3 pixels wide and 5 tall, a row per byte in its low 3 bits, leftmost
/// pixel highest. Anything else draws as a space.
const fn glyph(c: char) -> [u8; 5] {
    match c {
        'A' => [0b010, 0b101, 0b111, 0b101, 0b101],
        'B' => [0b110, 0b101, 0b110, 0b101, 0b110],
        'C' => [0b011, 0b100, 0b100, 0b100, 0b011],
        'D' => [0b110, 0b101, 0b101, 0b101, 0b110],
        'E' => [0b111, 0b100, 0b110, 0b100, 0b111],
        'F' => [0b111, 0b100, 0b110, 0b100, 0b100],
        'G' => [0b011, 0b100, 0b101, 0b101, 0b011],
        'H' => [0b101, 0b101, 0b111, 0b101, 0b101],
        'I' => [0b111, 0b010, 0b010, 0b010, 0b111],
        'J' => [0b001, 0b001, 0b001, 0b101, 0b010],
        'K' => [0b101, 0b101, 0b110, 0b101, 0b101],
        'L' => [0b100, 0b100, 0b100, 0b100, 0b111],
        'M' => [0b101, 0b111, 0b111, 0b101, 0b101],
        'N' => [0b110, 0b101, 0b101, 0b101, 0b101],
        'O' | '0' => [0b111, 0b101, 0b101, 0b101, 0b111],
        'P' => [0b110, 0b101, 0b110, 0b100, 0b100],
        'Q' => [0b010, 0b101, 0b101, 0b110, 0b011],
        'R' => [0b110, 0b101, 0b110, 0b101, 0b101],
        'S' => [0b011, 0b100, 0b010, 0b001, 0b110],
        'T' => [0b111, 0b010, 0b010, 0b010, 0b010],
        'U' => [0b101, 0b101, 0b101, 0b101, 0b111],
        'V' => [0b101, 0b101, 0b101, 0b101, 0b010],
        'W' => [0b101, 0b101, 0b101, 0b111, 0b101],
        'X' => [0b101, 0b101, 0b010, 0b101, 0b101],
        'Y' => [0b101, 0b101, 0b010, 0b010, 0b010],
        'Z' => [0b111, 0b001, 0b010, 0b100, 0b111],
        '1' => [0b010, 0b110, 0b010, 0b010, 0b111],
        '2' => [0b110, 0b001, 0b010, 0b100, 0b111],
        '3' => [0b110, 0b001, 0b010, 0b001, 0b110],
        '4' => [0b101, 0b101, 0b111, 0b001, 0b001],
        '5' => [0b111, 0b100, 0b110, 0b001, 0b110],
        '6' => [0b011, 0b100, 0b111, 0b101, 0b111],
        '7' => [0b111, 0b001, 0b010, 0b010, 0b010],
        '8' => [0b111, 0b101, 0b111, 0b101, 0b111],
        '9' => [0b111, 0b101, 0b111, 0b001, 0b110],
        '/' => [0b001, 0b001, 0b010, 0b100, 0b100],
        '-' => [0b000, 0b000, 0b111, 0b000, 0b000],
        _ => [0; 5],
    }
}

fn set(frame: &mut [u8; LCD_BYTES], x: usize, y: usize) {
    if x < LCD_WIDTH && y < LCD_HEIGHT {
        frame[y * ROW_BYTES + x / 8] |= 0x80 >> (x % 8);
    }
}

/// One line of text, centred, its top at row `y`.
fn text(frame: &mut [u8; LCD_BYTES], y: usize, line: impl Iterator<Item = char> + Clone) {
    let width = (line.clone().count() * ADVANCE).saturating_sub(1);
    let left = LCD_WIDTH.saturating_sub(width) / 2;
    for (i, c) in line.enumerate() {
        for (dy, row) in glyph(c).into_iter().enumerate() {
            for dx in 0..3 {
                if row & (0b100 >> dx) != 0 {
                    set(frame, left + i * ADVANCE + dx, y + dy);
                }
            }
        }
    }
}

/// Up to four lines, spread down the screen.
#[must_use]
pub fn message(lines: &[&str]) -> [u8; LCD_BYTES] {
    let mut frame = [0; LCD_BYTES];
    let shown = lines.len().min(4);
    let top = (LCD_HEIGHT - shown * 8) / 2;
    for (i, line) in lines.iter().take(shown).enumerate() {
        text(&mut frame, top + 1 + i * 8, line.chars());
    }
    frame
}

/// `n` in decimal into `out` from `at`, returning where it ended.
fn push_number(out: &mut [u8], mut at: usize, n: usize) -> usize {
    let mut digits = [0u8; 20];
    let mut len = 0;
    let mut n = n;
    loop {
        digits[len] = b'0' + (n % 10) as u8;
        len += 1;
        n /= 10;
        if n == 0 {
            break;
        }
    }
    for &d in digits[..len].iter().rev() {
        if let Some(slot) = out.get_mut(at) {
            *slot = d;
        }
        at += 1;
    }
    at
}

/// The bar's outline, left and right; the fill goes between them.
const BAR_LEFT: usize = 4;
const BAR_RIGHT: usize = LCD_WIDTH - 5;
/// Pixels of fill in a full bar.
pub const BAR_INSIDE: usize = BAR_RIGHT - BAR_LEFT - 1;

/// How many of a bar's [`BAR_INSIDE`] pixels `done` of `of` fills, rounded down,
/// so a full bar means all of it is done. `done` past `of` is full; `of` of 0 is
/// empty rather than a division by it. A reader that redraws when this changes
/// redraws once per pixel, not once per count.
#[must_use]
pub fn bar_fill(done: usize, of: usize) -> usize {
    if of == 0 {
        return 0;
    }
    // Wide enough that no count overflows: this must never panic, whatever it is given.
    (BAR_INSIDE as u128 * done.min(of) as u128 / of as u128) as usize
}

/// A bar across the screen from row `top` to `bottom`, `done` of `of` filled.
fn bar(frame: &mut [u8; LCD_BYTES], top: usize, bottom: usize, done: usize, of: usize) {
    for x in BAR_LEFT..=BAR_RIGHT {
        set(frame, x, top);
        set(frame, x, bottom);
    }
    let filled = bar_fill(done, of);
    for y in top..=bottom {
        set(frame, BAR_LEFT, y);
        set(frame, BAR_RIGHT, y);
        for x in BAR_LEFT + 1..=BAR_LEFT + filled {
            set(frame, x, y);
        }
    }
}

/// The power-off warning, which both screens show while the card is written.
pub const SAVING: [&str; 3] = ["SAVING TO SD", "DONT", "POWER OFF"];
/// The first row of [`saving`]'s bar: the warning's three lines end above it.
const SAVING_BAR_TOP: usize = LCD_HEIGHT - 5;

/// The power-off warning ([`SAVING`]), with a bar under it when the write is a
/// long one that counts its progress (a new card's first boot: 15–20 s). The
/// warning is drawn exactly where it is without the bar, so it stays readable,
/// and does not move, for as long as the card is written. `of` of 0 draws no bar.
#[must_use]
pub fn saving(progress: Option<(usize, usize)>) -> [u8; LCD_BYTES] {
    let mut frame = message(&SAVING);
    if let Some((done, of)) = progress.filter(|&(_, of)| of > 0) {
        bar(&mut frame, SAVING_BAR_TOP, LCD_HEIGHT - 1, done, of);
    }
    frame
}

/// "NOT READY", what the host is doing ([`READING_CARD`], [`PUT_PAD_DOWN`]), and when
/// the size is known, a bar and `done/of`. `done` past `of` draws as full; `of` of 0
/// draws no bar rather than dividing by it.
#[must_use]
pub fn not_ready(doing: &str, progress: Option<(usize, usize)>) -> [u8; LCD_BYTES] {
    let mut frame = [0; LCD_BYTES];
    text(&mut frame, 2, "NOT READY".chars());
    text(&mut frame, 10, doing.chars());
    let Some((done, of)) = progress.filter(|&(_, of)| of > 0) else {
        return frame;
    };
    let done = done.min(of);
    bar(&mut frame, 18, 23, done, of);
    // Twelve characters is the width of the screen; a card has 256 blocks.
    let mut count = [b' '; 12];
    let mut end = push_number(&mut count, 0, done);
    if let Some(slash) = count.get_mut(end) {
        *slash = b'/';
    }
    end = push_number(&mut count, end + 1, of).min(count.len());
    text(&mut frame, 26, count[..end].iter().map(|&b| char::from(b)));
    frame
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lit(f: &[u8; LCD_BYTES], x: usize, y: usize) -> bool {
        f[y * ROW_BYTES + x / 8] & (0x80 >> (x % 8)) != 0
    }

    #[test]
    fn every_word_either_host_shows_is_in_the_font() {
        for line in [
            "NOT READY",
            READING_CARD,
            PUT_PAD_DOWN,
            "READY",
            "WRONG CARD",
            "SAVES KEPT",
            "ON THE PC",
            "0123456789/",
        ] {
            assert!(line.chars().count() <= 12, "{line}");
            for c in line.chars().filter(|&c| c != ' ') {
                assert_ne!(glyph(c), [0; 5], "{c}");
            }
        }
    }

    #[test]
    fn text_is_centred() {
        let f = message(&["I"]);
        // One glyph, 3 wide, starts at (48 - 3) / 2 = 22; one line starts at row 13.
        assert!((22..25).all(|x| lit(&f, x, 13)));
        assert!(!lit(&f, 21, 13) && !lit(&f, 25, 13));
        assert!(lit(&f, 23, 15) && !lit(&f, 22, 15));
    }

    #[test]
    fn the_bar_fills_with_progress() {
        let inside = |f: &[u8; LCD_BYTES]| (5..43).filter(|&x| lit(f, x, 20)).count();
        assert_eq!(inside(&not_ready(READING_CARD, Some((0, 15)))), 0);
        assert_eq!(inside(&not_ready(READING_CARD, Some((15, 15)))), 38);
        assert_eq!(inside(&not_ready(READING_CARD, Some((7, 14)))), 19);
        assert_eq!(
            not_ready(READING_CARD, Some((200, 185))),
            not_ready(READING_CARD, Some((185, 185)))
        );
        assert_eq!(not_ready("X", Some((0, 0))), not_ready("X", None));
        // No count overflows the bar's arithmetic, however large.
        assert_eq!(
            inside(&not_ready(READING_CARD, Some((usize::MAX, usize::MAX)))),
            38
        );
        assert_eq!(
            inside(&not_ready(READING_CARD, Some((usize::MAX / 2, usize::MAX)))),
            18
        );
    }

    #[test]
    fn the_count_is_written_out() {
        let mut out = [b' '; 12];
        let end = push_number(&mut out, 0, 185);
        out[end] = b'/';
        let end = push_number(&mut out, end + 1, 256);
        assert_eq!(&out[..end], b"185/256");
        // "6/15" is four glyphs wide, so it starts at (48 - 15) / 2 = 16, on row 26:
        // the 6's top row is 011.
        let f = not_ready(READING_CARD, Some((6, 15)));
        assert!(!lit(&f, 16, 26) && lit(&f, 17, 26) && lit(&f, 18, 26));
    }

    /// The bar goes under the warning, never over it: the frame with a bar is
    /// the plain warning down to the bar, and the warning's text ends above it.
    #[test]
    fn the_warning_reads_the_same_with_a_bar_under_it() {
        let plain = saving(None);
        assert_eq!(plain, message(&SAVING));
        assert!((SAVING_BAR_TOP..LCD_HEIGHT).all(|y| (0..LCD_WIDTH).all(|x| !lit(&plain, x, y))));
        for at in [(0, 4096), (1500, 4096), (4096, 4096)] {
            let f = saving(Some(at));
            assert_ne!(f, plain, "{at:?}: no bar");
            assert_eq!(
                f[..SAVING_BAR_TOP * ROW_BYTES],
                plain[..SAVING_BAR_TOP * ROW_BYTES],
                "{at:?}"
            );
        }
    }

    #[test]
    fn the_saving_bar_fills_with_the_count() {
        let inside = |f: &[u8; LCD_BYTES]| (5..43).filter(|&x| lit(f, x, 29)).count();
        assert_eq!(inside(&saving(Some((0, 4096)))), 0);
        assert_eq!(inside(&saving(Some((2048, 4096)))), 19);
        assert_eq!(inside(&saving(Some((4096, 4096)))), 38);
        assert_eq!(saving(Some((5000, 4096))), saving(Some((4096, 4096))));
        // Nothing to count draws the plain warning.
        assert_eq!(saving(Some((0, 0))), saving(None));
    }

    /// The fill is what both screens redraw on, so it must move only when a
    /// pixel does: a 4096-block zeroing sends the Pulsar 39 frames, not 4096.
    #[test]
    fn the_fill_moves_one_pixel_at_a_time() {
        let mut changes = 0;
        let mut last = bar_fill(0, 4096);
        assert_eq!(last, 0);
        for d in 1..=4096 {
            let now = bar_fill(d, 4096);
            assert!(now == last || now == last + 1, "{d}: {last} to {now}");
            changes += usize::from(now != last);
            last = now;
        }
        assert_eq!((last, changes), (BAR_INSIDE, BAR_INSIDE));
        assert_eq!(bar_fill(1, 0), 0);
        assert_eq!(bar_fill(usize::MAX, usize::MAX), BAR_INSIDE);
    }
}
