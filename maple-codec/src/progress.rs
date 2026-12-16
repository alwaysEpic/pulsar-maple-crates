// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The pull's progress bar, drawn as a VMU frame.
//!
//! During a pull the panel shows a progress bar and nothing else — no text, no
//! counters. So this is a 48×32 frame in the framebuffer
//! layout [`crate::vmu::lcd_frame`] produces, drawn in the idle image's place
//! while the link is filling sub-slot 2. It never appears over art a game is
//! drawing: the panel *is* the VMU's screen (ADR 001), and a game's screen
//! outranks ours.
//!
//! It lives in the codec rather than beside the panel because the panel is in
//! the firmware crate, where `cargo test` does not run — and a bar whose
//! arithmetic nothing exercises is how a full pull comes to draw 101 %.
//!
//! **Orientation: as viewed, not as the console sends it.** Like the logo, this
//! never crosses the Maple wire, so it is stored the right way up and drawn
//! without the 180 degree rotation a console frame needs.

use crate::vmu::{LCD_BYTES, LCD_HEIGHT, LCD_WIDTH};

/// Bytes in one row of the framebuffer.
const ROW_BYTES: usize = LCD_WIDTH / 8;

/// The bar's outer rectangle, inset from the 48×32 panel.
const LEFT: usize = 5;
const RIGHT: usize = LCD_WIDTH - 5 - 1;
const TOP: usize = 12;
const BOTTOM: usize = 19;
/// Gap between the frame and the fill, so a nearly-empty bar still reads as one.
const PAD: usize = 2;

const FILL_LEFT: usize = LEFT + PAD;
const FILL_RIGHT: usize = RIGHT - PAD;
const FILL_WIDTH: usize = FILL_RIGHT + 1 - FILL_LEFT;

const _: () = assert!(BOTTOM < LCD_HEIGHT);
const _: () = assert!(RIGHT < LCD_WIDTH);

fn set(frame: &mut [u8; LCD_BYTES], x: usize, y: usize) {
    if x >= LCD_WIDTH || y >= LCD_HEIGHT {
        return;
    }
    frame[y * ROW_BYTES + x / 8] |= 0x80 >> (x % 8);
}

/// The bar at `done` of `total`. `total` of 0 draws an empty bar rather than
/// dividing by it.
#[must_use]
pub fn frame(done: u16, total: u16) -> [u8; LCD_BYTES] {
    let mut f = [0u8; LCD_BYTES];

    // The outline.
    for x in LEFT..=RIGHT {
        set(&mut f, x, TOP);
        set(&mut f, x, BOTTOM);
    }
    for y in TOP..=BOTTOM {
        set(&mut f, LEFT, y);
        set(&mut f, RIGHT, y);
    }

    // The fill, rounded down, so a full bar means every block is actually in.
    // `done` is clamped rather than trusted: the caller reads two atomics that
    // are not written together, and a bar wider than its own outline is a
    // clearer bug on a bench than a panic is.
    let filled = if total == 0 {
        0
    } else {
        let done = usize::from(done.min(total));
        done * FILL_WIDTH / usize::from(total)
    };
    for x in FILL_LEFT..FILL_LEFT + filled {
        for y in TOP + PAD..=BOTTOM - PAD {
            set(&mut f, x, y);
        }
    }
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lit(f: &[u8; LCD_BYTES]) -> usize {
        f.iter().map(|b| b.count_ones() as usize).sum()
    }

    #[test]
    fn an_empty_bar_is_its_outline_and_a_full_one_is_solid() {
        let empty = frame(0, 181);
        let full = frame(181, 181);
        assert!(lit(&full) > lit(&empty));
        // Every fill column is lit at the end, and none at the start.
        let rows = BOTTOM - PAD - (TOP + PAD) + 1;
        assert_eq!(lit(&full) - lit(&empty), FILL_WIDTH * rows);
    }

    #[test]
    fn a_total_of_zero_does_not_divide_by_it() {
        let f = frame(0, 0);
        assert_eq!(lit(&f), lit(&frame(0, 181)), "outline only");
    }

    /// The two counters are read from separate atomics, so `done` can briefly
    /// exceed `total`. That must not draw outside the bar.
    #[test]
    fn more_done_than_total_is_clamped_to_full() {
        assert_eq!(frame(200, 181), frame(181, 181));
    }

    #[test]
    fn the_bar_stays_inside_the_panel() {
        let f = frame(90, 181);
        assert_eq!(f.len(), LCD_BYTES);
        // Nothing above the outline or below it.
        for y in 0..TOP {
            assert!(f[y * ROW_BYTES..(y + 1) * ROW_BYTES]
                .iter()
                .all(|&b| b == 0));
        }
        for y in BOTTOM + 1..LCD_HEIGHT {
            assert!(f[y * ROW_BYTES..(y + 1) * ROW_BYTES]
                .iter()
                .all(|&b| b == 0));
        }
    }
}
