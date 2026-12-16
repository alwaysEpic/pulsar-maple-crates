// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Slot 2's write queue: which block the link pushes next, and which blocks a
//! park has to look at.
//!
//! The queue holds block *numbers*, never bytes. The link reads a block out of
//! the image when it pushes it, so a block the console writes twice before it
//! drains goes once, carrying the newer content. That coalescing is free, and it
//! is also what makes the order matter: what goes on the air is always the
//! image's newest content, so a newer FAT or directory can reach the card ahead
//! of the data it points at unless the order prevents it.
//!
//! # Data before metadata, and never past data in flight
//!
//! Root, FAT and directory blocks ([`is_metadata`]) wait until no data block is
//! queued **and** none is still in the link unconfirmed. Both halves are needed,
//! and both were reproduced in tests, not seen on a console (2026-09-28):
//!
//! - **Queued.** Two saves queued as `199 FAT DIR 198 FAT DIR` dedup to
//!   `199 FAT DIR 198`, and the FAT and directory pushed third carry the second
//!   save too. A VMU pulled before 198 lands holds a directory entry pointing at
//!   a block that was never written.
//! - **In flight.** The Pulsar coalesces a newer copy of a block into the older
//!   copy's place in its drain order. If a FAT is still staged
//!   there when a data block goes out, a second FAT would take the first one's
//!   place, ahead of that data. Holding metadata until every data block the link
//!   has sent is confirmed means the Pulsar never has data staged behind a FAT or
//!   directory block that a newer copy could jump.
//!
//! The price is one round trip per save: the FAT and directory go when the last
//! data block's `84 WRITTEN` comes back, not right behind it.
//!
//! # What a park has to copy
//!
//! [`WriteQueue::touched`] is every block the console wrote since the card last
//! matched the image, which is when the queue and the link were both empty
//! ([`WriteQueue::settle`]). The park needs this, not just what is still owed: a
//! new save whose data blocks were all confirmed, with
//! only its FAT and directory still owed, has no owed block in any file's chain.
//! Judged by what is owed, nothing would be copied, the park would clear the FAT
//! and directory, and the save would be on neither card.

use crate::vmu::{FILE_INFO_BLOCK, NUM_BLOCKS, NUM_FILE_INFO_BLOCKS};
use crate::vmu_files::BlockSet;

/// The lowest directory block. Everything from here to the root is metadata.
const METADATA_BOTTOM: u16 = FILE_INFO_BLOCK + 1 - NUM_FILE_INFO_BLOCKS;

/// Root, FAT or directory: a block that points at other blocks.
#[must_use]
pub const fn is_metadata(block: u8) -> bool {
    block as u16 >= METADATA_BOTTOM
}

/// Whether `set` holds any block that is not metadata.
#[must_use]
pub fn holds_data(set: &BlockSet) -> bool {
    (0..METADATA_BOTTOM).any(|b| set.contains(b as u8))
}

/// Block numbers in the order they were first queued.
///
/// Room for every block number, and a block is in at most one ring once, so a
/// push can never be refused for want of room.
struct Ring {
    order: [u8; NUM_BLOCKS as usize],
    head: u16,
    len: u16,
}

impl Ring {
    const fn new() -> Self {
        Self {
            order: [0; NUM_BLOCKS as usize],
            head: 0,
            len: 0,
        }
    }

    fn push(&mut self, block: u8) {
        let at = (self.head + self.len) % NUM_BLOCKS;
        self.order[usize::from(at)] = block;
        self.len += 1;
    }

    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let block = self.order[usize::from(self.head)];
        self.head = (self.head + 1) % NUM_BLOCKS;
        self.len -= 1;
        Some(block)
    }

    fn each(&self, mut f: impl FnMut(u8)) {
        for i in 0..self.len {
            f(self.order[usize::from((self.head + i) % NUM_BLOCKS)]);
        }
    }
}

/// See the module note.
pub struct WriteQueue {
    data: Ring,
    metadata: Ring,
    /// In either ring: a block already waiting is not queued twice.
    queued: BlockSet,
    /// Written by the console since the card last matched the image.
    touched: BlockSet,
}

impl Default for WriteQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl WriteQueue {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            data: Ring::new(),
            metadata: Ring::new(),
            queued: BlockSet::new(),
            touched: BlockSet::new(),
        }
    }

    /// The console committed `block`.
    pub fn push(&mut self, block: u8) {
        self.touched.insert(block);
        self.requeue(block);
    }

    /// A push that was not confirmed on the card goes back. Idempotent: a block
    /// already waiting carries the newer content anyway.
    pub fn requeue(&mut self, block: u8) {
        if self.queued.contains(block) {
            return;
        }
        self.queued.insert(block);
        if is_metadata(block) {
            self.metadata.push(block);
        } else {
            self.data.push(block);
        }
    }

    /// The next block to push. `data_in_flight` is whether the link holds a
    /// data block it has sent and not seen confirmed; while it does, and while
    /// any data is queued, metadata waits.
    pub fn pop(&mut self, data_in_flight: bool) -> Option<u8> {
        let block = match self.data.pop() {
            Some(block) => block,
            None if data_in_flight => return None,
            None => self.metadata.pop()?,
        };
        self.queued.remove(block);
        Some(block)
    }

    /// The link owes nothing: if nothing is queued either, the card matches the
    /// image and nothing touched before now can need a park.
    pub fn settle(&mut self) {
        if self.is_empty() {
            self.touched = BlockSet::new();
        }
    }

    /// Blocks waiting, as a set.
    #[must_use]
    pub fn owed(&self) -> BlockSet {
        let mut owed = BlockSet::new();
        self.data.each(|b| owed.insert(b));
        self.metadata.each(|b| owed.insert(b));
        owed
    }

    /// Blocks written since the card last matched the image. See the module note.
    #[must_use]
    pub fn touched(&self) -> BlockSet {
        self.touched
    }

    /// The blocks a park has to find the files of: everything touched, once
    /// anything is still owed — here or by the link (`link_owed`). Nothing
    /// owed, nothing to park.
    #[must_use]
    pub fn park_blocks(&self, link_owed: &BlockSet) -> BlockSet {
        let mut blocks = self.owed();
        blocks.union(link_owed);
        if !blocks.is_empty() {
            blocks.union(&self.touched);
        }
        blocks
    }

    #[must_use]
    pub fn len(&self) -> u16 {
        self.data.len + self.metadata.len
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Empty it. Returns how many blocks were waiting.
    pub fn clear(&mut self) -> u16 {
        let n = self.len();
        *self = Self::new();
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vmu::{FAT_BLOCK, SYSTEM_BLOCK};

    const FAT: u8 = FAT_BLOCK as u8;
    const ROOT: u8 = SYSTEM_BLOCK as u8;
    const DIR: u8 = FILE_INFO_BLOCK as u8;

    fn drain(q: &mut WriteQueue) -> ([u8; 256], usize) {
        let mut out = [0u8; 256];
        let mut n = 0;
        while let Some(b) = q.pop(false) {
            out[n] = b;
            n += 1;
        }
        (out, n)
    }

    #[test]
    fn metadata_is_what_is_metadata() {
        assert!(is_metadata(ROOT) && is_metadata(FAT) && is_metadata(DIR));
        assert!(is_metadata(METADATA_BOTTOM as u8));
        assert!(!is_metadata(METADATA_BOTTOM as u8 - 1));
        assert!(!is_metadata(0));
    }

    /// Two saves coalesced must not put the second save's
    /// directory entry on the card ahead of its data.
    #[test]
    fn two_coalesced_saves_drain_all_data_before_any_metadata() {
        let mut q = WriteQueue::new();
        for b in [199, FAT, DIR, 198, FAT, DIR] {
            q.push(b);
        }
        let (out, n) = drain(&mut q);
        assert_eq!(&out[..n], &[199, 198, FAT, DIR]);
    }

    #[test]
    fn metadata_waits_for_data_the_link_has_not_seen_confirmed() {
        let mut q = WriteQueue::new();
        q.push(199);
        q.push(FAT);
        assert_eq!(q.pop(false), Some(199));
        assert_eq!(q.pop(true), None, "199 is in flight: the FAT waits");
        assert_eq!(q.len(), 1, "and is still owed");
        assert_eq!(q.pop(false), Some(FAT));
    }

    #[test]
    fn data_goes_while_data_is_in_flight() {
        let mut q = WriteQueue::new();
        q.push(FAT);
        q.push(10);
        assert_eq!(q.pop(true), Some(10));
        assert_eq!(q.pop(true), None);
    }

    #[test]
    fn metadata_keeps_the_consoles_order_among_itself() {
        let mut q = WriteQueue::new();
        for b in [DIR, FAT, 5] {
            q.push(b);
        }
        let (out, n) = drain(&mut q);
        assert_eq!(&out[..n], &[5, DIR, FAT]);
    }

    #[test]
    fn a_block_is_queued_once_until_it_is_popped() {
        let mut q = WriteQueue::new();
        q.push(7);
        q.push(7);
        q.requeue(7);
        assert_eq!(q.len(), 1);
        assert_eq!(q.pop(false), Some(7));
        q.requeue(7);
        assert_eq!(q.pop(false), Some(7), "and may come back once it has gone");
    }

    #[test]
    fn every_block_fits_at_once() {
        let mut q = WriteQueue::new();
        for b in 0..=u8::MAX {
            q.push(b);
        }
        assert_eq!(q.len(), NUM_BLOCKS);
        let (_, n) = drain(&mut q);
        assert_eq!(n, usize::from(NUM_BLOCKS));
    }

    /// A save whose data was confirmed and whose
    /// metadata was not is still something a park has to find.
    #[test]
    fn touched_outlives_the_push_until_the_card_matches() {
        let mut q = WriteQueue::new();
        for b in [199, FAT, DIR] {
            q.push(b);
        }
        assert_eq!(q.pop(false), Some(199));
        q.settle(); // the link would not call this with 199 owed; the queue still guards
        assert!(q.touched().contains(199), "FAT and DIR are still queued");
        assert!(!q.owed().contains(199));

        assert_eq!(q.pop(false), Some(FAT));
        assert_eq!(q.pop(false), Some(DIR));
        q.settle();
        assert!(q.touched().is_empty(), "nothing queued: the card matches");
    }

    #[test]
    fn park_blocks_are_touched_only_while_something_is_owed() {
        let mut q = WriteQueue::new();
        q.push(199);
        assert_eq!(q.pop(false), Some(199));
        assert!(q.park_blocks(&BlockSet::new()).is_empty(), "nothing owed");
        let mut link = BlockSet::new();
        link.insert(199);
        assert!(q.park_blocks(&link).contains(199));
    }

    #[test]
    fn a_requeue_is_not_a_console_write() {
        let mut q = WriteQueue::new();
        q.requeue(12);
        assert!(!q.touched().contains(12));
    }

    #[test]
    fn holds_data_ignores_metadata() {
        let mut s = BlockSet::new();
        s.insert(FAT);
        s.insert(DIR);
        assert!(!holds_data(&s));
        s.insert(0);
        assert!(holds_data(&s));
    }

    #[test]
    fn clear_counts_and_forgets_everything() {
        let mut q = WriteQueue::new();
        q.push(1);
        q.push(FAT);
        assert_eq!(q.clear(), 2);
        assert!(q.is_empty() && q.touched().is_empty() && q.owed().is_empty());
    }
}
