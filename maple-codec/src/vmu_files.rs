// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Files on a VMU image, and copying them from one card to another ([ADR 003]).
//!
//! When a generation of the Pulsar's card ends with saves still owed to it, the
//! saves are **parked**: copied into the dongle's own card as files, never
//! dropped and never written as raw blocks onto whatever card is docked next.
//! This is that copy. A future auto-copy is the same operation in the other
//! direction, which is why it is a pure function over two images and not
//! firmware.
//!
//! # All or nothing
//!
//! [`copy_files`] checks every file before it writes any. A park that stopped
//! half way would leave the first files in slot 1, and the retry — the park is
//! retried when the player frees room — would then find their names taken by
//! its own earlier half. So a park that cannot place every file places none and
//! says why ([`CopyError`]), and the caller holds the old image until it can.
//!
//! A file already in the destination under the same name *with the same
//! content* is counted as copied rather than as a clash. That is what makes a
//! retry after a partial power cut idempotent, and it is true: the save is
//! there.
//!
//! # Byte order
//!
//! Image order, as everywhere in this crate ([`crate::vmu_link`] "Block
//! bytes"): the root's fields, the FAT's entries and the directory's are
//! little-endian 16-bit, as the VMU filesystem documents them.
//!
//! [ADR 003]: https://github.com/alwaysEpic/pulsar-maple-bridge/blob/main/docs/decisions/003-saves-are-never-deleted-by-firmware.md

use crate::vmu::{
    BYTES_PER_BLOCK, FAT_BLOCK, FAT_END, FAT_FREE, FILE_INFO_BLOCK, MEMORY_BYTES, NUM_BLOCKS,
    NUM_FILE_INFO_BLOCKS, SYSTEM_BLOCK,
};

/// A directory entry.
pub const ENTRY_BYTES: usize = 32;
pub const ENTRIES_PER_BLOCK: usize = BYTES_PER_BLOCK / ENTRY_BYTES;
/// Entries in the whole directory: 13 blocks of 16.
pub const DIR_ENTRIES: usize = NUM_FILE_INFO_BLOCKS as usize * ENTRIES_PER_BLOCK;

/// Byte 0 of a directory entry.
pub mod kind {
    pub const NONE: u8 = 0x00;
    pub const DATA: u8 = 0x33;
    /// A mini-game. It must start at block 0 and run upwards, contiguous, and a
    /// card holds at most one.
    pub const GAME: u8 = 0xCC;
}

/// Where a file's first block is, in its entry.
const FIRST_BLOCK: usize = 0x02;
/// The file name: 12 bytes, and the identity a game finds its save by.
const NAME: core::ops::Range<usize> = 0x04..0x10;
/// The root's count of user blocks: the ones a file may occupy, from 0 up.
const ROOT_USER_BLOCKS: usize = 0x50;

/// The lowest directory block; nothing a file owns may be at or above it.
const DIR_BOTTOM: u16 = FILE_INFO_BLOCK + 1 - NUM_FILE_INFO_BLOCKS;

/// A card read a block at a time.
///
/// Not a `&[u8; MEMORY_BYTES]`, because the firmware's two images sit behind
/// locks that core 1 also takes: a copy that held one for its whole run would
/// stall the Maple loop. Block by block, each lock is a memcpy long.
pub trait Blocks {
    fn read(&self, block: u16, out: &mut [u8; BYTES_PER_BLOCK]);
}

/// A card that can also be written.
pub trait BlocksMut: Blocks {
    fn write(&mut self, block: u16, data: &[u8; BYTES_PER_BLOCK]);
}

impl Blocks for [u8; MEMORY_BYTES] {
    fn read(&self, block: u16, out: &mut [u8; BYTES_PER_BLOCK]) {
        out.copy_from_slice(crate::vmu::block(self, block));
    }
}

impl BlocksMut for [u8; MEMORY_BYTES] {
    fn write(&mut self, block: u16, data: &[u8; BYTES_PER_BLOCK]) {
        *crate::vmu::block_mut(self, block) = *data;
    }
}

/// One bit per block number.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BlockSet([u8; NUM_BLOCKS as usize / 8]);

impl BlockSet {
    #[must_use]
    pub const fn new() -> Self {
        Self([0; NUM_BLOCKS as usize / 8])
    }

    pub fn insert(&mut self, block: u8) {
        self.0[usize::from(block / 8)] |= 1 << (block % 8);
    }

    pub fn remove(&mut self, block: u8) {
        self.0[usize::from(block / 8)] &= !(1 << (block % 8));
    }

    #[must_use]
    pub const fn contains(&self, block: u8) -> bool {
        self.0[(block / 8) as usize] & (1 << (block % 8)) != 0
    }

    pub fn union(&mut self, other: &Self) {
        for (a, b) in self.0.iter_mut().zip(other.0) {
            *a |= b;
        }
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.iter().all(|&b| b == 0)
    }
}

/// One bit per directory entry, numbered from the top directory block down.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EntrySet([u8; DIR_ENTRIES / 8]);

impl EntrySet {
    #[must_use]
    pub const fn new() -> Self {
        Self([0; DIR_ENTRIES / 8])
    }

    pub fn insert(&mut self, entry: usize) {
        self.0[entry / 8] |= 1 << (entry % 8);
    }

    #[must_use]
    pub const fn contains(&self, entry: usize) -> bool {
        self.0[entry / 8] & (1 << (entry % 8)) != 0
    }

    #[must_use]
    pub fn len(&self) -> usize {
        self.0.iter().map(|b| b.count_ones() as usize).sum()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.iter().all(|&b| b == 0)
    }
}

/// The directory block entry `entry` lives in, and its byte offset there.
const fn entry_at(entry: usize) -> (u16, usize) {
    (
        FILE_INFO_BLOCK - (entry / ENTRIES_PER_BLOCK) as u16,
        (entry % ENTRIES_PER_BLOCK) * ENTRY_BYTES,
    )
}

fn fat_get(fat: &[u8; BYTES_PER_BLOCK], block: u16) -> u16 {
    let at = usize::from(block) * 2;
    u16::from_le_bytes([fat[at], fat[at + 1]])
}

fn fat_set(fat: &mut [u8; BYTES_PER_BLOCK], block: u16, value: u16) {
    let at = usize::from(block) * 2;
    fat[at..at + 2].copy_from_slice(&value.to_le_bytes());
}

fn u16_at(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

/// A file's blocks in chain order, as far as the chain can be followed.
///
/// Stops at the end marker, at a link out of the user area or to a free block,
/// and after [`NUM_BLOCKS`] steps whatever the FAT says — a chain that loops is
/// a corrupt FAT, and following it for ever would hang core 0.
struct Chain {
    blocks: [u16; NUM_BLOCKS as usize],
    len: usize,
}

impl Chain {
    fn of(fat: &[u8; BYTES_PER_BLOCK], first: u16) -> Self {
        let mut chain = Self {
            blocks: [0; NUM_BLOCKS as usize],
            len: 0,
        };
        let mut at = first;
        while at < DIR_BOTTOM && chain.len < chain.blocks.len() {
            chain.blocks[chain.len] = at;
            chain.len += 1;
            match fat_get(fat, at) {
                FAT_END | FAT_FREE => break,
                next => at = next,
            }
        }
        chain
    }

    fn as_slice(&self) -> &[u16] {
        &self.blocks[..self.len]
    }
}

/// The files in `card`'s directory whose chain holds any block in `owed`.
///
/// **Which files a park copies.** The firmware passes every block the console
/// wrote since the card last matched the image, not only the blocks still owed:
/// a save whose data reached the card ahead of its FAT and directory owes no
/// block in its own chain, and is still lost without its metadata
/// ([`crate::vmu_queue`]). A write to the FAT or the directory alone — a delete
/// or a rename that never reached the card — touches no file's chain, so
/// nothing is copied and the card's own copy stands, which is what the player
/// sees in the BIOS anyway.
pub fn owed_files(card: &impl Blocks, owed: &BlockSet) -> EntrySet {
    let mut files = EntrySet::new();
    if owed.is_empty() {
        return files;
    }
    let mut fat = [0u8; BYTES_PER_BLOCK];
    card.read(FAT_BLOCK, &mut fat);
    let mut dir = [0u8; BYTES_PER_BLOCK];
    for entry in 0..DIR_ENTRIES {
        let (block, at) = entry_at(entry);
        if at == 0 {
            card.read(block, &mut dir);
        }
        let e = &dir[at..at + ENTRY_BYTES];
        if e[0] == kind::NONE {
            continue;
        }
        let chain = Chain::of(&fat, u16_at(e, FIRST_BLOCK));
        // `Chain` never yields a block at or above the directory, so each one
        // fits a `u8`.
        if chain
            .as_slice()
            .iter()
            .any(|&b| u8::try_from(b).is_ok_and(|b| owed.contains(b)))
        {
            files.insert(entry);
        }
    }
    files
}

/// Why nothing was copied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CopyError {
    /// Not enough free user blocks or directory entries for every file, or a
    /// mini-game where one already is.
    Full,
    /// A file of that name is already there with other content. Never
    /// overwritten and never renamed: the game finds its save by name, so a
    /// renamed copy would be a save it cannot see (ADR 003 rule 5).
    NameTaken,
}

/// What [`copy_files`] did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Copied {
    /// Files written into the destination.
    pub files: u16,
    /// Blocks of data those files took.
    pub blocks: u16,
    /// Files already there, same name and same content.
    pub already: u16,
    /// Directory entries whose chain could not be followed at all. There is
    /// nothing to copy: the source card itself cannot load them.
    pub unreadable: u16,
}

/// Three passes over the same plan. Each starts from the destination's FAT as
/// it was before the first, so each reaches the same allocations; only what
/// it writes differs. Not the FAT as it stands: the Directory pass runs after
/// the planned FAT is written, and planning against that would place every
/// entry on blocks its own copy had already taken.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Pass {
    /// Decide where everything goes and whether it fits. Writes nothing.
    Plan,
    /// Copy the data blocks.
    Data,
    /// Write the directory entries. The FAT goes between the two.
    Directory,
}

/// Copy the files `files` names from `src` into `dst`, whole, under their own
/// names. Either every file is placed or `dst` is untouched.
///
/// The write order is data, then FAT, then directory — the console's own — so
/// a power cut part way leaves at worst blocks allocated to no file, never a
/// directory entry pointing at blocks that are not there yet.
pub fn copy_files(
    src: &impl Blocks,
    files: &EntrySet,
    dst: &mut impl BlocksMut,
) -> Result<Copied, CopyError> {
    let mut before = [0u8; BYTES_PER_BLOCK];
    dst.read(FAT_BLOCK, &mut before);
    let (copied, fat) = walk(src, files, dst, &before, Pass::Plan)?;
    if copied.files == 0 {
        return Ok(copied);
    }
    walk(src, files, dst, &before, Pass::Data)?;
    dst.write(FAT_BLOCK, &fat);
    walk(src, files, dst, &before, Pass::Directory)?;
    Ok(copied)
}

/// Whether [`copy_files`] would succeed, without writing anything.
pub fn check_copy(
    src: &impl Blocks,
    files: &EntrySet,
    dst: &mut impl BlocksMut,
) -> Result<Copied, CopyError> {
    let mut before = [0u8; BYTES_PER_BLOCK];
    dst.read(FAT_BLOCK, &mut before);
    walk(src, files, dst, &before, Pass::Plan).map(|(copied, _)| copied)
}

fn walk(
    src: &impl Blocks,
    files: &EntrySet,
    dst: &mut impl BlocksMut,
    fat: &[u8; BYTES_PER_BLOCK],
    pass: Pass,
) -> Result<(Copied, [u8; BYTES_PER_BLOCK]), CopyError> {
    let mut plan = Plan::new(dst, fat);
    for entry in 0..DIR_ENTRIES {
        if files.contains(entry) {
            plan.place(src, entry, dst, pass)?;
        }
    }
    Ok((plan.copied, plan.fat))
}

/// The destination as a plan sees it: its FAT with this plan's allocations in,
/// and which of its directory entries this plan has claimed.
struct Plan {
    fat: [u8; BYTES_PER_BLOCK],
    user_blocks: u16,
    claimed: EntrySet,
    has_game: bool,
    copied: Copied,
}

impl Plan {
    fn new(dst: &impl Blocks, fat: &[u8; BYTES_PER_BLOCK]) -> Self {
        let fat = *fat;
        let mut root = [0u8; BYTES_PER_BLOCK];
        dst.read(SYSTEM_BLOCK, &mut root);
        // A card claiming more user blocks than sit below its directory is not
        // one to allocate into by its own word.
        let user_blocks = u16_at(&root, ROOT_USER_BLOCKS).min(DIR_BOTTOM);
        let mut has_game = false;
        let mut dir = [0u8; BYTES_PER_BLOCK];
        for entry in 0..DIR_ENTRIES {
            let (block, at) = entry_at(entry);
            if at == 0 {
                dst.read(block, &mut dir);
            }
            has_game |= dir[at] == kind::GAME;
        }
        Self {
            fat,
            user_blocks,
            claimed: EntrySet::new(),
            has_game,
            copied: Copied::default(),
        }
    }

    fn place(
        &mut self,
        src: &impl Blocks,
        entry: usize,
        dst: &mut impl BlocksMut,
        pass: Pass,
    ) -> Result<(), CopyError> {
        let mut src_fat = [0u8; BYTES_PER_BLOCK];
        src.read(FAT_BLOCK, &mut src_fat);
        let mut buf = [0u8; BYTES_PER_BLOCK];
        let (dir_block, at) = entry_at(entry);
        src.read(dir_block, &mut buf);
        let mut e = [0u8; ENTRY_BYTES];
        e.copy_from_slice(&buf[at..at + ENTRY_BYTES]);
        if e[0] == kind::NONE {
            return Ok(());
        }
        let chain = Chain::of(&src_fat, u16_at(&e, FIRST_BLOCK));
        if chain.len == 0 {
            self.copied.unreadable += 1;
            return Ok(());
        }

        // The name first: a clash is decided before any room is spent on it.
        if let Some(existing) = find_name(dst, &e[NAME]) {
            if same_content(src, &chain, dst, existing) {
                self.copied.already += 1;
                return Ok(());
            }
            return Err(CopyError::NameTaken);
        }

        let mut to = [0u16; NUM_BLOCKS as usize];
        let n = chain.len;
        if e[0] == kind::GAME {
            // Only one, and only from block 0 up: that is where the VMU runs it.
            if self.has_game || n > usize::from(self.user_blocks) {
                return Err(CopyError::Full);
            }
            for (i, slot) in to[..n].iter_mut().enumerate() {
                let b = i as u16;
                if fat_get(&self.fat, b) != FAT_FREE {
                    return Err(CopyError::Full);
                }
                *slot = b;
            }
            self.has_game = true;
        } else {
            // Highest free block first, as the BIOS allocates a save.
            let mut got = 0;
            for b in (0..self.user_blocks).rev() {
                if got == n {
                    break;
                }
                if fat_get(&self.fat, b) == FAT_FREE {
                    to[got] = b;
                    got += 1;
                }
            }
            if got < n {
                return Err(CopyError::Full);
            }
        }
        let Some(slot) = self.free_entry(dst) else {
            return Err(CopyError::Full);
        };

        for i in 0..n {
            let next = if i + 1 < n { to[i + 1] } else { FAT_END };
            fat_set(&mut self.fat, to[i], next);
        }
        self.claimed.insert(slot);
        self.copied.files += 1;
        self.copied.blocks += n as u16;

        match pass {
            Pass::Plan => {}
            Pass::Data => {
                for (&from, &into) in chain.as_slice().iter().zip(&to[..n]) {
                    src.read(from, &mut buf);
                    dst.write(into, &buf);
                }
            }
            Pass::Directory => {
                // The entry as it was — type, copy flag, name, timestamp, size,
                // header offset — with only where it starts changed.
                e[FIRST_BLOCK..FIRST_BLOCK + 2].copy_from_slice(&to[0].to_le_bytes());
                let (block, at) = entry_at(slot);
                dst.read(block, &mut buf);
                buf[at..at + ENTRY_BYTES].copy_from_slice(&e);
                dst.write(block, &buf);
            }
        }
        Ok(())
    }

    /// The first empty directory entry in `dst` this plan has not claimed.
    fn free_entry(&self, dst: &impl Blocks) -> Option<usize> {
        let mut dir = [0u8; BYTES_PER_BLOCK];
        for entry in 0..DIR_ENTRIES {
            let (block, at) = entry_at(entry);
            if at == 0 {
                dst.read(block, &mut dir);
            }
            if dir[at] == kind::NONE && !self.claimed.contains(entry) {
                return Some(entry);
            }
        }
        None
    }
}

/// The entry in `card`'s directory with this name, if there is one.
fn find_name(card: &impl Blocks, name: &[u8]) -> Option<[u8; ENTRY_BYTES]> {
    let mut dir = [0u8; BYTES_PER_BLOCK];
    for entry in 0..DIR_ENTRIES {
        let (block, at) = entry_at(entry);
        if at == 0 {
            card.read(block, &mut dir);
        }
        let e = &dir[at..at + ENTRY_BYTES];
        if e[0] != kind::NONE && &e[NAME] == name {
            let mut out = [0u8; ENTRY_BYTES];
            out.copy_from_slice(e);
            return Some(out);
        }
    }
    None
}

/// Whether `existing` in `dst` holds exactly the blocks `chain` does in `src`.
fn same_content(
    src: &impl Blocks,
    chain: &Chain,
    dst: &impl Blocks,
    existing: [u8; ENTRY_BYTES],
) -> bool {
    let mut fat = [0u8; BYTES_PER_BLOCK];
    dst.read(FAT_BLOCK, &mut fat);
    let theirs = Chain::of(&fat, u16_at(&existing, FIRST_BLOCK));
    if theirs.len != chain.len {
        return false;
    }
    let mut a = [0u8; BYTES_PER_BLOCK];
    let mut b = [0u8; BYTES_PER_BLOCK];
    chain
        .as_slice()
        .iter()
        .zip(theirs.as_slice())
        .all(|(&x, &y)| {
            src.read(x, &mut a);
            dst.read(y, &mut b);
            a == b
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vmu::{block, format_image};

    fn formatted() -> [u8; MEMORY_BYTES] {
        let mut image = [0u8; MEMORY_BYTES];
        format_image(&mut image);
        image
    }

    fn name(s: &str) -> [u8; 12] {
        let mut n = [b' '; 12];
        n[..s.len()].copy_from_slice(s.as_bytes());
        n
    }

    /// Put a file on `image` the way the BIOS would: data, chain, entry in the
    /// first free slot. Each block is filled with `fill` plus its index, so two
    /// blocks of one file differ. Returns the entry's index.
    fn put(image: &mut [u8; MEMORY_BYTES], k: u8, n: &str, blocks: &[u16], fill: u8) -> usize {
        let mut fat = *block(image, FAT_BLOCK);
        for (i, &b) in blocks.iter().enumerate() {
            let next = blocks.get(i + 1).copied().unwrap_or(FAT_END);
            fat_set(&mut fat, b, next);
            image.write(b, &[fill.wrapping_add(i as u8); BYTES_PER_BLOCK]);
        }
        image.write(FAT_BLOCK, &fat);
        let slot = (0..DIR_ENTRIES)
            .find(|&e| {
                let (b, at) = entry_at(e);
                block(image, b)[at] == kind::NONE
            })
            .expect("room in the directory");
        let (b, at) = entry_at(slot);
        let mut dir = *block(image, b);
        let e = &mut dir[at..at + ENTRY_BYTES];
        e.fill(0);
        e[0] = k;
        e[FIRST_BLOCK..FIRST_BLOCK + 2].copy_from_slice(&blocks[0].to_le_bytes());
        e[NAME].copy_from_slice(&name(n));
        e[0x10..0x18].copy_from_slice(&[0x20, 0x26, 0x09, 0x28, 0x12, 0x00, 0x00, 0x01]);
        e[0x18..0x1A].copy_from_slice(&(blocks.len() as u16).to_le_bytes());
        e[0x1A..0x1C].copy_from_slice(&1u16.to_le_bytes());
        image.write(b, &dir);
        slot
    }

    /// The file named `n` on `image`: its entry and its blocks' bytes.
    fn file(image: &[u8; MEMORY_BYTES], n: &str) -> Option<([u8; ENTRY_BYTES], usize, [u8; 4])> {
        let e = find_name(image, &name(n))?;
        let chain = Chain::of(block(image, FAT_BLOCK), u16_at(&e, FIRST_BLOCK));
        // The first byte of up to four blocks is enough to tell them apart.
        let mut firsts = [0u8; 4];
        for (f, &b) in firsts.iter_mut().zip(chain.as_slice()) {
            *f = block(image, b)[0];
        }
        Some((e, chain.len, firsts))
    }

    fn owed(blocks: &[u8]) -> BlockSet {
        let mut s = BlockSet::new();
        for &b in blocks {
            s.insert(b);
        }
        s
    }

    fn free_blocks(image: &[u8; MEMORY_BYTES]) -> usize {
        let fat = block(image, FAT_BLOCK);
        (0..200).filter(|&b| fat_get(fat, b) == FAT_FREE).count()
    }

    #[test]
    fn a_new_two_block_save_is_copied_whole_under_its_own_name() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "SONIC2", &[199, 198], 0x40);
        let files = owed_files(&old, &owed(&[199, 198, 254, 253]));
        assert_eq!(files.len(), 1);

        let mut slot1 = formatted();
        let copied = copy_files(&old, &files, &mut slot1).expect("room");
        assert_eq!((copied.files, copied.blocks), (1, 2));

        let (e, len, firsts) = file(&slot1, "SONIC2").expect("parked");
        assert_eq!(len, 2);
        assert_eq!(firsts[..2], [0x40, 0x41], "in chain order");
        let (orig, _, _) = file(&old, "SONIC2").unwrap();
        assert_eq!(e[..FIRST_BLOCK], orig[..FIRST_BLOCK]);
        assert_eq!(
            e[FIRST_BLOCK + 2..],
            orig[FIRST_BLOCK + 2..],
            "entry as it was"
        );
        assert_eq!(free_blocks(&slot1), 198);
    }

    /// A new save whose data blocks were confirmed
    /// before the card left, with only its FAT and directory owed. Judged by
    /// the owed blocks alone nothing is copied and the save is on neither card.
    #[test]
    fn a_save_whose_data_landed_and_metadata_did_not_is_still_parked() {
        use crate::vmu_queue::WriteQueue;
        let mut old = formatted();
        put(&mut old, kind::DATA, "SONIC2", &[199, 198], 0x40);

        let mut q = WriteQueue::new();
        for b in [199, 198, 254, 253] {
            q.push(b);
        }
        // 199 and 198 go and are confirmed; the card leaves before the FAT goes.
        assert_eq!(q.pop(false), Some(199));
        assert_eq!(q.pop(false), Some(198));
        assert!(
            owed_files(&old, &q.owed()).is_empty(),
            "the owed blocks alone miss it"
        );

        let files = owed_files(&old, &q.park_blocks(&BlockSet::new()));
        assert_eq!(files.len(), 1);
        let mut slot1 = formatted();
        copy_files(&old, &files, &mut slot1).expect("room");
        assert!(file(&slot1, "SONIC2").is_some());
    }

    #[test]
    fn it_lands_where_there_is_room_not_where_it_was() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "SONIC2", &[199, 198], 0x40);
        let mut slot1 = formatted();
        put(&mut slot1, kind::DATA, "OTHER", &[199, 198, 197], 0x10);
        let files = owed_files(&old, &owed(&[199]));
        copy_files(&old, &files, &mut slot1).expect("room");

        let (e, _, firsts) = file(&slot1, "SONIC2").unwrap();
        assert_eq!(u16_at(&e, FIRST_BLOCK), 196, "below what was there");
        assert_eq!(firsts[..2], [0x40, 0x41]);
        let (_, _, others) = file(&slot1, "OTHER").unwrap();
        assert_eq!(others[..3], [0x10, 0x11, 0x12], "the neighbour untouched");
    }

    #[test]
    fn an_in_place_overwrite_is_copied() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "RACER", &[199, 198, 197], 0x20);
        // The console rewrote the middle block in place and nothing else.
        old.write(198, &[0x99; BYTES_PER_BLOCK]);
        let files = owed_files(&old, &owed(&[198]));
        let mut slot1 = formatted();
        copy_files(&old, &files, &mut slot1).expect("room");
        let (_, len, firsts) = file(&slot1, "RACER").unwrap();
        assert_eq!(len, 3);
        assert_eq!(firsts[..3], [0x20, 0x99, 0x22], "the new bytes");
    }

    /// A delete never reached the card: the queue holds only the FAT and the
    /// directory. No file's chain is in it, so nothing is copied.
    #[test]
    fn a_delete_copies_nothing() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "KEEP", &[199], 0x10);
        let files = owed_files(&old, &owed(&[254, 253]));
        assert!(files.is_empty());
        let mut slot1 = formatted();
        let before = slot1;
        let copied = copy_files(&old, &files, &mut slot1).unwrap();
        assert_eq!(copied, Copied::default());
        assert!(slot1 == before, "not a byte written");
    }

    #[test]
    fn a_file_not_owed_anything_stays_where_it_is() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "OWED", &[199], 0x10);
        put(&mut old, kind::DATA, "SAFE", &[198], 0x20);
        let files = owed_files(&old, &owed(&[199]));
        assert_eq!(files.len(), 1);
        let mut slot1 = formatted();
        copy_files(&old, &files, &mut slot1).unwrap();
        assert!(file(&slot1, "OWED").is_some());
        assert!(file(&slot1, "SAFE").is_none(), "already on its card");
    }

    #[test]
    fn two_files_sharing_a_directory_block_both_go() {
        let mut old = formatted();
        let a = put(&mut old, kind::DATA, "ALPHA", &[199, 198], 0x10);
        let b = put(&mut old, kind::DATA, "BRAVO", &[197], 0x30);
        assert_eq!(entry_at(a).0, entry_at(b).0, "one directory block");
        let files = owed_files(&old, &owed(&[198, 197]));
        assert_eq!(files.len(), 2);

        let mut slot1 = formatted();
        let copied = copy_files(&old, &files, &mut slot1).unwrap();
        assert_eq!((copied.files, copied.blocks), (2, 3));
        assert_eq!(file(&slot1, "ALPHA").unwrap().2[..2], [0x10, 0x11]);
        assert_eq!(file(&slot1, "BRAVO").unwrap().2[..1], [0x30]);
        assert_eq!(free_blocks(&slot1), 197);
    }

    #[test]
    fn slot_1_full_copies_nothing_and_says_so() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "SONIC2", &[199, 198], 0x40);
        let mut slot1 = formatted();
        let all: [u16; 199] = core::array::from_fn(|i| 199 - i as u16);
        put(&mut slot1, kind::DATA, "HOG", &all, 0);
        assert_eq!(free_blocks(&slot1), 1);
        let before = slot1;
        let files = owed_files(&old, &owed(&[199]));
        assert_eq!(copy_files(&old, &files, &mut slot1), Err(CopyError::Full));
        assert!(slot1 == before, "not a byte written");
    }

    /// All or nothing: the first file would fit, the second would not, and the
    /// first is not left behind to clash with its own retry.
    #[test]
    fn a_park_that_cannot_place_every_file_places_none() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "SMALL", &[199], 0x10);
        put(&mut old, kind::DATA, "LARGE", &[198, 197], 0x20);
        let mut slot1 = formatted();
        let all: [u16; 198] = core::array::from_fn(|i| 199 - i as u16);
        put(&mut slot1, kind::DATA, "HOG", &all, 0);
        let before = slot1;
        let files = owed_files(&old, &owed(&[199, 198]));
        assert_eq!(copy_files(&old, &files, &mut slot1), Err(CopyError::Full));
        assert!(slot1 == before);
    }

    #[test]
    fn a_name_already_on_slot_1_is_a_clash_not_an_overwrite() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "SONIC2", &[199], 0x40);
        let mut slot1 = formatted();
        put(&mut slot1, kind::DATA, "SONIC2", &[199], 0x77);
        let before = slot1;
        let files = owed_files(&old, &owed(&[199]));
        assert_eq!(
            copy_files(&old, &files, &mut slot1),
            Err(CopyError::NameTaken)
        );
        assert!(slot1 == before, "the other save is untouched");
    }

    /// What makes a retry idempotent: the same save under the same name is
    /// already parked, not in the way.
    #[test]
    fn the_same_save_already_there_counts_as_copied() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "SONIC2", &[199, 198], 0x40);
        let mut slot1 = formatted();
        put(&mut slot1, kind::DATA, "SONIC2", &[150, 149], 0x40);
        let before = slot1;
        let files = owed_files(&old, &owed(&[199]));
        let copied = copy_files(&old, &files, &mut slot1).unwrap();
        assert_eq!((copied.files, copied.already), (0, 1));
        assert!(slot1 == before);
    }

    #[test]
    fn a_mini_game_goes_to_block_0_and_only_if_there_is_none() {
        let mut old = formatted();
        put(&mut old, kind::GAME, "TETRIS", &[0, 1, 2], 0x50);
        let files = owed_files(&old, &owed(&[1]));

        let mut slot1 = formatted();
        copy_files(&old, &files, &mut slot1).unwrap();
        let (e, len, firsts) = file(&slot1, "TETRIS").unwrap();
        assert_eq!((u16_at(&e, FIRST_BLOCK), len), (0, 3));
        assert_eq!(firsts[..3], [0x50, 0x51, 0x52]);

        let mut has_one = formatted();
        put(&mut has_one, kind::GAME, "CHAO", &[0], 0x60);
        let before = has_one;
        assert_eq!(copy_files(&old, &files, &mut has_one), Err(CopyError::Full));
        assert!(has_one == before);
    }

    /// A FAT that loops must not hang the copy.
    #[test]
    fn a_chain_that_loops_is_bounded() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "LOOP", &[199, 198], 0x10);
        let mut fat = *block(&old, FAT_BLOCK);
        fat_set(&mut fat, 198, 199);
        old.write(FAT_BLOCK, &fat);
        let files = owed_files(&old, &owed(&[198]));
        let mut slot1 = formatted();
        // Whatever it decides, it decides.
        let _ = copy_files(&old, &files, &mut slot1);
    }

    #[test]
    fn check_copy_writes_nothing() {
        let mut old = formatted();
        put(&mut old, kind::DATA, "SONIC2", &[199], 0x40);
        let files = owed_files(&old, &owed(&[199]));
        let mut slot1 = formatted();
        let before = slot1;
        assert_eq!(check_copy(&old, &files, &mut slot1).unwrap().files, 1);
        assert!(slot1 == before);
    }
}
