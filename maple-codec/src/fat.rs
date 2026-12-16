// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Just enough FAT to write a file's data in place without the filesystem
//! library: where the volume's regions are, where a file starts, and which
//! blocks its cluster chain covers.
//!
//! # Why the firmware writes around `embedded-sdmmc`
//!
//! The crate updates the directory entry and the FSInfo sector every time a
//! file written to is closed, and allocates clusters whenever a write reaches
//! past the end. The first console bench (2026-09-30) lost `/PULSAR` from the
//! root and every FAT chain past cluster 608 while the dongle was resetting in
//! the middle of that. So nothing that changes the filesystem happens during
//! play any more: every file is created whole when the card is mounted, and
//! play overwrites its data blocks, found here, with nothing else touched. A
//! reset mid-write can then tear one sector of one file, and nothing else.
//!
//! Everything here reads; nothing here writes a card. Only 512-byte sectors.
//! The one exception is [`make`], which plans the files a mount creates and
//! produces the handful of metadata blocks that make them, in commit order.

pub mod make;

/// Bytes in a block, and the only sector size accepted.
pub const BLOCK: usize = 512;

/// The most runs a file's chain can be split into and still be used. A
/// 128 KiB file in 512-byte clusters, every one somewhere else, is 256.
pub const MAX_RUNS: usize = 256;

/// FAT12 is refused: no card this is for is formatted that way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Fat16,
    Fat32,
}

/// Where a mounted volume keeps things, in absolute block numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    pub kind: Kind,
    /// The partition's first block, where its boot sector is.
    pub partition_lba: u32,
    /// The FSInfo block, on FAT32 when the boot sector names one.
    pub fsinfo_lba: Option<u32>,
    /// The first block of the first FAT.
    pub fat_lba: u32,
    /// Blocks in one FAT.
    pub fat_blocks: u32,
    /// Copies of the FAT, one after another from `fat_lba`.
    pub fats: u32,
    /// The block of cluster 2.
    pub data_lba: u32,
    pub blocks_per_cluster: u32,
    /// Clusters `2..cluster_end` exist.
    pub cluster_end: u32,
    /// The root directory's first cluster; 0 on FAT16, whose root is not in
    /// the data area.
    pub root_cluster: u32,
    /// FAT16's fixed root directory: its first block and how many. Zero
    /// blocks on FAT32.
    pub root_lba: u32,
    pub root_blocks: u32,
}

fn u16_at(b: &[u8], at: usize) -> u32 {
    u32::from(u16::from_le_bytes([b[at], b[at + 1]]))
}

pub(crate) fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

impl Geometry {
    /// From the boot sector of the partition starting at `partition_lba`.
    /// `None` for anything that is not FAT16 or FAT32 on 512-byte sectors, or
    /// whose numbers do not add up.
    #[must_use]
    pub fn parse(boot: &[u8; BLOCK], partition_lba: u32) -> Option<Self> {
        if boot[510] != 0x55 || boot[511] != 0xAA || u16_at(boot, 11) != BLOCK as u32 {
            return None;
        }
        let blocks_per_cluster = u32::from(boot[13]);
        if !blocks_per_cluster.is_power_of_two() {
            return None;
        }
        let reserved = u16_at(boot, 14);
        let fats = u32::from(boot[16]);
        let root_entries = u16_at(boot, 17);
        let total = match u16_at(boot, 19) {
            0 => u32_at(boot, 32),
            n => n,
        };
        let fat_blocks = match u16_at(boot, 22) {
            0 => u32_at(boot, 36),
            n => n,
        };
        if reserved == 0 || fats == 0 || fat_blocks == 0 {
            return None;
        }
        let root_blocks = (root_entries * 32).div_ceil(BLOCK as u32);
        let meta = reserved
            .checked_add(fats.checked_mul(fat_blocks)?)?
            .checked_add(root_blocks)?;
        let clusters = total.checked_sub(meta)? / blocks_per_cluster;
        // The FAT specification's own rule: the count alone says which it is.
        let kind = if clusters < 4085 {
            return None;
        } else if clusters < 65525 {
            Kind::Fat16
        } else {
            Kind::Fat32
        };
        // The FAT has to have an entry for every cluster, or a chain could
        // point past it.
        let entry = if kind == Kind::Fat32 { 4 } else { 2 };
        if u64::from(fat_blocks) * BLOCK as u64 / entry < u64::from(clusters) + 2 {
            return None;
        }
        let fsinfo = u16_at(boot, 48);
        let fat_lba = partition_lba.checked_add(reserved)?;
        Some(Self {
            kind,
            partition_lba,
            fsinfo_lba: match kind {
                Kind::Fat32 if fsinfo != 0 && fsinfo < reserved => {
                    Some(partition_lba.checked_add(fsinfo)?)
                }
                _ => None,
            },
            fat_lba,
            fat_blocks,
            fats,
            data_lba: partition_lba.checked_add(meta)?,
            blocks_per_cluster,
            cluster_end: clusters + 2,
            root_cluster: if kind == Kind::Fat32 {
                u32_at(boot, 44)
            } else {
                0
            },
            root_lba: fat_lba.checked_add(fats * fat_blocks)?,
            root_blocks: if kind == Kind::Fat32 { 0 } else { root_blocks },
        })
    }

    #[must_use]
    pub const fn cluster_bytes(&self) -> u32 {
        self.blocks_per_cluster * BLOCK as u32
    }

    /// The block holding `cluster`'s FAT entry, and the entry's byte offset in
    /// it. First FAT only: the crate reads that one.
    #[must_use]
    pub const fn entry_location(&self, cluster: u32) -> (u32, usize) {
        let at = match self.kind {
            Kind::Fat16 => cluster * 2,
            Kind::Fat32 => cluster * 4,
        };
        (
            self.fat_lba + at / BLOCK as u32,
            (at % BLOCK as u32) as usize,
        )
    }

    /// Where the second FAT keeps the same entries as first-FAT block `lba`,
    /// if there is a second FAT. The two should always agree; on the bench
    /// card that a reset damaged (2026-10-01) the first had gone back to a
    /// freshly formatted table while the second still held every chain, and a
    /// mount that trusts a disagreeing FAT builds on a card that is lying.
    #[must_use]
    pub fn mirror(&self, lba: u32) -> Option<u32> {
        let first = self.fat_lba..self.fat_lba + self.fat_blocks;
        (self.fats >= 2 && first.contains(&lba)).then(|| lba + self.fat_blocks)
    }

    /// The blocks a card's canary hashes: the MBR, boot sector, FSInfo,
    /// backup boot sector, the first block of each FAT, the root's, and the
    /// first block of each of `dirs`' other two directories (ours and
    /// Pico2Maple's, 0 for one the card does not have). The banks may be in
    /// either, so a PC editing one in place changes a block read here.
    #[must_use]
    pub fn canary_blocks(&self, dirs: [u32; 3]) -> [Option<u32>; 9] {
        let root = if self.kind == Kind::Fat32 {
            self.cluster_lba(self.root_cluster)
        } else {
            self.root_lba
        };
        let dir = |c: u32| (c != 0).then(|| self.cluster_lba(c));
        [
            Some(0),
            Some(self.partition_lba),
            self.fsinfo_lba,
            Some(self.partition_lba + 6),
            Some(self.fat_lba),
            (self.fats >= 2).then(|| self.fat_lba + self.fat_blocks),
            Some(root),
            dir(dirs[1]),
            dir(dirs[2]),
        ]
    }

    /// The first block of `cluster`, which must be a data cluster.
    #[must_use]
    pub const fn cluster_lba(&self, cluster: u32) -> u32 {
        self.data_lba + (cluster - 2) * self.blocks_per_cluster
    }

    /// Where the chain goes after the entry `raw` (read at
    /// [`Self::entry_location`]).
    #[must_use]
    pub fn next(&self, raw: u32) -> Link {
        let (v, end, bad) = match self.kind {
            Kind::Fat16 => (raw & 0xFFFF, 0xFFF8, 0xFFF7),
            Kind::Fat32 => (raw & 0x0FFF_FFFF, 0x0FFF_FFF8, 0x0FFF_FFF7),
        };
        if v >= end {
            Link::End
        } else if v == bad || v < 2 || v >= self.cluster_end {
            // Free, reserved, bad, or off the end: a chain through any of
            // them is a FAT that cannot be trusted with a write.
            Link::Broken
        } else {
            Link::Next(v)
        }
    }

    /// Read a FAT entry's value out of the block holding it.
    #[must_use]
    pub fn entry(&self, block: &[u8; BLOCK], offset: usize) -> u32 {
        match self.kind {
            Kind::Fat16 => u16_at(block, offset),
            Kind::Fat32 => u32_at(block, offset),
        }
    }
}

/// One step along a chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    Next(u32),
    End,
    Broken,
}

/// The start cluster and size in a raw 32-byte directory entry.
#[must_use]
pub fn dir_entry(entry: &[u8]) -> Option<(u32, u32)> {
    if entry.len() < 32 || entry[0] == 0 || entry[0] == 0xE5 || entry[11] == 0x0F {
        return None;
    }
    let cluster = (u16_at(entry, 20) << 16) | u16_at(entry, 26);
    Some((cluster, u32_at(entry, 28)))
}

/// Why a file's blocks could not be worked out. Either way nothing is written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChainError {
    /// The chain ended before the file's size, or the file has no cluster.
    Short,
    /// A link that is free, bad, out of range, or loops.
    Broken,
    /// More than [`MAX_RUNS`] pieces.
    Fragmented,
    /// A FAT block could not be read.
    Read,
}

/// A file's data as runs of consecutive blocks, in file order, covering at
/// least its size.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Extents {
    /// `(first block, blocks)`.
    runs: [(u32, u32); MAX_RUNS],
    len: usize,
}

impl Extents {
    pub const EMPTY: Self = Self {
        runs: [(0, 0); MAX_RUNS],
        len: 0,
    };

    /// Walk the chain from `start` far enough to cover `size` bytes.
    /// `read` fetches one FAT block; consecutive entries in the same block
    /// cost one read.
    pub fn resolve(
        &mut self,
        geo: &Geometry,
        start: u32,
        size: u32,
        mut read: impl FnMut(u32, &mut [u8; BLOCK]) -> bool,
    ) -> Result<(), ChainError> {
        self.len = 0;
        let need = size.div_ceil(geo.cluster_bytes());
        if need == 0 {
            return Ok(());
        }
        let mut cluster = match geo.next(start) {
            Link::Next(c) => c,
            _ => return Err(ChainError::Short),
        };
        let mut block = [0u8; BLOCK];
        let mut cached = None;
        for i in 0..need {
            self.push(geo, cluster)?;
            // Every cluster's own entry is read, the last one's too: a chain
            // into a cluster the FAT calls free is a FAT that has lost track,
            // and the next file made could be given that cluster.
            let (lba, offset) = geo.entry_location(cluster);
            if cached != Some(lba) {
                if !read(lba, &mut block) {
                    return Err(ChainError::Read);
                }
                cached = Some(lba);
            }
            let link = geo.next(geo.entry(&block, offset));
            if i + 1 == need {
                // A file whose chain runs on past its size is still whole.
                return match link {
                    Link::Broken => Err(ChainError::Broken),
                    Link::Next(_) | Link::End => Ok(()),
                };
            }
            cluster = match link {
                Link::Next(c) => c,
                Link::End => return Err(ChainError::Short),
                Link::Broken => return Err(ChainError::Broken),
            };
            // A chain longer than the volume loops; this one is only as long
            // as `need`, so a loop shows as a cluster already in it.
            if self.holds_cluster(geo, cluster) {
                return Err(ChainError::Broken);
            }
        }
        Ok(())
    }

    fn push(&mut self, geo: &Geometry, cluster: u32) -> Result<(), ChainError> {
        let lba = geo.cluster_lba(cluster);
        if let Some(last) = self.len.checked_sub(1) {
            let (first, blocks) = self.runs[last];
            if first + blocks == lba {
                self.runs[last].1 += geo.blocks_per_cluster;
                return Ok(());
            }
        }
        if self.len == MAX_RUNS {
            return Err(ChainError::Fragmented);
        }
        self.runs[self.len] = (lba, geo.blocks_per_cluster);
        self.len += 1;
        Ok(())
    }

    /// Whether the chain runs through `cluster`: a file sharing a cluster with
    /// a directory is a FAT that has gone wrong, and a write there would
    /// destroy the directory.
    #[must_use]
    pub fn holds_cluster(&self, geo: &Geometry, cluster: u32) -> bool {
        if !(2..geo.cluster_end).contains(&cluster) {
            return false;
        }
        let lba = geo.cluster_lba(cluster);
        self.runs[..self.len]
            .iter()
            .any(|&(first, blocks)| (first..first + blocks).contains(&lba))
    }

    /// Whether card block `lba` is one of the file's.
    #[must_use]
    pub fn holds_block(&self, lba: u32) -> bool {
        self.runs[..self.len]
            .iter()
            .any(|&(first, blocks)| (first..first + blocks).contains(&lba))
    }

    /// The blocks holding file block `index` onward: the block number, and how
    /// many follow it on the card without a gap, at most `max`.
    #[must_use]
    pub fn at(&self, index: u32, max: u32) -> Option<(u32, u32)> {
        let mut skip = index;
        for &(first, blocks) in &self.runs[..self.len] {
            if skip < blocks {
                return Some((first + skip, (blocks - skip).min(max)));
            }
            skip -= blocks;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec;
    use std::vec::Vec;

    use super::*;

    /// A FAT32 boot sector: 8 blocks per cluster, 32 reserved, two FATs of
    /// 7664 blocks — the geometry of the card from the 2026-09-30 bench.
    fn fat32_boot() -> [u8; BLOCK] {
        let mut b = [0u8; BLOCK];
        b[11..13].copy_from_slice(&512u16.to_le_bytes());
        b[13] = 8;
        b[14..16].copy_from_slice(&32u16.to_le_bytes());
        b[16] = 2;
        b[32..36].copy_from_slice(&7_856_128u32.to_le_bytes());
        b[36..40].copy_from_slice(&7664u32.to_le_bytes());
        b[44..48].copy_from_slice(&2u32.to_le_bytes());
        b[510] = 0x55;
        b[511] = 0xAA;
        b
    }

    #[test]
    fn the_bench_cards_geometry() {
        let g = Geometry::parse(&fat32_boot(), 8192).unwrap();
        assert_eq!(g.kind, Kind::Fat32);
        assert_eq!(g.fat_lba, 8192 + 32);
        assert_eq!(g.data_lba, 8192 + 32 + 2 * 7664);
        assert_eq!(g.root_cluster, 2);
        // From the image: cluster 483 at byte 0xd61000, 1264 at 0x106e000.
        assert_eq!(u64::from(g.cluster_lba(483)) * 512, 0xd6_1000);
        assert_eq!(u64::from(g.cluster_lba(1264)) * 512, 0x106_e000);
        assert_eq!(g.entry_location(1264), (8192 + 32 + 9, 448));
        assert_eq!(g.fats, 2);
        assert_eq!(g.mirror(8192 + 32 + 9), Some(8192 + 32 + 7664 + 9));
        // Not a first-FAT block: the second FAT itself, the data area.
        assert_eq!(g.mirror(8192 + 32 + 7664), None);
        assert_eq!(g.mirror(g.data_lba), None);
        let mut one = fat32_boot();
        one[16] = 1;
        // The same clusters with one FAT fewer: not refused, it just has
        // nothing to compare against.
        one[32..36].copy_from_slice(&(7_856_128u32 - 7664).to_le_bytes());
        let g1 = Geometry::parse(&one, 8192).unwrap();
        assert_eq!(g1.mirror(8192 + 32), None);
    }

    #[test]
    fn the_canary_reads_every_directory_the_banks_can_be_in() {
        let g = Geometry::parse(&fat32_boot(), 8192).unwrap();
        let blocks = |dirs| {
            g.canary_blocks(dirs)
                .into_iter()
                .flatten()
                .collect::<Vec<_>>()
        };
        // The root, `/PULSAR/` and `/pico2maple/`: a PC editing a
        // Pico2Maple bank in place changes only the last one's entry.
        let all = blocks([2, 483, 1264]);
        assert!(all.contains(&g.cluster_lba(2)));
        assert!(all.contains(&g.cluster_lba(483)));
        assert!(all.contains(&g.cluster_lba(1264)));
        // A directory the card does not have is not read.
        let ours_only = blocks([2, 483, 0]);
        assert_eq!(ours_only.len(), all.len() - 1);
        assert!(!ours_only.contains(&g.cluster_lba(1264)));
        let theirs_only = blocks([2, 0, 1264]);
        assert!(theirs_only.contains(&g.cluster_lba(1264)));
        assert!(!theirs_only.contains(&g.cluster_lba(483)));
        // The metadata a PC's mount touches is always read.
        for lba in [0, 8192, 8192 + 6, 8192 + 32, 8192 + 32 + 7664] {
            assert!(all.contains(&lba), "{lba}");
        }
    }

    #[test]
    fn fat16_is_told_from_fat32_by_its_cluster_count() {
        let mut b = [0u8; BLOCK];
        b[11..13].copy_from_slice(&512u16.to_le_bytes());
        b[13] = 4;
        b[14..16].copy_from_slice(&1u16.to_le_bytes());
        b[16] = 2;
        b[17..19].copy_from_slice(&512u16.to_le_bytes());
        b[32..36].copy_from_slice(&200_000u32.to_le_bytes());
        b[22..24].copy_from_slice(&200u16.to_le_bytes());
        b[510] = 0x55;
        b[511] = 0xAA;
        let g = Geometry::parse(&b, 0).unwrap();
        assert_eq!(g.kind, Kind::Fat16);
        // Reserved, two FATs, then 32 blocks of root directory.
        assert_eq!(g.data_lba, 1 + 400 + 32);
        assert_eq!(g.root_cluster, 0);
        assert_eq!(g.entry_location(300), (1 + 600 / 512, 600 % 512));
    }

    #[test]
    fn a_boot_sector_that_does_not_add_up_is_refused() {
        let mut b = fat32_boot();
        b[510] = 0;
        assert_eq!(Geometry::parse(&b, 0), None);
        let mut b = fat32_boot();
        b[11..13].copy_from_slice(&4096u16.to_le_bytes());
        assert_eq!(Geometry::parse(&b, 0), None);
        let mut b = fat32_boot();
        b[13] = 3;
        assert_eq!(Geometry::parse(&b, 0), None);
        // A FAT too small for the clusters.
        let mut b = fat32_boot();
        b[36..40].copy_from_slice(&100u32.to_le_bytes());
        assert_eq!(Geometry::parse(&b, 0), None);
    }

    #[test]
    fn a_directory_entry_gives_its_cluster_and_size() {
        // `HELD00.BIN` as the bench card's `/PULSAR` held it.
        let mut e = [0u8; 32];
        e[..11].copy_from_slice(b"HELD00  BIN");
        e[11] = 0x20;
        e[26..28].copy_from_slice(&0x04F0u16.to_le_bytes());
        e[28..32].copy_from_slice(&131_072u32.to_le_bytes());
        assert_eq!(dir_entry(&e), Some((1264, 131_072)));
        e[20..22].copy_from_slice(&1u16.to_le_bytes());
        assert_eq!(dir_entry(&e), Some((0x1_04F0, 131_072)));
        e[0] = 0xE5;
        assert_eq!(dir_entry(&e), None);
        e[0] = 0;
        assert_eq!(dir_entry(&e), None);
    }

    /// A FAT32 table in memory, one entry per cluster, read a block at a time.
    struct Fat {
        geo: Geometry,
        entries: Vec<u32>,
        reads: usize,
    }

    impl Fat {
        fn new() -> Self {
            let geo = Geometry::parse(&fat32_boot(), 0).unwrap();
            Self {
                geo,
                entries: vec![0; 4096],
                reads: 0,
            }
        }

        fn chain(&mut self, clusters: &[u32]) {
            for w in clusters.windows(2) {
                self.entries[w[0] as usize] = w[1];
            }
            self.entries[*clusters.last().unwrap() as usize] = 0x0FFF_FFFF;
        }

        fn resolve(&mut self, start: u32, size: u32) -> (Result<(), ChainError>, Extents) {
            let mut x = Extents::EMPTY;
            let geo = self.geo;
            let fat_lba = geo.fat_lba;
            let entries = &self.entries;
            let reads = &mut self.reads;
            let r = x.resolve(&geo, start, size, |lba, out| {
                *reads += 1;
                let first = (lba - fat_lba) as usize * 128;
                for (i, chunk) in out.chunks_mut(4).enumerate() {
                    let v = entries.get(first + i).copied().unwrap_or(0);
                    chunk.copy_from_slice(&v.to_le_bytes());
                }
                true
            });
            (r, x)
        }
    }

    #[test]
    fn a_contiguous_file_is_one_run_and_one_fat_read() {
        let mut fat = Fat::new();
        let clusters: Vec<u32> = (1264..1296).collect();
        fat.chain(&clusters);
        let (r, x) = fat.resolve(1264, 131_072);
        assert_eq!(r, Ok(()));
        let first = fat.geo.cluster_lba(1264);
        assert_eq!(x.at(0, 8), Some((first, 8)));
        assert_eq!(x.at(255, 8), Some((first + 255, 1)));
        assert_eq!(x.at(256, 8), None);
        // 1264..1279 are in one FAT block and 1280..1295 in the next.
        assert_eq!(fat.reads, 2);
        assert!(x.holds_cluster(&fat.geo, 1295));
        assert!(!x.holds_cluster(&fat.geo, 1296));
        assert!(!x.holds_cluster(&fat.geo, 0));
    }

    #[test]
    fn a_fragmented_file_maps_each_block_where_it_is() {
        let mut fat = Fat::new();
        // Two clusters here, one far away, then back.
        fat.chain(&[100, 101, 900, 102]);
        let (r, x) = fat.resolve(100, 4 * 4096);
        assert_eq!(r, Ok(()));
        let g = fat.geo;
        assert_eq!(x.at(0, 64), Some((g.cluster_lba(100), 16)));
        assert_eq!(x.at(15, 8), Some((g.cluster_lba(101) + 7, 1)));
        assert_eq!(x.at(16, 8), Some((g.cluster_lba(900), 8)));
        assert_eq!(x.at(20, 8), Some((g.cluster_lba(900) + 4, 4)));
        assert_eq!(x.at(24, 8), Some((g.cluster_lba(102), 8)));
        assert!(x.holds_cluster(&g, 900) && !x.holds_cluster(&g, 103));
    }

    #[test]
    fn a_chain_that_is_short_or_broken_is_never_written() {
        let mut fat = Fat::new();
        fat.chain(&[10, 11]);
        assert_eq!(fat.resolve(10, 3 * 4096).0, Err(ChainError::Short));
        // A file with no cluster at all.
        assert_eq!(fat.resolve(0, 4096).0, Err(ChainError::Short));
        // A link to a free cluster: what the bench card's FAT did to HELD00.
        fat.entries[11] = 12;
        assert_eq!(fat.resolve(10, 3 * 4096).0, Err(ChainError::Broken));
        fat.entries[12] = 0;
        fat.entries[11] = 0;
        assert_eq!(fat.resolve(10, 2 * 4096).0, Err(ChainError::Broken));
        // A loop.
        fat.chain(&[20, 21]);
        fat.entries[21] = 20;
        assert_eq!(fat.resolve(20, 4 * 4096).0, Err(ChainError::Broken));
        // Off the end of the volume.
        fat.entries[30] = 0x0FFF_FFF0;
        assert_eq!(fat.resolve(30, 2 * 4096).0, Err(ChainError::Broken));
    }

    #[test]
    fn an_empty_file_has_no_blocks() {
        let mut fat = Fat::new();
        let (r, x) = fat.resolve(0, 0);
        assert_eq!(r, Ok(()));
        assert_eq!(x.at(0, 1), None);
    }

    #[test]
    fn too_many_pieces_is_refused_not_truncated() {
        let mut fat = Fat::new();
        // Every other cluster: never adjacent, so every one is a run.
        let clusters: Vec<u32> = (0..(MAX_RUNS as u32 + 1)).map(|i| 100 + 2 * i).collect();
        fat.chain(&clusters);
        let size = clusters.len() as u32 * 4096;
        assert_eq!(fat.resolve(100, size).0, Err(ChainError::Fragmented));
        assert_eq!(fat.resolve(100, size - 4096).0, Ok(()));
    }
}
