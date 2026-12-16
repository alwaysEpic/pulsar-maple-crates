// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The files a mount makes: planned first, reading only, then written as the
//! fewest metadata blocks possible, in an order a power cut cannot break.
//!
//! # Why not the filesystem library
//!
//! `embedded-sdmmc` makes a file one cluster at a time: every cluster is a
//! read-modify-write of a FAT block, twice (both FATs), and every close rewrites
//! the directory entry and FSInfo. Fifteen 128 KiB files are some two thousand
//! writes to the same twenty blocks in half a minute. The scratch-card bench
//! (2026-10-01) watched a card drop exactly those writes, minutes old, across
//! a power cycle, while the file data around them stayed. A cheap card keeps a
//! small log for its FAT area and merges it when it likes; a storm of rewrites
//! there is the worst thing a host can do to it.
//!
//! So a [`Plan`] chooses every cluster and directory entry first, and then
//! [`Plan::writes`] produces each touched block once: the FAT blocks (each in
//! both FATs), a new directory's cluster, FSInfo, and last the directory
//! entries that make the files visible, which is the commit. A cut before the
//! entries leaves clusters marked used that nothing names, which any checker
//! frees; a cut after them changes nothing. [`Plan::verify`] then reads it all
//! back, once the card has had its settle time.
//!
//! Files are placed as one run of clusters each, so a chain spans as few FAT
//! blocks as it can and play's reads are sequential. A card with no free run
//! long enough is refused as full.
//!
//! Every file and directory is dated 1999-09-09, what a VMU with a flat
//! battery claims, since there is no clock.

use super::{u32_at, Geometry, Kind, Link, BLOCK};

/// The most files one plan makes: ten banks and a few held copies, with room.
pub const MAX_FILES: usize = 16;
/// An 8.3 name as a directory stores it: eight then three, space padded,
/// upper case.
pub type ShortName = [u8; 11];
/// 1999-09-09 in FAT's date format.
const STAMP_DATE: u16 = ((1999 - 1980) << 9) | (9 << 5) | 9;
const ATTR_DIRECTORY: u8 = 0x10;
const ATTR_ARCHIVE: u8 = 0x20;
const ENTRY: usize = 32;
/// Clusters a directory chain is followed through for a free entry: a store's
/// directory is one cluster, Pico2Maple's a few.
const MAX_DIR_CLUSTERS: u32 = 64;

/// Why a plan could not be made, written or confirmed. Nothing is written
/// after any of these but [`MakeError::Io`] mid-write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeError {
    /// A block could not be read or written.
    Io,
    /// The two FATs disagree: a card that cannot be trusted with a write.
    Disagree,
    /// No free run of clusters long enough.
    Full,
    /// No free directory entry, or the new directory would not hold them all.
    NoSlot,
    /// More than [`MAX_FILES`] files, a second new directory, or a file put in
    /// a new directory the plan does not have.
    TooMany,
    /// A directory chain that is broken, loops, or runs too long.
    Broken,
    /// What was read back is not what was written.
    Mismatch,
    /// [`Dir::Cluster`] naming the root's cluster. The root is [`Dir::Root`];
    /// a caller that reaches it by cluster has read a missing directory as
    /// the root, which put a fresh card's banks there (2026-10-02 bench).
    RootCluster,
}

/// Where a file goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dir {
    /// The volume's root.
    Root,
    /// An existing directory, by its first cluster.
    Cluster(u32),
    /// The directory this plan makes ([`Plan::new_dir`]).
    New,
}

/// How a PC lists a file's 8.3 name. The name is stored upper case either way
/// and FAT matches it without regard to case, so this changes only the listing:
/// Windows NT's two bits in byte 12 say "show the name, the extension, in lower
/// case", which Linux and macOS honour too.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Case {
    Upper,
    Lower,
}

impl Case {
    /// Set this case's bits in a directory entry made by [`entry_bytes`].
    pub fn apply(self, entry: &mut [u8; ENTRY]) {
        entry[12] = match self {
            Case::Upper => 0,
            Case::Lower => NT_LOWER_NAME | NT_LOWER_EXT,
        };
    }
}

const NT_LOWER_NAME: u8 = 0x08;
const NT_LOWER_EXT: u8 = 0x10;

/// A directory entry's place: in the new directory's cluster, or at a byte
/// offset in a block of an existing one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum At {
    InNew(usize),
    Block(u32, usize),
}

#[derive(Clone, Copy)]
struct Placed {
    name: ShortName,
    case: Case,
    size: u32,
    first: u32,
    clusters: u32,
    at: At,
}

impl Placed {
    fn entry(&self) -> [u8; ENTRY] {
        let mut e = entry_bytes(self.name, ATTR_ARCHIVE, self.first, self.size);
        self.case.apply(&mut e);
        e
    }
}

#[derive(Clone, Copy)]
struct NewDir {
    name: ShortName,
    cluster: u32,
    at: (u32, usize),
}

/// Reads one block: `true` on success.
pub trait Read: FnMut(u32, &mut [u8; BLOCK]) -> bool {}
impl<F: FnMut(u32, &mut [u8; BLOCK]) -> bool> Read for F {}

/// Writes one block: `true` on success.
pub trait Write: FnMut(u32, &[u8; BLOCK]) -> bool {}
impl<F: FnMut(u32, &[u8; BLOCK]) -> bool> Write for F {}

/// Files to make on a mounted volume, every cluster and entry chosen.
pub struct Plan {
    geo: Geometry,
    files: [Option<Placed>; MAX_FILES],
    new_dir: Option<NewDir>,
    /// Where the next free-run search starts: FSInfo's hint, then past the
    /// last run placed.
    cursor: u32,
    /// FSInfo's free count as read, when it was one.
    fsinfo_free: Option<u32>,
}

impl Plan {
    /// An empty plan for the volume `geo`. Reads FSInfo for its hints.
    pub fn new(geo: &Geometry, read: &mut impl Read) -> Result<Self, MakeError> {
        let mut cursor = 2;
        let mut fsinfo_free = None;
        if let Some(lba) = geo.fsinfo_lba {
            let mut b = [0u8; BLOCK];
            if !read(lba, &mut b) {
                return Err(MakeError::Io);
            }
            if fsinfo_valid(&b) {
                let free = u32_at(&b, 488);
                let next = u32_at(&b, 492);
                if free != 0xFFFF_FFFF && free + 2 <= geo.cluster_end {
                    fsinfo_free = Some(free);
                }
                if (2..geo.cluster_end).contains(&next) {
                    cursor = next;
                }
            }
        }
        Ok(Self {
            geo: *geo,
            files: [None; MAX_FILES],
            new_dir: None,
            cursor,
            fsinfo_free,
        })
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.files.iter().all(Option::is_none) && self.new_dir.is_none()
    }

    /// The directory this plan makes, if it makes one.
    #[must_use]
    pub fn new_dir_cluster(&self) -> Option<u32> {
        self.new_dir.map(|d| d.cluster)
    }

    /// Make directory `name` in the root. Once per plan.
    pub fn new_dir(&mut self, name: ShortName, read: &mut impl Read) -> Result<(), MakeError> {
        if self.new_dir.is_some() {
            return Err(MakeError::TooMany);
        }
        let mut slot = [(0, 0)];
        self.find_slots(Dir::Root, &mut slot, read)?;
        let cluster = self.find_run(1, read)?;
        self.new_dir = Some(NewDir {
            name,
            cluster,
            at: slot[0],
        });
        Ok(())
    }

    /// Make file `name` of `size` bytes in `dir`, as one run of clusters.
    pub fn file(
        &mut self,
        name: ShortName,
        size: u32,
        dir: Dir,
        read: &mut impl Read,
    ) -> Result<(), MakeError> {
        self.file_as(name, Case::Upper, size, dir, read)
    }

    /// [`Plan::file`], listed in `case`.
    pub fn file_as(
        &mut self,
        name: ShortName,
        case: Case,
        size: u32,
        dir: Dir,
        read: &mut impl Read,
    ) -> Result<(), MakeError> {
        let Some(free) = self.files.iter().position(Option::is_none) else {
            return Err(MakeError::TooMany);
        };
        let at = match dir {
            Dir::New => {
                let d = self.new_dir.ok_or(MakeError::TooMany)?;
                let used = self
                    .files
                    .iter()
                    .flatten()
                    .filter(|f| matches!(f.at, At::InNew(_)))
                    .count();
                // `.` and `..` take the first two entries.
                let capacity = self.geo.cluster_bytes() as usize / ENTRY - 2;
                if used >= capacity {
                    return Err(MakeError::NoSlot);
                }
                let _ = d;
                At::InNew(used)
            }
            Dir::Root | Dir::Cluster(_) => {
                let mut slot = [(0, 0)];
                self.find_slots(dir, &mut slot, read)?;
                At::Block(slot[0].0, slot[0].1)
            }
        };
        let clusters = size.div_ceil(self.geo.cluster_bytes()).max(1);
        let first = self.find_run(clusters, read)?;
        self.files[free] = Some(Placed {
            name,
            case,
            size,
            first,
            clusters,
            at,
        });
        Ok(())
    }

    /// Every file's data blocks, `(first block, blocks)`, for the caller to
    /// fill before the metadata goes on: a file is then whole the moment it
    /// becomes visible.
    pub fn data_runs(&self) -> impl Iterator<Item = (u32, u32)> + '_ {
        self.files.iter().flatten().map(|f| {
            (
                self.geo.cluster_lba(f.first),
                f.clusters * self.geo.blocks_per_cluster,
            )
        })
    }

    /// Whether `lba` is a block this plan writes: the FAT, the new directory's
    /// cluster, FSInfo, or a block holding an entry it fills. A guard for the
    /// write path, which must refuse everything else.
    #[must_use]
    pub fn permits(&self, lba: u32) -> bool {
        let g = &self.geo;
        if (g.fat_lba..g.fat_lba + g.fats * g.fat_blocks).contains(&lba) {
            return true;
        }
        if g.fsinfo_lba == Some(lba) {
            return true;
        }
        if let Some(d) = self.new_dir {
            let first = g.cluster_lba(d.cluster);
            if (first..first + g.blocks_per_cluster).contains(&lba) || d.at.0 == lba {
                return true;
            }
        }
        self.files
            .iter()
            .flatten()
            .any(|f| matches!(f.at, At::Block(b, _) if b == lba))
    }

    /// Write the plan: each touched block once, in commit order. `write`
    /// returns `false` to stop, which leaves clusters marked used that nothing
    /// names, and no file half made.
    pub fn writes(&self, read: &mut impl Read, write: &mut impl Write) -> Result<(), MakeError> {
        let g = &self.geo;
        // The FAT: both copies of each block, read as a pair that must agree.
        for lba in self.fat_blocks_touched() {
            let mut b = [0u8; BLOCK];
            self.read_fat_pair(lba, &mut b, read)?;
            self.apply_fat(lba, &mut b);
            for copy in 0..g.fats {
                if !write(lba + copy * g.fat_blocks, &b) {
                    return Err(MakeError::Io);
                }
            }
        }
        // The new directory's cluster: its entries, then zeros.
        if let Some(d) = self.new_dir {
            let first = g.cluster_lba(d.cluster);
            for i in 0..g.blocks_per_cluster {
                let mut b = [0u8; BLOCK];
                self.new_dir_block(i as usize, &mut b);
                if !write(first + i, &b) {
                    return Err(MakeError::Io);
                }
            }
        }
        // FSInfo's hints: advisory, and what a PC's checker compares.
        if let Some(lba) = g.fsinfo_lba {
            let mut b = [0u8; BLOCK];
            if !read(lba, &mut b) {
                return Err(MakeError::Io);
            }
            if fsinfo_valid(&b) {
                self.apply_fsinfo(&mut b);
                if !write(lba, &b) {
                    return Err(MakeError::Io);
                }
            }
        }
        // The entries, last: each block holding any once.
        let mut done: [Option<u32>; MAX_FILES + 1] = [None; MAX_FILES + 1];
        let mut n = 0;
        for lba in self.entry_blocks() {
            if done[..n].contains(&Some(lba)) {
                continue;
            }
            done[n] = Some(lba);
            n += 1;
            let mut b = [0u8; BLOCK];
            if !read(lba, &mut b) {
                return Err(MakeError::Io);
            }
            self.apply_entries(lba, &mut b);
            if !write(lba, &b) {
                return Err(MakeError::Io);
            }
        }
        Ok(())
    }

    /// Read back everything [`Plan::writes`] wrote and compare: both FATs
    /// hold every planned link and agree with each other, the new directory
    /// reads as built, FSInfo carries the hints, every entry is in place.
    pub fn verify(&self, read: &mut impl Read) -> Result<(), MakeError> {
        let g = &self.geo;
        for lba in self.fat_blocks_touched() {
            let mut first = [0u8; BLOCK];
            if !read(lba, &mut first) {
                return Err(MakeError::Io);
            }
            for copy in 1..g.fats {
                let mut b = [0u8; BLOCK];
                if !read(lba + copy * g.fat_blocks, &mut b) {
                    return Err(MakeError::Io);
                }
                if b != first {
                    return Err(MakeError::Disagree);
                }
            }
            let mut expected = first;
            self.apply_fat(lba, &mut expected);
            if expected != first {
                return Err(MakeError::Mismatch);
            }
        }
        if let Some(d) = self.new_dir {
            let first = g.cluster_lba(d.cluster);
            for i in 0..g.blocks_per_cluster {
                let mut b = [0u8; BLOCK];
                if !read(first + i, &mut b) {
                    return Err(MakeError::Io);
                }
                let mut expected = [0u8; BLOCK];
                self.new_dir_block(i as usize, &mut expected);
                if b != expected {
                    return Err(MakeError::Mismatch);
                }
            }
        }
        if let Some(lba) = g.fsinfo_lba {
            let mut b = [0u8; BLOCK];
            if !read(lba, &mut b) {
                return Err(MakeError::Io);
            }
            if fsinfo_valid(&b) {
                let mut expected = b;
                self.apply_fsinfo(&mut expected);
                if b != expected {
                    return Err(MakeError::Mismatch);
                }
            }
        }
        for lba in self.entry_blocks() {
            let mut b = [0u8; BLOCK];
            if !read(lba, &mut b) {
                return Err(MakeError::Io);
            }
            let mut expected = b;
            self.apply_entries(lba, &mut expected);
            if b != expected {
                return Err(MakeError::Mismatch);
            }
        }
        Ok(())
    }

    // ------------------------------------------------------------ choosing --

    /// Whether the plan has already taken cluster `c`.
    fn taken(&self, c: u32) -> bool {
        self.new_dir.is_some_and(|d| d.cluster == c)
            || self
                .files
                .iter()
                .flatten()
                .any(|f| (f.first..f.first + f.clusters).contains(&c))
    }

    /// The first cluster of a free run `need` long, in both FATs, from the
    /// cursor on and then from the start.
    fn find_run(&mut self, need: u32, read: &mut impl Read) -> Result<u32, MakeError> {
        let g = self.geo;
        let per_block = (BLOCK / g.entry_size()) as u32;
        let from = self.cursor.clamp(2, g.cluster_end);
        // Two passes: from the hint to the end, then from the start to the hint.
        for (lo, hi) in [(from, g.cluster_end), (2, from)] {
            let mut c = lo;
            let mut start = c;
            let mut len = 0;
            while c < hi {
                let (lba, _) = g.entry_location(c);
                let mut b = [0u8; BLOCK];
                self.read_fat_pair(lba, &mut b, read)?;
                let block_first = (lba - g.fat_lba) * per_block;
                let block_end = (block_first + per_block).min(hi);
                while c < block_end {
                    let offset = ((c - block_first) as usize) * g.entry_size();
                    let free = g.entry_value(&b, offset) == 0 && !self.taken(c);
                    if free {
                        if len == 0 {
                            start = c;
                        }
                        len += 1;
                        if len == need {
                            self.cursor = start + need;
                            return Ok(start);
                        }
                    } else {
                        len = 0;
                    }
                    c += 1;
                }
            }
        }
        Err(MakeError::Full)
    }

    /// Free entries in `dir`, one per element of `out`, skipping any this
    /// plan has taken. An entry that is unused (`0x00`) or deleted (`0xE5`).
    fn find_slots(
        &self,
        dir: Dir,
        out: &mut [(u32, usize)],
        read: &mut impl Read,
    ) -> Result<(), MakeError> {
        let g = self.geo;
        let mut found = 0;
        match dir {
            Dir::Root if g.kind == Kind::Fat16 => {
                for lba in g.root_lba..g.root_lba + g.root_blocks {
                    self.look(lba, out, &mut found, read)?;
                    if found == out.len() {
                        return Ok(());
                    }
                }
            }
            Dir::New => return Err(MakeError::TooMany),
            // FAT16's root has no cluster: its 0 is no directory, `Broken`.
            Dir::Cluster(c) if g.kind == Kind::Fat32 && c == g.root_cluster => {
                return Err(MakeError::RootCluster)
            }
            Dir::Root | Dir::Cluster(_) => {
                let mut cluster = match dir {
                    Dir::Cluster(c) => c,
                    _ => g.root_cluster,
                };
                let start = cluster;
                for _ in 0..MAX_DIR_CLUSTERS {
                    if !(2..g.cluster_end).contains(&cluster) {
                        return Err(MakeError::Broken);
                    }
                    let first = g.cluster_lba(cluster);
                    for lba in first..first + g.blocks_per_cluster {
                        self.look(lba, out, &mut found, read)?;
                        if found == out.len() {
                            return Ok(());
                        }
                    }
                    let (lba, offset) = g.entry_location(cluster);
                    let mut b = [0u8; BLOCK];
                    self.read_fat_pair(lba, &mut b, read)?;
                    cluster = match g.next(g.entry(&b, offset)) {
                        Link::Next(c) if c != start => c,
                        Link::End => return Err(MakeError::NoSlot),
                        _ => return Err(MakeError::Broken),
                    };
                }
                return Err(MakeError::Broken);
            }
        }
        Err(MakeError::NoSlot)
    }

    /// The free entries in directory block `lba`, into `out` from `found` on.
    fn look(
        &self,
        lba: u32,
        out: &mut [(u32, usize)],
        found: &mut usize,
        read: &mut impl Read,
    ) -> Result<(), MakeError> {
        let mut b = [0u8; BLOCK];
        if !read(lba, &mut b) {
            return Err(MakeError::Io);
        }
        for offset in (0..BLOCK).step_by(ENTRY) {
            if *found == out.len() {
                break;
            }
            let first = b[offset];
            let free = first == 0 || first == 0xE5;
            let mine = self.slot_taken(lba, offset) || out[..*found].contains(&(lba, offset));
            if free && !mine {
                out[*found] = (lba, offset);
                *found += 1;
            }
        }
        Ok(())
    }

    fn slot_taken(&self, lba: u32, offset: usize) -> bool {
        self.new_dir.is_some_and(|d| d.at == (lba, offset))
            || self
                .files
                .iter()
                .flatten()
                .any(|f| f.at == At::Block(lba, offset))
    }

    /// First-FAT block `lba`, checked against every other copy.
    fn read_fat_pair(
        &self,
        lba: u32,
        out: &mut [u8; BLOCK],
        read: &mut impl Read,
    ) -> Result<(), MakeError> {
        let g = &self.geo;
        if !read(lba, out) {
            return Err(MakeError::Io);
        }
        for copy in 1..g.fats {
            let mut b = [0u8; BLOCK];
            if !read(lba + copy * g.fat_blocks, &mut b) {
                return Err(MakeError::Io);
            }
            if b != *out {
                return Err(MakeError::Disagree);
            }
        }
        Ok(())
    }

    // ------------------------------------------------------------- content --

    /// What cluster `c`'s FAT entry becomes, if the plan changes it.
    fn link_of(&self, c: u32) -> Option<u32> {
        let eoc = match self.geo.kind {
            Kind::Fat16 => 0xFFFF,
            Kind::Fat32 => 0x0FFF_FFFF,
        };
        if self.new_dir.is_some_and(|d| d.cluster == c) {
            return Some(eoc);
        }
        self.files.iter().flatten().find_map(|f| {
            let last = f.first + f.clusters - 1;
            if (f.first..=last).contains(&c) {
                Some(if c == last { eoc } else { c + 1 })
            } else {
                None
            }
        })
    }

    /// First-FAT blocks the plan changes, ascending.
    fn fat_blocks_touched(&self) -> impl Iterator<Item = u32> + '_ {
        let g = self.geo;
        let per_block = (BLOCK / g.entry_size()) as u32;
        let runs = self
            .files
            .iter()
            .flatten()
            .map(|f| (f.first, f.first + f.clusters))
            .chain(self.new_dir.map(|d| (d.cluster, d.cluster + 1)));
        let lo = runs.clone().map(|r| r.0).min();
        let hi = runs.clone().map(|r| r.1).max();
        let (lo, hi) = match (lo, hi) {
            (Some(lo), Some(hi)) => (g.entry_location(lo).0, g.entry_location(hi - 1).0),
            _ => (1, 0),
        };
        (lo..=hi).filter(move |&lba| {
            let first = (lba - g.fat_lba) * per_block;
            let end = first + per_block;
            runs.clone().any(|(a, b)| a < end && b > first)
        })
    }

    fn apply_fat(&self, lba: u32, b: &mut [u8; BLOCK]) {
        let g = &self.geo;
        let per_block = (BLOCK / g.entry_size()) as u32;
        let first = (lba - g.fat_lba) * per_block;
        for i in 0..per_block {
            let c = first + i;
            let Some(link) = self.link_of(c) else {
                continue;
            };
            let offset = i as usize * g.entry_size();
            match g.kind {
                Kind::Fat16 => b[offset..offset + 2].copy_from_slice(&(link as u16).to_le_bytes()),
                Kind::Fat32 => {
                    // The top four bits are reserved and kept as they are.
                    let old = u32_at(b, offset) & 0xF000_0000;
                    b[offset..offset + 4].copy_from_slice(&(old | link).to_le_bytes());
                }
            }
        }
    }

    fn new_dir_block(&self, index: usize, b: &mut [u8; BLOCK]) {
        let Some(d) = self.new_dir else { return };
        let per_block = BLOCK / ENTRY;
        let mut put = |n: usize, e: [u8; ENTRY]| {
            if n / per_block == index {
                let at = (n % per_block) * ENTRY;
                b[at..at + ENTRY].copy_from_slice(&e);
            }
        };
        put(
            0,
            entry_bytes(*b".          ", ATTR_DIRECTORY, d.cluster, 0),
        );
        // `..` names the root as cluster 0, as the specification says.
        put(1, entry_bytes(*b"..         ", ATTR_DIRECTORY, 0, 0));
        for f in self.files.iter().flatten() {
            if let At::InNew(n) = f.at {
                put(n + 2, f.entry());
            }
        }
    }

    fn allocated(&self) -> u32 {
        self.files.iter().flatten().map(|f| f.clusters).sum::<u32>()
            + u32::from(self.new_dir.is_some())
    }

    fn apply_fsinfo(&self, b: &mut [u8; BLOCK]) {
        if let Some(free) = self.fsinfo_free {
            let now = free.saturating_sub(self.allocated());
            b[488..492].copy_from_slice(&now.to_le_bytes());
        }
        let next = if self.cursor < self.geo.cluster_end {
            self.cursor
        } else {
            2
        };
        b[492..496].copy_from_slice(&next.to_le_bytes());
    }

    /// Blocks holding an entry the plan fills, in plan order; may repeat.
    fn entry_blocks(&self) -> impl Iterator<Item = u32> + '_ {
        self.files
            .iter()
            .flatten()
            .filter_map(|f| match f.at {
                At::Block(lba, _) => Some(lba),
                At::InNew(_) => None,
            })
            .chain(self.new_dir.map(|d| d.at.0))
    }

    fn apply_entries(&self, lba: u32, b: &mut [u8; BLOCK]) {
        for f in self.files.iter().flatten() {
            if let At::Block(at, offset) = f.at {
                if at == lba {
                    b[offset..offset + ENTRY].copy_from_slice(&f.entry());
                }
            }
        }
        if let Some(d) = self.new_dir {
            if d.at.0 == lba {
                let (_, offset) = d.at;
                b[offset..offset + ENTRY].copy_from_slice(&entry_bytes(
                    d.name,
                    ATTR_DIRECTORY,
                    d.cluster,
                    0,
                ));
            }
        }
    }
}

impl Geometry {
    const fn entry_size(&self) -> usize {
        match self.kind {
            Kind::Fat16 => 2,
            Kind::Fat32 => 4,
        }
    }

    /// A FAT entry with the reserved bits dropped: 0 is free.
    fn entry_value(&self, block: &[u8; BLOCK], offset: usize) -> u32 {
        match self.kind {
            Kind::Fat16 => self.entry(block, offset),
            Kind::Fat32 => self.entry(block, offset) & 0x0FFF_FFFF,
        }
    }
}

fn fsinfo_valid(b: &[u8; BLOCK]) -> bool {
    b[0..4] == *b"RRaA" && b[484..488] == *b"rrAa" && b[510] == 0x55 && b[511] == 0xAA
}

/// A directory entry as stored, stamped 1999-09-09.
#[must_use]
pub fn entry_bytes(name: ShortName, attr: u8, cluster: u32, size: u32) -> [u8; ENTRY] {
    let mut e = [0u8; ENTRY];
    e[0..11].copy_from_slice(&name);
    e[11] = attr;
    e[16..18].copy_from_slice(&STAMP_DATE.to_le_bytes());
    e[18..20].copy_from_slice(&STAMP_DATE.to_le_bytes());
    e[20..22].copy_from_slice(&((cluster >> 16) as u16).to_le_bytes());
    e[24..26].copy_from_slice(&STAMP_DATE.to_le_bytes());
    e[26..28].copy_from_slice(&(cluster as u16).to_le_bytes());
    e[28..32].copy_from_slice(&size.to_le_bytes());
    e
}

/// `VMU00.BIN` as `VMU00   BIN`: an 8.3 name from its dotted form. `None`
/// for anything that does not fit.
#[must_use]
pub fn short_name(dotted: &str) -> Option<ShortName> {
    let mut out = [b' '; 11];
    let (stem, ext) = match dotted.split_once('.') {
        Some((s, e)) => (s, e),
        None => (dotted, ""),
    };
    if stem.is_empty() || stem.len() > 8 || ext.len() > 3 {
        return None;
    }
    for (i, c) in stem.bytes().enumerate() {
        out[i] = c.to_ascii_uppercase();
    }
    for (i, c) in ext.bytes().enumerate() {
        out[8 + i] = c.to_ascii_uppercase();
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    use super::super::{dir_entry, Extents};
    use super::*;

    /// A card with only the blocks ever written: everything else reads as
    /// zeros, as a fresh card does.
    struct Card {
        blocks: BTreeMap<u32, [u8; BLOCK]>,
        geo: Geometry,
        part: u32,
        // Read only by the test that mounts the image, which needs macOS's tools.
        #[cfg_attr(not(target_os = "macos"), allow(dead_code))]
        total: u32,
        writes: Vec<u32>,
    }

    impl Card {
        fn read(&self, lba: u32, out: &mut [u8; BLOCK]) -> bool {
            *out = self.blocks.get(&lba).copied().unwrap_or([0; BLOCK]);
            true
        }

        fn write(&mut self, lba: u32, b: &[u8; BLOCK]) -> bool {
            self.blocks.insert(lba, *b);
            self.writes.push(lba);
            true
        }

        fn fat_entry(&self, copy: u32, c: u32) -> u32 {
            let g = &self.geo;
            let (lba, offset) = g.entry_location(c);
            let mut b = [0u8; BLOCK];
            self.read(lba + copy * g.fat_blocks, &mut b);
            g.entry_value(&b, offset)
        }

        fn entries(&self, first_lba: u32, blocks: u32) -> Vec<[u8; ENTRY]> {
            let mut out = Vec::new();
            for lba in first_lba..first_lba + blocks {
                let mut b = [0u8; BLOCK];
                self.read(lba, &mut b);
                for e in b.chunks(ENTRY) {
                    if e[0] != 0 {
                        out.push(e.try_into().unwrap());
                    }
                }
            }
            out
        }

        fn resolve(&self, first: u32, size: u32) -> Extents {
            let mut x = Extents::EMPTY;
            x.resolve(&self.geo, first, size, |lba, out| self.read(lba, out))
                .unwrap();
            x
        }
    }

    /// A FAT32 volume as `newfs_msdos` lays one out, in an MBR partition.
    fn mkfs32(clusters: u32, spc: u8, part: u32) -> Card {
        let reserved = 32u32;
        let fat_blocks = ((clusters + 2) * 4).div_ceil(BLOCK as u32);
        let total = reserved + 2 * fat_blocks + clusters * u32::from(spc);
        let mut boot = [0u8; BLOCK];
        boot[0..3].copy_from_slice(&[0xEB, 0x58, 0x90]);
        boot[3..11].copy_from_slice(b"BSD  4.4");
        boot[11..13].copy_from_slice(&512u16.to_le_bytes());
        boot[13] = spc;
        boot[14..16].copy_from_slice(&(reserved as u16).to_le_bytes());
        boot[16] = 2;
        boot[21] = 0xF8;
        boot[24..26].copy_from_slice(&63u16.to_le_bytes());
        boot[26..28].copy_from_slice(&255u16.to_le_bytes());
        boot[28..32].copy_from_slice(&part.to_le_bytes());
        boot[32..36].copy_from_slice(&total.to_le_bytes());
        boot[36..40].copy_from_slice(&fat_blocks.to_le_bytes());
        boot[44..48].copy_from_slice(&2u32.to_le_bytes());
        boot[48..50].copy_from_slice(&1u16.to_le_bytes());
        boot[50..52].copy_from_slice(&6u16.to_le_bytes());
        boot[64] = 0x80;
        boot[66] = 0x29;
        boot[67..71].copy_from_slice(&0x4807_0F10u32.to_le_bytes());
        boot[71..82].copy_from_slice(b"SCRATCH    ");
        boot[82..90].copy_from_slice(b"FAT32   ");
        boot[510] = 0x55;
        boot[511] = 0xAA;
        let mut fsinfo = [0u8; BLOCK];
        fsinfo[0..4].copy_from_slice(b"RRaA");
        fsinfo[484..488].copy_from_slice(b"rrAa");
        fsinfo[488..492].copy_from_slice(&(clusters - 1).to_le_bytes());
        fsinfo[492..496].copy_from_slice(&3u32.to_le_bytes());
        fsinfo[510] = 0x55;
        fsinfo[511] = 0xAA;
        let mut mbr = [0u8; BLOCK];
        mbr[446 + 4] = 0x0C;
        mbr[446 + 8..446 + 12].copy_from_slice(&part.to_le_bytes());
        mbr[446 + 12..446 + 16].copy_from_slice(&total.to_le_bytes());
        mbr[510] = 0x55;
        mbr[511] = 0xAA;
        let mut head = [0u8; BLOCK];
        head[0..4].copy_from_slice(&0x0FFF_FFF8u32.to_le_bytes());
        head[4..8].copy_from_slice(&0x0FFF_FFFFu32.to_le_bytes());
        head[8..12].copy_from_slice(&0x0FFF_FFFFu32.to_le_bytes());
        let geo = Geometry::parse(&boot, part).unwrap();
        let mut blocks = BTreeMap::new();
        blocks.insert(0, mbr);
        blocks.insert(part, boot);
        blocks.insert(part + 1, fsinfo);
        blocks.insert(part + 6, boot);
        blocks.insert(part + 7, fsinfo);
        blocks.insert(geo.fat_lba, head);
        blocks.insert(geo.fat_lba + fat_blocks, head);
        Card {
            blocks,
            geo,
            part,
            total: part + total,
            writes: Vec::new(),
        }
    }

    /// A FAT16 volume: 512-entry root, 4 KiB clusters.
    fn mkfs16(clusters: u32) -> Card {
        let part = 63u32;
        let fat_blocks = ((clusters + 2) * 2).div_ceil(BLOCK as u32);
        let total = 4 + 2 * fat_blocks + 32 + clusters * 8;
        let mut boot = [0u8; BLOCK];
        boot[0..3].copy_from_slice(&[0xEB, 0x3C, 0x90]);
        boot[3..11].copy_from_slice(b"BSD  4.4");
        boot[11..13].copy_from_slice(&512u16.to_le_bytes());
        boot[13] = 8;
        boot[14..16].copy_from_slice(&4u16.to_le_bytes());
        boot[16] = 2;
        boot[17..19].copy_from_slice(&512u16.to_le_bytes());
        boot[21] = 0xF8;
        boot[22..24].copy_from_slice(&(fat_blocks as u16).to_le_bytes());
        boot[24..26].copy_from_slice(&63u16.to_le_bytes());
        boot[26..28].copy_from_slice(&255u16.to_le_bytes());
        boot[28..32].copy_from_slice(&part.to_le_bytes());
        boot[32..36].copy_from_slice(&total.to_le_bytes());
        boot[36] = 0x80;
        boot[38] = 0x29;
        boot[43..54].copy_from_slice(b"SMALL      ");
        boot[54..62].copy_from_slice(b"FAT16   ");
        boot[510] = 0x55;
        boot[511] = 0xAA;
        let mut mbr = [0u8; BLOCK];
        mbr[446 + 4] = 0x06;
        mbr[446 + 8..446 + 12].copy_from_slice(&part.to_le_bytes());
        mbr[446 + 12..446 + 16].copy_from_slice(&total.to_le_bytes());
        mbr[510] = 0x55;
        mbr[511] = 0xAA;
        let mut head = [0u8; BLOCK];
        head[0..2].copy_from_slice(&0xFFF8u16.to_le_bytes());
        head[2..4].copy_from_slice(&0xFFFFu16.to_le_bytes());
        let geo = Geometry::parse(&boot, part).unwrap();
        let mut blocks = BTreeMap::new();
        blocks.insert(0, mbr);
        blocks.insert(part, boot);
        blocks.insert(geo.fat_lba, head);
        blocks.insert(geo.fat_lba + fat_blocks, head);
        Card {
            blocks,
            geo,
            part,
            total: part + total,
            writes: Vec::new(),
        }
    }

    const WHOLE: u32 = 131_072;

    fn name(s: &str) -> ShortName {
        short_name(s).unwrap()
    }

    /// The store a new card gets: `/PULSAR` with ten banks and four held.
    fn plan_store(card: &Card) -> Plan {
        let mut read = |lba, out: &mut [u8; BLOCK]| card.read(lba, out);
        let mut p = Plan::new(&card.geo, &mut read).unwrap();
        p.new_dir(name("PULSAR"), &mut read).unwrap();
        for n in 0..10 {
            p.file(
                name(&std::format!("VMU{n:02}.BIN")),
                WHOLE,
                Dir::New,
                &mut read,
            )
            .unwrap();
        }
        for n in 0..4 {
            p.file(
                name(&std::format!("HELD{n:02}.BIN")),
                WHOLE,
                Dir::New,
                &mut read,
            )
            .unwrap();
        }
        p
    }

    fn run(card: &mut Card, p: &Plan) {
        let snapshot = card.blocks.clone();
        let read = |lba, out: &mut [u8; BLOCK]| {
            *out = snapshot.get(&lba).copied().unwrap_or([0; BLOCK]);
            true
        };
        // Writes read the card as it is being written, so the pair check
        // sees FAT1 already done when FAT2 is: both come from one read.
        let mut reads = read;
        let mut live = BTreeMap::new();
        let mut write = |lba: u32, b: &[u8; BLOCK]| {
            live.insert(lba, *b);
            true
        };
        p.writes(&mut reads, &mut write).unwrap();
        for (lba, b) in live {
            card.write(lba, &b);
        }
    }

    #[test]
    fn a_new_store_is_fifteen_contiguous_files_and_a_dozen_metadata_writes() {
        let mut card = mkfs32(70_000, 8, 8192);
        let p = plan_store(&card);
        // Data first, then the metadata; here only the metadata is counted.
        let data: Vec<_> = p.data_runs().collect();
        assert_eq!(data.len(), 14);
        assert!(data.iter().all(|&(_, n)| n == 256));
        run(&mut card, &p);
        // The FAT blocks for 449 clusters from cluster 3, in both FATs, the
        // directory cluster, FSInfo and the root block.
        let fat_blocks = card
            .writes
            .iter()
            .filter(|&&l| l < card.geo.data_lba)
            .count();
        assert!(
            fat_blocks <= 2 * 5 + 1,
            "{fat_blocks} FAT and FSInfo writes"
        );
        assert_eq!(card.writes.len(), fat_blocks + 8 + 1, "{:?}", card.writes);
        let g = card.geo;
        // Verify passes on what was written.
        let mut read = |lba, out: &mut [u8; BLOCK]| card.read(lba, out);
        assert_eq!(p.verify(&mut read), Ok(()));
        // The root names PULSAR at cluster 3, the first free one.
        let root = card.entries(g.cluster_lba(2), g.blocks_per_cluster);
        assert_eq!(root.len(), 1);
        assert_eq!(&root[0][..11], b"PULSAR     ");
        assert_eq!(root[0][11], ATTR_DIRECTORY);
        assert_eq!(dir_entry(&root[0]), Some((3, 0)));
        // The directory: `.`, `..`, then the files, each a run of 32.
        let dir = card.entries(g.cluster_lba(3), g.blocks_per_cluster);
        assert_eq!(dir.len(), 16);
        assert_eq!(&dir[0][..11], b".          ");
        assert_eq!(dir_entry(&dir[0]), Some((3, 0)));
        assert_eq!(&dir[1][..11], b"..         ");
        assert_eq!(dir_entry(&dir[1]), Some((0, 0)));
        for (i, e) in dir[2..].iter().enumerate() {
            let (first, size) = dir_entry(e).unwrap();
            assert_eq!(size, WHOLE);
            assert_eq!(first, 4 + 32 * i as u32);
            let x = card.resolve(first, WHOLE);
            assert_eq!(x.at(0, 256), Some((g.cluster_lba(first), 256)));
            assert_eq!(x.at(256, 1), None);
            assert_eq!(card.fat_entry(0, first + 31), 0x0FFF_FFFF);
            assert_eq!(card.fat_entry(1, first + 31), 0x0FFF_FFFF);
        }
        assert_eq!(card.fat_entry(0, 3), 0x0FFF_FFFF);
        assert_eq!(card.fat_entry(1, 4), 5);
        // FSInfo: one directory and 448 file clusters fewer, next free after.
        let mut fsi = [0u8; BLOCK];
        card.read(card.part + 1, &mut fsi);
        assert_eq!(u32_at(&fsi, 488), 70_000 - 1 - 449);
        assert_eq!(u32_at(&fsi, 492), 4 + 32 * 14);
        // The dates are 1999-09-09.
        assert_eq!(u16::from_le_bytes([dir[2][16], dir[2][17]]), 0x2729);
    }

    #[test]
    fn verify_catches_a_fat_that_went_back_or_split() {
        let mut card = mkfs32(70_000, 8, 8192);
        let p = plan_store(&card);
        run(&mut card, &p);
        let g = card.geo;
        let (lba, _) = g.entry_location(100);
        // The first FAT back to fresh, the second intact: the run-2 card.
        let kept = card.blocks[&lba];
        card.blocks.insert(lba, [0; BLOCK]);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        assert_eq!(p.verify(&mut read), Err(MakeError::Disagree));
        // Both copies back to fresh.
        card.blocks.insert(lba + g.fat_blocks, [0; BLOCK]);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        assert_eq!(p.verify(&mut read), Err(MakeError::Mismatch));
        card.blocks.insert(lba, kept);
        card.blocks.insert(lba + g.fat_blocks, kept);
        // The root entry gone.
        let root = g.cluster_lba(2);
        card.blocks.remove(&root);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        assert_eq!(p.verify(&mut read), Err(MakeError::Mismatch));
    }

    #[test]
    fn a_disagreeing_fat_is_never_planned_on() {
        let mut card = mkfs32(70_000, 8, 8192);
        let g = card.geo;
        let (lba, _) = g.entry_location(2);
        let mut b = card.blocks[&lba];
        b[8 * 4] = 1;
        card.blocks.insert(lba + g.fat_blocks, b);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        assert_eq!(
            p.new_dir(name("PULSAR"), &mut read),
            Err(MakeError::Disagree)
        );
    }

    #[test]
    fn a_held_file_is_added_to_the_existing_directory_in_a_freed_slot() {
        let mut card = mkfs32(70_000, 8, 8192);
        let p = plan_store(&card);
        run(&mut card, &p);
        let g = card.geo;
        // Delete HELD01 (entry 5 of the directory) the way a PC does, and
        // free its clusters; the next held file takes the slot and the run.
        let dir = g.cluster_lba(3);
        let mut b = card.blocks[&dir];
        let slot = 5 * ENTRY;
        let (first, _) = dir_entry(&b[slot..slot + ENTRY]).unwrap();
        b[slot] = 0xE5;
        card.blocks.insert(dir, b);
        for c in first..first + 32 {
            let (lba, offset) = g.entry_location(c);
            for copy in 0..2 {
                let at = lba + copy * g.fat_blocks;
                let mut fb = card.blocks[&at];
                fb[offset..offset + 4].copy_from_slice(&0u32.to_le_bytes());
                card.blocks.insert(at, fb);
            }
        }
        card.writes.clear();
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        p.file(name("HELD04.BIN"), WHOLE, Dir::Cluster(3), &mut read)
            .unwrap();
        // FSInfo's hint points past the store, so the run goes there, not in
        // the hole: a hole is reused only once the end is reached.
        run(&mut card, &p);
        let entries = card.entries(dir, g.blocks_per_cluster);
        assert_eq!(entries.len(), 16, "the deleted entry's slot is reused");
        assert_eq!(&entries[5][..11], b"HELD04  BIN");
        let (at, _) = dir_entry(&entries[5]).unwrap();
        assert_eq!(at, 4 + 32 * 14);
        // The FAT writes and the one directory block.
        assert!(card.writes.len() <= 2 * 2 + 1 + 1, "{:?}", card.writes);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        assert_eq!(p.verify(&mut read), Ok(()));
    }

    #[test]
    fn a_deleted_entry_is_a_free_slot() {
        let mut card = mkfs32(70_000, 8, 8192);
        let p = plan_store(&card);
        run(&mut card, &p);
        let g = card.geo;
        let dir = g.cluster_lba(3);
        let mut b = card.blocks[&dir];
        b[5 * ENTRY] = 0xE5;
        card.blocks.insert(dir, b);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        p.file(name("HELD04.BIN"), WHOLE, Dir::Cluster(3), &mut read)
            .unwrap();
        assert_eq!(p.files[0].unwrap().at, At::Block(dir, 5 * ENTRY));
    }

    #[test]
    fn a_full_card_and_a_full_directory_are_refused() {
        // Every cluster but 40 taken.
        let mut card = mkfs32(70_000, 8, 8192);
        let g = card.geo;
        for c in 3..g.cluster_end - 40 {
            let (lba, offset) = g.entry_location(c);
            for copy in 0..2 {
                let at = lba + copy * g.fat_blocks;
                let mut fb = card.blocks.get(&at).copied().unwrap_or([0; BLOCK]);
                fb[offset..offset + 4].copy_from_slice(&0x0FFF_FFFFu32.to_le_bytes());
                card.blocks.insert(at, fb);
            }
        }
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        p.new_dir(name("PULSAR"), &mut read).unwrap();
        p.file(name("VMU00.BIN"), WHOLE, Dir::New, &mut read)
            .unwrap();
        assert_eq!(
            p.file(name("VMU01.BIN"), WHOLE, Dir::New, &mut read),
            Err(MakeError::Full)
        );
        // A directory of 512-byte clusters holds 14 entries.
        let card = mkfs32(70_000, 1, 2048);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&card.geo, &mut read).unwrap();
        p.new_dir(name("PULSAR"), &mut read).unwrap();
        for n in 0..14 {
            p.file(
                name(&std::format!("VMU{n:02}.BIN")),
                4096,
                Dir::New,
                &mut read,
            )
            .unwrap();
        }
        assert_eq!(
            p.file(name("HELD00.BIN"), 4096, Dir::New, &mut read),
            Err(MakeError::NoSlot)
        );
        // A file in a directory the plan did not make.
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&card.geo, &mut read).unwrap();
        assert_eq!(
            p.file(name("HELD00.BIN"), 4096, Dir::New, &mut read),
            Err(MakeError::TooMany)
        );
    }

    #[test]
    fn a_pico2maple_card_gets_pulsar_beside_its_directory() {
        // What Pico2Maple leaves: its directory, two banks in it.
        let mut card = mkfs32(70_000, 8, 8192);
        let g = card.geo;
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        p.new_dir(name("PICO2M~1"), &mut read).unwrap();
        for n in 0..2 {
            p.file(
                name(&std::format!("VMU{n:02}.BIN")),
                WHOLE,
                Dir::New,
                &mut read,
            )
            .unwrap();
        }
        run(&mut card, &p);
        // The mount's plan: `/PULSAR` made, the missing banks in theirs, the
        // held cards in ours.
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        p.new_dir(name("PULSAR"), &mut read).unwrap();
        for n in 2..10 {
            p.file_as(
                name(&std::format!("VMU{n:02}.BIN")),
                Case::Lower,
                WHOLE,
                Dir::Cluster(3),
                &mut read,
            )
            .unwrap();
        }
        for n in 0..4 {
            p.file(
                name(&std::format!("HELD{n:02}.BIN")),
                WHOLE,
                Dir::New,
                &mut read,
            )
            .unwrap();
        }
        run(&mut card, &p);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        assert_eq!(p.verify(&mut read), Ok(()));
        // The root: theirs, then ours; no file.
        let root = card.entries(g.cluster_lba(2), g.blocks_per_cluster);
        assert_eq!(root.len(), 2);
        assert_eq!(&root[0][..11], b"PICO2M~1   ");
        assert_eq!(&root[1][..11], b"PULSAR     ");
        let (ours, _) = dir_entry(&root[1]).unwrap();
        // Theirs: `.`, `..`, the two banks it had and the eight made.
        let theirs = card.entries(g.cluster_lba(3), g.blocks_per_cluster);
        assert_eq!(theirs.len(), 12);
        assert_eq!(&theirs[11][..11], b"VMU09   BIN");
        // Listed `vmu09.bin`, as theirs are: the NT case bits, name and extension.
        assert_eq!(theirs[11][12], 0x18);
        // Ours: `.` at itself, `..` at the root, and the four held.
        let dir = card.entries(g.cluster_lba(ours), g.blocks_per_cluster);
        assert_eq!(dir.len(), 6);
        assert_eq!(dir_entry(&dir[0]), Some((ours, 0)));
        assert_eq!(dir_entry(&dir[1]), Some((0, 0)));
        assert_eq!(&dir[5][..11], b"HELD03  BIN");
        assert_eq!(dir[5][12], 0, "ours stay upper case");
    }

    #[test]
    fn a_directory_by_cluster_is_never_the_root() {
        let card = mkfs32(70_000, 8, 8192);
        let g = card.geo;
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        assert_eq!(
            p.file(
                name("VMU00.BIN"),
                WHOLE,
                Dir::Cluster(g.root_cluster),
                &mut read
            ),
            Err(MakeError::RootCluster)
        );
        // 0, a directory the card does not have, is no cluster at all.
        assert_eq!(
            p.file(name("VMU00.BIN"), WHOLE, Dir::Cluster(0), &mut read),
            Err(MakeError::Broken)
        );
        assert!(p.is_empty());
        let card = mkfs16(5000);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&card.geo, &mut read).unwrap();
        assert_eq!(card.geo.root_cluster, 0);
        assert_eq!(
            p.file(name("VMU00.BIN"), WHOLE, Dir::Cluster(0), &mut read),
            Err(MakeError::Broken)
        );
    }

    #[test]
    fn fat16_puts_files_in_the_fixed_root() {
        let mut card = mkfs16(5000);
        let g = card.geo;
        assert_eq!(g.kind, Kind::Fat16);
        assert_eq!(g.fsinfo_lba, None);
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        let mut p = Plan::new(&g, &mut read).unwrap();
        p.file(name("VMU00.BIN"), WHOLE, Dir::Root, &mut read)
            .unwrap();
        p.new_dir(name("PULSAR"), &mut read).unwrap();
        p.file(name("HELD00.BIN"), WHOLE, Dir::New, &mut read)
            .unwrap();
        run(&mut card, &p);
        let root = card.entries(g.root_lba, g.root_blocks);
        assert_eq!(root.len(), 2);
        assert_eq!(dir_entry(&root[0]), Some((2, WHOLE)));
        assert_eq!(&root[1][..11], b"PULSAR     ");
        assert_eq!(dir_entry(&root[1]), Some((34, 0)));
        assert_eq!(card.fat_entry(0, 33), 0xFFFF);
        assert_eq!(card.fat_entry(1, 2), 3);
        let x = card.resolve(2, WHOLE);
        assert_eq!(x.at(0, 256), Some((g.cluster_lba(2), 256)));
        let dir = card.entries(g.cluster_lba(34), 8);
        assert_eq!(dir.len(), 3);
        assert_eq!(dir_entry(&dir[2]), Some((35, WHOLE)));
        let mut read = |l, out: &mut [u8; BLOCK]| card.read(l, out);
        assert_eq!(p.verify(&mut read), Ok(()));
    }

    #[test]
    fn the_guard_knows_which_blocks_are_the_plans() {
        let card = mkfs32(70_000, 8, 8192);
        let p = plan_store(&card);
        let g = card.geo;
        assert!(p.permits(g.fat_lba));
        assert!(p.permits(g.fat_lba + g.fat_blocks));
        assert!(p.permits(card.part + 1));
        assert!(p.permits(g.cluster_lba(2)));
        assert!(p.permits(g.cluster_lba(3) + 7));
        // A file's data block is not metadata.
        assert!(!p.permits(g.cluster_lba(4)));
        assert!(!p.permits(card.part));
        assert!(!p.permits(0));
    }

    #[test]
    fn a_lower_case_entry_differs_only_in_its_case_bits() {
        let upper = entry_bytes(name("VMU03.BIN"), ATTR_ARCHIVE, 7, WHOLE);
        let mut lower = upper;
        Case::Lower.apply(&mut lower);
        assert_eq!(lower[12], 0x18);
        assert_eq!(lower[..12], upper[..12]);
        assert_eq!(lower[13..], upper[13..]);
        assert_eq!(dir_entry(&lower), dir_entry(&upper));
        let mut same = upper;
        Case::Upper.apply(&mut same);
        assert_eq!(same, upper);
    }

    #[test]
    fn names_are_stored_eight_three_upper_case() {
        assert_eq!(&short_name("vmu00.bin").unwrap(), b"VMU00   BIN");
        assert_eq!(&short_name("PULSAR").unwrap(), b"PULSAR     ");
        assert_eq!(short_name("toolongname.bin"), None);
        assert_eq!(short_name(".bin"), None);
    }

    /// Apple's checker over the image this makes, when the host has it: the
    /// one judge that is not this code.
    #[test]
    #[cfg(target_os = "macos")]
    fn apples_fsck_finds_nothing_wrong() {
        use std::io::{Seek, SeekFrom, Write as _};
        use std::process::Command;
        if !std::path::Path::new("/sbin/fsck_msdos").exists() {
            return;
        }
        let mut card = mkfs32(70_000, 8, 2048);
        let p = plan_store(&card);
        run(&mut card, &p);
        let dir =
            std::env::temp_dir().join(std::format!("maple-codec-make-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("card.img");
        {
            let mut f = std::fs::File::create(&path).unwrap();
            f.set_len(u64::from(card.total) * BLOCK as u64).unwrap();
            for (lba, b) in &card.blocks {
                f.seek(SeekFrom::Start(u64::from(*lba) * BLOCK as u64))
                    .unwrap();
                f.write_all(b).unwrap();
            }
        }
        let attached = Command::new("hdiutil")
            .args([
                "attach",
                "-imagekey",
                "diskimage-class=CRawDiskImage",
                "-nomount",
                "-readonly",
            ])
            .arg(&path)
            .output()
            .unwrap();
        let out = std::string::String::from_utf8_lossy(&attached.stdout).into_owned();
        // The whole disk is the shortest `/dev/diskN` named; its partition
        // is `s1`.
        let Some(dev) = out
            .split_whitespace()
            .filter(|w| w.starts_with("/dev/disk"))
            .min_by_key(|w| w.len())
        else {
            std::eprintln!("hdiutil did not attach: {out}");
            return;
        };
        let fsck = Command::new("/sbin/fsck_msdos")
            .args([
                "-n",
                &std::format!("{}s1", dev.replace("/dev/disk", "/dev/rdisk")),
            ])
            .output()
            .unwrap();
        let _ = Command::new("hdiutil")
            .args(["detach", dev, "-quiet"])
            .output();
        let _ = std::fs::remove_dir_all(&dir);
        let report = std::format!(
            "{}{}",
            std::string::String::from_utf8_lossy(&fsck.stdout),
            std::string::String::from_utf8_lossy(&fsck.stderr)
        );
        std::eprintln!("{report}");
        assert!(report.contains("15 files"), "{report}");
        for prompt in ["Fix?", "Remove?", "Truncate?", "Reconnect?", "Clear?"] {
            assert!(!report.contains(prompt), "{report}");
        }
    }
}
