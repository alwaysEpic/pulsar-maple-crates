// SPDX-License-Identifier: GPL-3.0-or-later AND MIT
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The VMU in sub-peripheral slot 1: its identity block, the storage block
//! commands, the LCD frame and the timer's beep.
//!
//! Everything here is pure. The 128 KiB image, the flash write-back and the OLED
//! live in the firmware (the bridge's `src/vmu/`); this module only says what the bytes mean.
//!
//! # Where these values come from
//!
//! DreamPicoPort's client library (MIT, `src/clientLib/Dreamcast{Storage,Screen,
//! Timer,Peripheral}.cpp`), which reproduces a real VMU closely enough that a
//! Dreamcast BIOS manages saves on it. The plan was to take the strings from a
//! capture of a real VMU in Pulsar's host code; there is no such capture — the
//! Pulsar firmware's `MapleHost::enumerate_vmu` records that a VMU's reply to a
//! direct `DEVICE_REQUEST` "has never decoded on this firmware". DreamPicoPort is
//! the only source we have, and it is a good one.
//!
//! The block geometry, [`DEFAULT_MEDIA_INFO`] and the formatted card's bytes in
//! the tests are ported from it (Copyright (c) 2022-2025 James Smith of
//! OrangeFox86, MIT); the notice is in `licenses/DreamPicoPort-MIT.txt` at the
//! repository root.
//!
//! # Word order
//!
//! The image bytes are what the console holds after its DMA reverses each word,
//! so a word of the image is [`u32::from_be_bytes`] of four consecutive bytes and
//! goes onto the wire low byte first. That is the same convention the identity
//! block uses; see the crate docs.

use crate::{
    command, encode, function,
    identity::{Identity, ALL_STATUS_WORDS, DEVICE_INFO_WORDS, SEGA_LICENCE},
    EncodeError, Frame,
};

/// Bus address of the VMU: sub-peripheral 1 of the main peripheral on port A.
pub const SUB_SLOT_1: u8 = 0x01;

/// Bus address of the second card: sub-peripheral 2 of the same main
/// peripheral — the VMU docked in the Pulsar.
pub const SUB_SLOT_2: u8 = 0x02;

// ---------------------------------------------------------------- geometry --

/// Bytes in one storage block.
pub const BYTES_PER_BLOCK: usize = 512;
/// Words in one storage block.
pub const WORDS_PER_BLOCK: usize = BYTES_PER_BLOCK / 4;
/// The whole image: a stock VMU is 128 KiB.
pub const MEMORY_BYTES: usize = 128 * 1024;
/// Blocks in the image.
pub const NUM_BLOCKS: u16 = (MEMORY_BYTES / BYTES_PER_BLOCK) as u16;
/// A block is written in this many `BLOCK_WRITE` frames, then committed.
pub const WRITES_PER_BLOCK: u8 = 4;
/// Bytes carried by one `BLOCK_WRITE` phase.
pub const BYTES_PER_WRITE: usize = BYTES_PER_BLOCK / WRITES_PER_BLOCK as usize;
/// Words carried by one `BLOCK_WRITE` phase.
pub const WORDS_PER_WRITE: usize = BYTES_PER_WRITE / 4;
/// A block is read in one frame.
pub const READS_PER_BLOCK: u8 = 1;

/// The filesystem's fixed blocks, counted down from the top of the image. The
/// BIOS finds them through the media info, but a blank image has to be formatted
/// with them where a real VMU puts them.
pub const SYSTEM_BLOCK: u16 = NUM_BLOCKS - 1;
pub const NUM_SYSTEM_BLOCKS: u16 = 1;
pub const FAT_BLOCK: u16 = SYSTEM_BLOCK - NUM_SYSTEM_BLOCKS;
pub const NUM_FAT_BLOCKS: u16 = 1;
pub const FILE_INFO_BLOCK: u16 = FAT_BLOCK - NUM_FAT_BLOCKS;
pub const NUM_FILE_INFO_BLOCKS: u16 = 13;
pub const SAVE_AREA_BLOCK: u16 = 31;
pub const NUM_SAVE_AREA_BLOCKS: u16 = 200;
/// Word offset of the media info inside the system block.
pub const MEDIA_INFO_WORD_OFFSET: usize = 16;

/// The LCD is 48×32, one bit per pixel, MSB leftmost — the layout
/// the Pulsar firmware's `src/vmu.rs` builds its art in, so the LCD link
/// forwards these bytes untouched.
pub const LCD_WIDTH: usize = 48;
pub const LCD_HEIGHT: usize = 32;
pub const LCD_BYTES: usize = LCD_WIDTH * LCD_HEIGHT / 8;
pub const LCD_WORDS: usize = LCD_BYTES / 4;

// ---------------------------------------------------------------- identity --

/// Timer function detail word. A real VMU's value, opaque to us.
pub const TIMER_FUNCTION_DATA: u32 = 0x7E7E_3F40;

/// LCD function detail word: `0x1000` plus the number of 32-byte blocks the
/// framebuffer takes, less one, in the third byte.
pub const LCD_FUNCTION_DATA: u32 = 0x0000_1000 | (((LCD_BYTES / 32 - 1) as u32) << 16);

/// Storage function detail word: 32-byte units per block less one, writes per
/// block, reads per block. One partition and two flags we leave clear (removable
/// media, CRC required) are all zero.
pub const STORAGE_FUNCTION_DATA: u32 = ((READS_PER_BLOCK as u32) << 8)
    | ((WRITES_PER_BLOCK as u32) << 12)
    | (((BYTES_PER_BLOCK / 32 - 1) as u32) << 16);

/// Region byte: all regions.
pub const REGION: u8 = 0xFF;
/// Connector direction byte.
pub const DIRECTION: u8 = 0x00;
/// Product name, 30 bytes, space padded.
pub const PRODUCT_NAME: &str = "Visual Memory";
/// Licence string, 60 bytes, space padded.
pub const LICENCE: &str = SEGA_LICENCE;
/// Free-form version string, 80 bytes, space padded; `ALL_STATUS` only.
pub const VERSION: &str = "Version 1.005,1999/04/15,315-6208-03,SEGA Visual Memory System BIOS";
/// Standby and maximum current, in tenths of a milliamp.
pub const STANDBY_CURRENT: u16 = 124;
pub const MAX_CURRENT: u16 = 130;

/// The VMU as it describes itself. The function-data slots run highest function
/// code first, so timer, LCD, storage.
pub const IDENTITY: Identity = Identity {
    functions: function::STORAGE | function::LCD | function::TIMER,
    function_data: [
        TIMER_FUNCTION_DATA,
        LCD_FUNCTION_DATA,
        STORAGE_FUNCTION_DATA,
    ],
    region: REGION,
    direction: DIRECTION,
    product_name: PRODUCT_NAME,
    licence: LICENCE,
    version: VERSION,
    standby_current: STANDBY_CURRENT,
    max_current: MAX_CURRENT,
};

/// Payload of the VMU's `DEVICE_STATUS` reply.
pub const DEVICE_INFO: [u32; DEVICE_INFO_WORDS] = IDENTITY.words();
/// Payload of the VMU's `ALL_STATUS` reply.
pub const ALL_STATUS: [u32; ALL_STATUS_WORDS] = IDENTITY.words();

/// The second card as it describes itself: **storage only**.
///
/// Sub-slot 2 is somewhere to put saves, and the LCD and the clock stay with
/// sub-slot 1, which is the one with the panel behind it. Declaring only
/// storage is not a shortcut — it is how the console learns not to ask, so a
/// BIOS that would drive two screens drives one, and a game looking for a
/// clock finds it where it always was.
///
/// The function-data slots run highest function code first and storage is the
/// only one present, so it takes slot 0 and the rest are zero.
pub const STORAGE_ONLY_IDENTITY: Identity = Identity {
    functions: function::STORAGE,
    function_data: [STORAGE_FUNCTION_DATA, 0, 0],
    region: REGION,
    direction: DIRECTION,
    product_name: PRODUCT_NAME,
    licence: LICENCE,
    version: VERSION,
    standby_current: STANDBY_CURRENT,
    max_current: MAX_CURRENT,
};

/// Payload of the second card's `DEVICE_STATUS` reply.
pub const STORAGE_ONLY_DEVICE_INFO: [u32; DEVICE_INFO_WORDS] = STORAGE_ONLY_IDENTITY.words();
/// Payload of the second card's `ALL_STATUS` reply.
pub const STORAGE_ONLY_ALL_STATUS: [u32; ALL_STATUS_WORDS] = STORAGE_ONLY_IDENTITY.words();

// ---------------------------------------------------------------- location --

/// The location word every block command carries: which partition, which write
/// phase within the block, and which block.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Location {
    pub partition: u8,
    /// 0 for a read; 0 to 3 for the four write phases; 4 for the commit.
    pub phase: u8,
    pub block: u16,
}

impl Location {
    #[must_use]
    pub const fn parse(word: u32) -> Self {
        Self {
            partition: (word >> 24) as u8,
            phase: (word >> 16) as u8,
            block: word as u16,
        }
    }

    #[must_use]
    pub const fn word(&self) -> u32 {
        (self.partition as u32) << 24 | (self.phase as u32) << 16 | self.block as u32
    }

    /// Whether the block exists. The partition byte is not checked: a stock VMU
    /// has one partition and the console always sends 0.
    #[must_use]
    pub const fn block_in_range(&self) -> bool {
        self.block < NUM_BLOCKS
    }

    /// A read addresses a whole block, so its phase must be 0.
    #[must_use]
    pub const fn is_read(&self) -> bool {
        self.block_in_range() && self.phase == 0
    }

    /// A write phase carries one quarter of a block.
    #[must_use]
    pub const fn is_write_phase(&self) -> bool {
        self.block_in_range() && self.phase < WRITES_PER_BLOCK
    }

    /// The commit that follows the four phases: `GET_LAST_ERROR` with phase 4.
    #[must_use]
    pub const fn is_commit(&self) -> bool {
        self.block_in_range() && self.phase == WRITES_PER_BLOCK
    }

    /// Byte offset of this write phase within the staging block.
    #[must_use]
    pub const fn phase_offset(&self) -> usize {
        self.phase as usize * BYTES_PER_WRITE
    }
}

/// Payload word of a `FILE_ERROR` reply.
pub mod file_error {
    /// The location word addressed a block or phase that does not exist.
    pub const OUT_OF_RANGE: u32 = 0x0000_0010;
    /// The commit could not be staged.
    pub const WRITE_FAILED: u32 = 0x0000_0008;
    /// The image is not loaded yet.
    pub const DRIVE_NOT_READY: u32 = 0x0000_0040;
}

// ----------------------------------------------------------------- requests --

/// A frame addressed to the VMU, as far as the codec can read it. The firmware
/// supplies the image and decides the reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request<'a> {
    DeviceRequest,
    AllStatusRequest,
    Reset,
    Shutdown,
    /// `GET_MEMORY_INFO`: the storage function's media info, or the LCD's size.
    MemoryInfo {
        function: u32,
    },
    /// Storage reads a whole block; the timer reads the date and time.
    BlockRead {
        function: u32,
        location: Location,
    },
    /// Storage stages one phase, the LCD takes a frame, the timer takes a date.
    BlockWrite {
        function: u32,
        location: Location,
        data: &'a [u32],
    },
    /// `GET_LAST_ERROR`, which is how a storage write commits.
    Commit {
        function: u32,
        location: Location,
    },
    /// The timer's beep.
    SetCondition {
        function: u32,
        data: &'a [u32],
    },
    GetCondition {
        function: u32,
    },
    /// A command we do not answer, or one whose payload is too short to read.
    Unsupported,
}

impl<'a> Request<'a> {
    /// Read a frame addressed to the VMU. The caller has already checked the
    /// recipient.
    #[must_use]
    pub fn parse(frame: &Frame<'a>) -> Self {
        let function = frame.payload.first().copied();
        match (frame.header.command, function) {
            (command::DEVICE_REQUEST, _) => Self::DeviceRequest,
            (command::ALL_STATUS_REQUEST, _) => Self::AllStatusRequest,
            (command::RESET, _) => Self::Reset,
            (command::SHUTDOWN, _) => Self::Shutdown,
            (command::GET_MEMORY_INFO, Some(function)) => Self::MemoryInfo { function },
            (command::GET_CONDITION, Some(function)) => Self::GetCondition { function },
            (command::BLOCK_READ, Some(function)) if frame.payload.len() >= 2 => Self::BlockRead {
                function,
                location: Location::parse(frame.payload[1]),
            },
            (command::BLOCK_WRITE, Some(function)) if frame.payload.len() >= 2 => {
                Self::BlockWrite {
                    function,
                    location: Location::parse(frame.payload[1]),
                    data: &frame.payload[2..],
                }
            }
            (command::GET_LAST_ERROR, Some(function)) if frame.payload.len() >= 2 => Self::Commit {
                function,
                location: Location::parse(frame.payload[1]),
            },
            (command::SET_CONDITION, Some(function)) => Self::SetCondition {
                function,
                data: &frame.payload[1..],
            },
            _ => Self::Unsupported,
        }
    }
}

// ------------------------------------------------------------------ storage --

/// Words in a `BLOCK_READ` reply: function, location, then the block.
pub const BLOCK_READ_PAYLOAD_WORDS: usize = 2 + WORDS_PER_BLOCK;

/// Build the `DATA_TRANSFER` payload for a `BLOCK_READ`.
pub fn block_read_payload(
    location: Location,
    block: &[u8; BYTES_PER_BLOCK],
    out: &mut [u32; BLOCK_READ_PAYLOAD_WORDS],
) {
    out[0] = function::STORAGE;
    out[1] = location.word();
    for (slot, bytes) in out[2..].iter_mut().zip(block.as_chunks::<4>().0) {
        *slot = u32::from_be_bytes(*bytes);
    }
}

/// Copy one `BLOCK_WRITE` phase into the staging block. Returns false, writing
/// nothing, if the phase or the payload length is wrong — the caller then answers
/// `FILE_ERROR` with [`file_error::OUT_OF_RANGE`].
#[must_use]
pub fn stage_block_write(
    location: Location,
    data: &[u32],
    staging: &mut [u8; BYTES_PER_BLOCK],
) -> bool {
    if !location.is_write_phase() || data.len() != WORDS_PER_WRITE {
        return false;
    }
    let at = location.phase_offset();
    for (bytes, word) in staging[at..at + BYTES_PER_WRITE]
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(data)
    {
        *bytes = word.to_be_bytes();
    }
    true
}

/// Every write phase present, as a bit per phase.
const ALL_PHASES: u8 = (1 << WRITES_PER_BLOCK) - 1;

/// The four phases of a `BLOCK_WRITE`, held until `GET_LAST_ERROR` commits them.
///
/// The console writes a block as four 128-byte phases and then commits. Which
/// phases arrived is not bookkeeping for its own sake: the buffer is zeroed when
/// the block changes, so committing after a lost phase would put 128 bytes of
/// zeros into the middle of a save and answer `ACK`. A dropped frame is not
/// hypothetical — one was measured on the bus during a flush (2026-09-10).
///
/// A commit that is refused leaves the staging alone, so a console that resends
/// the missing phase and commits again succeeds.
pub struct BlockStaging {
    block: Option<u16>,
    bytes: [u8; BYTES_PER_BLOCK],
    seen: u8,
}

impl Default for BlockStaging {
    fn default() -> Self {
        Self::new()
    }
}

impl BlockStaging {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            block: None,
            bytes: [0; BYTES_PER_BLOCK],
            seen: 0,
        }
    }

    /// Drop anything staged. A `RESET` does this; so does a refused phase.
    pub fn clear(&mut self) {
        self.block = None;
        self.seen = 0;
    }

    /// Take one write phase. `false` if the location is not a write phase or the
    /// payload is the wrong length.
    ///
    /// A phase for a different block abandons whatever was staged: the console has
    /// moved on, and mixing two blocks' bytes would write one of them corrupt.
    ///
    /// A phase that is refused abandons it too. The console does not send short or
    /// misaddressed phases, so one means the frame was not what it looked like —
    /// and a quarter we could not take is a quarter whose intended contents we do
    /// not know. Dropping the block costs the console a resend; keeping it risks
    /// committing a stale quarter under an ACK.
    pub fn stage(&mut self, location: Location, data: &[u32]) -> bool {
        if !location.is_write_phase() || data.len() != WORDS_PER_WRITE {
            self.clear();
            return false;
        }
        if self.block != Some(location.block) {
            self.bytes.fill(0);
            self.seen = 0;
            self.block = Some(location.block);
        }
        if !stage_block_write(location, data, &mut self.bytes) {
            self.clear();
            return false;
        }
        self.seen |= 1 << location.phase;
        true
    }

    /// The assembled block, if this commit names the staged block and all four
    /// phases arrived. `None` leaves the staging untouched for a retry.
    pub fn commit(&mut self, location: Location) -> Option<&[u8; BYTES_PER_BLOCK]> {
        if !location.is_commit() || self.block != Some(location.block) || self.seen != ALL_PHASES {
            return None;
        }
        self.block = None;
        self.seen = 0;
        Some(&self.bytes)
    }
}

/// Words in a `GET_MEMORY_INFO` reply for the storage function.
pub const MEDIA_INFO_PAYLOAD_WORDS: usize = 7;
/// Media-info words in the system block, and in the reply after the function code.
pub const MEDIA_INFO_WORDS: usize = 6;

/// The media info a freshly formatted card carries: where the filesystem's areas
/// live. Each half-word is byte-swapped so the console reads it back as a `u16`
/// once its DMA has reversed the word.
pub const DEFAULT_MEDIA_INFO: [u32; MEDIA_INFO_WORDS] = [
    half_words(NUM_BLOCKS - 1, 0),
    half_words(SYSTEM_BLOCK, FAT_BLOCK),
    half_words(NUM_FAT_BLOCKS, FILE_INFO_BLOCK),
    half_words(NUM_FILE_INFO_BLOCKS, 0),
    half_words(NUM_SAVE_AREA_BLOCKS, SAVE_AREA_BLOCK),
    0x0000_8000,
];

/// The storage function's `GET_MEMORY_INFO` reply.
///
/// The geometry is answered from [`DEFAULT_MEDIA_INFO`] rather than from the
/// card, on purpose: a wiped image has a zeroed media info, and a Dreamcast
/// handed that cannot manage the card at all. DreamPicoPort hit the same thing
/// and answers statically too. Only the volume field's low half and the save-area
/// word come from the image, which is what lets a game claim its own save area.
///
/// `from_image` is [`media_info_of`]'s answer, which is the defaults until the
/// card is formatted.
#[must_use]
pub fn media_info_payload(from_image: &[u32; MEDIA_INFO_WORDS]) -> [u32; MEDIA_INFO_PAYLOAD_WORDS] {
    let mut p = [function::STORAGE; MEDIA_INFO_PAYLOAD_WORDS];
    p[1..].copy_from_slice(&DEFAULT_MEDIA_INFO);
    p[4] = (p[4] & 0xFFFF_0000) | (from_image[3] & 0x0000_FFFF);
    p[5] = from_image[4];
    p
}

/// The reply a freshly formatted card gives.
#[must_use]
pub fn default_media_info_payload() -> [u32; MEDIA_INFO_PAYLOAD_WORDS] {
    media_info_payload(&DEFAULT_MEDIA_INFO)
}

/// The media info as it stands in the image's system block, or
/// [`DEFAULT_MEDIA_INFO`] when the block's copy cannot be the card's.
///
/// The BIOS's "Delete All" depends on that fallback: partway through the reset
/// it asks for the media info and builds the new root block from the answer.
/// Passing a half-written root block's save-area word through told the console
/// the card had no save blocks, and it wrote that back under the 0x55 marker —
/// a card that reports "destination is full" forever, read off one on
/// 2026-09-30. The marker alone is not enough to trust the words: that card had
/// it. Flycast fixed the same reset (flycast#98) by testing the total-size
/// field instead, and a card with no save blocks is never one worth reporting,
/// so any of the three sends the defaults. The last one also heals a card the
/// bug already broke on its next "Delete All".
#[must_use]
pub fn media_info_of(image: &[u8; MEMORY_BYTES]) -> [u32; MEDIA_INFO_WORDS] {
    if !is_formatted(image) {
        return DEFAULT_MEDIA_INFO;
    }
    let system = block(image, SYSTEM_BLOCK);
    let at = MEDIA_INFO_WORD_OFFSET * 4;
    let mut words = [0u32; MEDIA_INFO_WORDS];
    for (slot, bytes) in words.iter_mut().zip(system[at..].as_chunks::<4>().0) {
        *slot = u32::from_be_bytes(*bytes);
    }
    // The save blocks are the save-area word's high half.
    if words[0] != DEFAULT_MEDIA_INFO[0] || words[4] >> 16 == 0 {
        return DEFAULT_MEDIA_INFO;
    }
    words
}

/// Two 16-bit fields in one word, each byte-swapped so the console reads them
/// back as `u16`s after its DMA has reversed the word.
pub const fn half_words(high: u16, low: u16) -> u32 {
    (high.swap_bytes() as u32) << 16 | low.swap_bytes() as u32
}

// ---------------------------------------------------------------- formatting --

/// The FAT entry for a free block.
pub const FAT_FREE: u16 = 0xFFFC;
/// The FAT entry that ends a chain, and marks the system and FAT blocks.
pub const FAT_END: u16 = 0xFFFA;

/// Write a blank formatted card into `image`.
///
/// DreamPicoPort seeds its card from `formatted_storage.bin`. Building
/// the same bytes from the constants instead saves embedding 128 KiB of mostly
/// erased blob in a 4 MiB part, and it is testable: the assertions below are the
/// bytes of that very file, read out of it.
///
/// The data area is left `0xFF`, which is both what a real formatted card holds
/// and what an erased flash sector reads as, so seeding a blank region writes
/// only the three blocks that are not erased.
pub fn format_image(image: &mut [u8; MEMORY_BYTES]) {
    image.fill(0xFF);

    // Directory: 13 zeroed blocks below the FAT.
    let dir_top = FILE_INFO_BLOCK as usize;
    let dir_bottom = dir_top + 1 - NUM_FILE_INFO_BLOCKS as usize;
    for block in dir_bottom..=dir_top {
        block_mut(image, block as u16).fill(0);
    }

    // FAT: every block free, except the system and FAT blocks, which are
    // reserved, and the directory, which is one chain running downwards.
    {
        let fat = block_mut(image, FAT_BLOCK);
        for (entry, bytes) in fat.as_chunks_mut::<2>().0.iter_mut().enumerate() {
            let value =
                if entry as u16 == SYSTEM_BLOCK || entry as u16 == FAT_BLOCK || entry == dir_bottom
                {
                    // The system and FAT blocks are reserved, and the directory's
                    // lowest block ends its chain.
                    FAT_END
                } else if (dir_bottom + 1..=dir_top).contains(&entry) {
                    entry as u16 - 1
                } else {
                    FAT_FREE
                };
            *bytes = value.to_le_bytes();
        }
    }

    // System block.
    let system = block_mut(image, SYSTEM_BLOCK);
    system.fill(0);
    system[..16].fill(0x55);
    system[16..24].copy_from_slice(&[0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00]);
    // The date the card claims to have been formatted, as a real one carries it.
    system[48..56].copy_from_slice(&[0x19, 0x99, 0x09, 0x09, 0x00, 0x00, 0x10, 0x00]);
    let at = MEDIA_INFO_WORD_OFFSET * 4;
    for (bytes, word) in system[at..]
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(DEFAULT_MEDIA_INFO)
    {
        *bytes = word.to_be_bytes();
    }
}

/// One block of the image, by number.
#[must_use]
pub fn block(image: &[u8; MEMORY_BYTES], number: u16) -> &[u8; BYTES_PER_BLOCK] {
    let at = number as usize * BYTES_PER_BLOCK;
    image[at..at + BYTES_PER_BLOCK]
        .try_into()
        .expect("a block is BYTES_PER_BLOCK long")
}

/// One block of the image, mutably.
pub fn block_mut(image: &mut [u8; MEMORY_BYTES], number: u16) -> &mut [u8; BYTES_PER_BLOCK] {
    let at = number as usize * BYTES_PER_BLOCK;
    (&mut image[at..at + BYTES_PER_BLOCK])
        .try_into()
        .expect("a block is BYTES_PER_BLOCK long")
}

/// Whether the image looks like a card rather than erased flash. A formatted
/// card's system block opens with sixteen `0x55` bytes.
#[must_use]
pub fn is_formatted(image: &[u8; MEMORY_BYTES]) -> bool {
    is_formatted_system_block(block(image, SYSTEM_BLOCK))
}

/// [`is_formatted`] for the system block alone, so a file on a card can be
/// checked from one block before any of it is loaded.
#[must_use]
pub fn is_formatted_system_block(system: &[u8]) -> bool {
    system.len() >= 16 && system[..16] == [0x55; 16]
}

/// The byte `bytes` are all made of, if it is `0x00` (a file a PC or Pico2Maple
/// extended) or `0xFF` (erased flash). A file that is blank in every chunk, with
/// the same fill throughout, holds nothing and may be formatted over; anything
/// else unformatted is someone's data in a form we do not read.
#[must_use]
pub fn blank_fill(bytes: &[u8]) -> Option<u8> {
    let first = *bytes.first()?;
    ((first == 0x00 || first == 0xFF) && bytes.iter().all(|&b| b == first)).then_some(first)
}

// ---------------------------------------------------------------------- LCD --

/// Words in a `GET_MEMORY_INFO` reply for the LCD function.
pub const LCD_INFO_PAYLOAD_WORDS: usize = 2;

/// The LCD's size, as `GET_MEMORY_INFO` reports it: width and height less one,
/// then the same `0x1002` a real VMU sends.
#[must_use]
pub const fn lcd_info_payload() -> [u32; LCD_INFO_PAYLOAD_WORDS] {
    [
        function::LCD,
        ((LCD_WIDTH as u32 - 1) << 24) | ((LCD_HEIGHT as u32 - 1) << 16) | 0x1002,
    ]
}

/// Unpack a `BLOCK_WRITE` on the LCD function into a framebuffer. Returns false,
/// leaving `out` alone, if the frame is not 48 words.
///
/// Games write the LCD every frame in places, so the caller keeps only the newest
/// frame rather than queueing them.
#[must_use]
pub fn lcd_frame(data: &[u32], out: &mut [u8; LCD_BYTES]) -> bool {
    if data.len() != LCD_WORDS {
        return false;
    }
    for (bytes, word) in out.as_chunks_mut::<4>().0.iter_mut().zip(data) {
        *bytes = word.to_be_bytes();
    }
    true
}

/// How a 192-byte frame is cut for a peer whose ATT MTU cannot carry a whole
/// one: four writes of a row offset then that quarter's 48 bytes.
///
/// The shape is the wire contract's, not a convenience — the two ends tell the
/// two shapes apart by length alone, 192 against 49, so these numbers are not
/// free to drift. It lives here rather than in the BLE code because it is a
/// statement about the frame's rows, and because here it can be tested on the
/// host: every Pulsar in the field negotiates an MTU too small for a whole
/// frame, so this is the path that reaches them, and a bench with an up-to-date
/// Pulsar on both ends never exercises it.
pub const LCD_CHUNKS: usize = 4;
pub const LCD_CHUNK_ROWS: usize = LCD_HEIGHT / LCD_CHUNKS;
pub const LCD_CHUNK_BYTES: usize = LCD_BYTES / LCD_CHUNKS;
/// A chunk on the wire: the row offset byte and the bytes it labels.
pub const LCD_CHUNK_LEN: usize = LCD_CHUNK_BYTES + 1;

/// One of the [`LCD_CHUNKS`] writes a frame is sent as. `i` is 0 to 3; anything
/// else is a caller bug and gives chunk 0's bytes under an out-of-range offset
/// rather than panicking in the middle of a connection.
#[must_use]
pub fn lcd_chunk(frame: &[u8; LCD_BYTES], i: usize) -> [u8; LCD_CHUNK_LEN] {
    let i = i.min(LCD_CHUNKS - 1);
    let mut out = [0u8; LCD_CHUNK_LEN];
    out[0] = (i * LCD_CHUNK_ROWS) as u8;
    out[1..].copy_from_slice(&frame[i * LCD_CHUNK_BYTES..][..LCD_CHUNK_BYTES]);
    out
}

/// Turn a frame 180 degrees, in place of a copy.
///
/// The console writes VMU art already rotated, because a VMU mounts upside down
/// in a Dreamcast controller — see `FrameOrigin::Console`. A Pulsar expects the
/// *unrotated* frame and rotates it itself before putting it on its own Maple
/// wire, so forwarding what came off the bus untouched arrives inverted, as it
/// did on a real console (2026-09-10).
///
/// A 180 degree turn of a 1-bpp row-major frame is not a row shuffle: every
/// pixel maps to `last - i`, which is the byte order reversed *and* the bits
/// within each byte reversed. Doing only one of the two mirrors the art instead
/// of rotating it, which is easy to mistake for correct on a symmetric test
/// pattern — hence the asymmetric case in the tests below.
pub fn rotate_180(frame: &[u8; LCD_BYTES]) -> [u8; LCD_BYTES] {
    let mut out = [0u8; LCD_BYTES];
    for (dst, src) in out.iter_mut().zip(frame.iter().rev()) {
        *dst = src.reverse_bits();
    }
    out
}

// -------------------------------------------------------------------- timer --

/// The timer function's beep, as `SET_CONDITION` carries it.
///
/// The two bytes are a PWM the VMU runs off a 500 kHz clock: `period` is the
/// wrap count and `down` the count at which the output falls, so the tone is
/// `500_000 / (period + 1)` hertz with a high time of `period - down`. Either
/// byte zero is silence. DreamPicoPort's `PassiveBuzzer` is where the 500 kHz
/// comes from. On the MicroSap the rhythm is right; the pitch has not been
/// checked against a reference (2026-09-10).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Beep {
    pub period: u8,
    pub down: u8,
}

/// The clock the VMU's beep PWM counts in.
pub const BEEP_CLOCK_HZ: u32 = 500_000;

impl Beep {
    pub const OFF: Self = Self { period: 0, down: 0 };

    #[must_use]
    pub const fn parse(word: u32) -> Self {
        Self {
            period: (word >> 24) as u8,
            down: (word >> 16) as u8,
        }
    }

    #[must_use]
    pub const fn word(&self) -> u32 {
        (self.period as u32) << 24 | (self.down as u32) << 16
    }

    /// Silence: nothing to sound, or told to stop.
    #[must_use]
    pub const fn is_off(&self) -> bool {
        self.period == 0 || self.down == 0
    }

    /// Counts the output is high in each period.
    #[must_use]
    pub const fn high_count(&self) -> u8 {
        self.period.saturating_sub(self.down)
    }

    /// The tone in hertz, 0 when silent.
    #[must_use]
    pub const fn frequency_hz(&self) -> u32 {
        if self.is_off() {
            0
        } else {
            BEEP_CLOCK_HZ / (self.period as u32 + 1)
        }
    }
}

/// The timer's clock, as its `BLOCK_READ` and `BLOCK_WRITE` carry it: two words
/// of plain binary fields.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DateTime {
    pub year: u16,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    /// 0 is Sunday, as the BIOS counts.
    pub day_of_week: u8,
}

impl DateTime {
    #[must_use]
    pub const fn from_words(words: [u32; 2]) -> Self {
        Self {
            year: (words[0] >> 16) as u16,
            month: (words[0] >> 8) as u8,
            day: words[0] as u8,
            hour: (words[1] >> 24) as u8,
            minute: (words[1] >> 16) as u8,
            second: (words[1] >> 8) as u8,
            day_of_week: words[1] as u8,
        }
    }

    #[must_use]
    pub const fn to_words(&self) -> [u32; 2] {
        [
            (self.year as u32) << 16 | (self.month as u32) << 8 | self.day as u32,
            (self.hour as u32) << 24
                | (self.minute as u32) << 16
                | (self.second as u32) << 8
                | self.day_of_week as u32,
        ]
    }

    /// Payload of the `DATA_TRANSFER` reply to the timer's `BLOCK_READ`.
    #[must_use]
    pub const fn reply_payload(&self) -> [u32; 3] {
        let [date, time] = self.to_words();
        [function::TIMER, date, time]
    }
}

/// The timer's `GET_CONDITION` reply. A real VMU reports its own buttons here and
/// we have none, so every bit is released.
pub const TIMER_CONDITION: [u32; 2] = [function::TIMER, 0xFF00_0000];

// ------------------------------------------------------------------ replies --

/// Encode a `FILE_ERROR` reply carrying one [`file_error`] word.
pub fn file_error_reply(
    host: u8,
    me: u8,
    error: u32,
    out: &mut [u32],
) -> Result<usize, EncodeError> {
    encode(command::FILE_ERROR, host, me, &[error], out)
}

/// Encode the `DEVICE_STATUS` or `ALL_STATUS` reply, for whichever was asked.
/// `None` when the request was neither.
pub fn identity_reply(
    request: &Request<'_>,
    host: u8,
    me: u8,
    out: &mut [u32],
) -> Option<Result<usize, EncodeError>> {
    identity_reply_as(request, host, me, &DEVICE_INFO, &ALL_STATUS, out)
}

/// [`identity_reply`] for a peripheral that is not the stock VMU — sub-slot 2,
/// which answers [`STORAGE_ONLY_DEVICE_INFO`].
pub fn identity_reply_as(
    request: &Request<'_>,
    host: u8,
    me: u8,
    device_info: &[u32],
    all_status: &[u32],
    out: &mut [u32],
) -> Option<Result<usize, EncodeError>> {
    match request {
        Request::DeviceRequest => Some(encode(command::DEVICE_STATUS, host, me, device_info, out)),
        Request::AllStatusRequest => Some(encode(command::ALL_STATUS, host, me, all_status, out)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{address, checksum, decode, frame_word, MAX_TX_WORDS};

    #[test]
    fn identity_advertises_three_functions_highest_first() {
        // Storage | LCD | timer, which KallistiOS reads as 0x0E000000.
        assert_eq!(DEVICE_INFO[0], 0x0000_000E);
        assert_eq!(DEVICE_INFO[1], TIMER_FUNCTION_DATA);
        assert_eq!(DEVICE_INFO[2], LCD_FUNCTION_DATA);
        assert_eq!(DEVICE_INFO[3], STORAGE_FUNCTION_DATA);
        // 48x32 is 192 bytes, six 32-byte blocks, so five in the third byte.
        assert_eq!(LCD_FUNCTION_DATA, 0x0005_1000);
        // 16 units of 32 bytes per block, 4 writes, 1 read, one partition.
        assert_eq!(STORAGE_FUNCTION_DATA, 0x000F_4100);
    }

    #[test]
    fn identity_strings_and_currents_are_a_real_vmus() {
        let mut m = [0u8; ALL_STATUS_WORDS * 4];
        for (chunk, word) in m.as_chunks_mut::<4>().0.iter_mut().zip(ALL_STATUS) {
            *chunk = word.to_be_bytes();
        }
        assert_eq!(m[16], REGION);
        assert_eq!(m[17], DIRECTION);
        assert_eq!(&m[18..18 + PRODUCT_NAME.len()], PRODUCT_NAME.as_bytes());
        assert_eq!(&m[48..48 + LICENCE.len()], LICENCE.as_bytes());
        assert_eq!(&m[112..112 + VERSION.len()], VERSION.as_bytes());
        // 12.4 mA and 13.0 mA in tenths, little-endian in the image.
        assert_eq!(
            DEVICE_INFO[27],
            u32::from_be_bytes([0x7C, 0x00, 0x82, 0x00])
        );
    }

    /// Sub-slot 2 declares storage and nothing else. A stray LCD or timer bit
    /// here would have the console driving two screens off one panel and asking
    /// a card with no battery for the time.
    #[test]
    fn the_second_card_declares_storage_only() {
        assert_eq!(STORAGE_ONLY_IDENTITY.functions, function::STORAGE);
        assert_eq!(
            STORAGE_ONLY_IDENTITY.function_data,
            [STORAGE_FUNCTION_DATA, 0, 0],
            "storage is the only function, so it takes slot 0"
        );
        // Word 0 is the function mask, word 1 its detail, as the console reads
        // them back.
        assert_eq!(STORAGE_ONLY_DEVICE_INFO[0], function::STORAGE);
        assert_eq!(STORAGE_ONLY_DEVICE_INFO[1], STORAGE_FUNCTION_DATA);
        assert_eq!(STORAGE_ONLY_DEVICE_INFO[2], 0);
        assert_eq!(STORAGE_ONLY_DEVICE_INFO[3], 0);
        // Everything that is not the function block is a real VMU's, so the
        // BIOS shows a memory card and not an unknown device.
        assert_eq!(&STORAGE_ONLY_DEVICE_INFO[4..], &DEVICE_INFO[4..]);
        assert_eq!(&STORAGE_ONLY_ALL_STATUS[4..], &ALL_STATUS[4..]);
    }

    #[test]
    fn the_second_card_answers_identity_requests_with_its_own_block() {
        let mut out = [0u32; MAX_TX_WORDS];
        let n = identity_reply_as(
            &Request::DeviceRequest,
            address::HOST_A,
            SUB_SLOT_2,
            &STORAGE_ONLY_DEVICE_INFO,
            &STORAGE_ONLY_ALL_STATUS,
            &mut out,
        )
        .expect("a DEVICE_REQUEST is an identity request")
        .expect("the buffer is sized for the longest frame");
        let rx = decoded_reply(&out, n);
        let frame = decode(&rx[..n - 1]).expect("our own encoding decodes");
        assert_eq!(frame.header.command, command::DEVICE_STATUS);
        assert_eq!(frame.header.sender, SUB_SLOT_2);
        assert_eq!(frame.payload, &STORAGE_ONLY_DEVICE_INFO[..]);
        assert_eq!(frame.payload[0], function::STORAGE);

        // And sub-slot 1 still answers the whole VMU, unchanged.
        let mut out1 = [0u32; MAX_TX_WORDS];
        let n1 = identity_reply(
            &Request::DeviceRequest,
            address::HOST_A,
            SUB_SLOT_1,
            &mut out1,
        )
        .expect("an identity request")
        .expect("encodes");
        let rx1 = decoded_reply(&out1, n1);
        let f1 = decode(&rx1[..n1 - 1]).expect("decodes");
        assert_eq!(
            f1.payload[0],
            function::STORAGE | function::LCD | function::TIMER
        );
    }

    #[test]
    fn location_round_trips_and_classifies_phases() {
        let l = Location {
            partition: 0,
            phase: 2,
            block: 200,
        };
        assert_eq!(l.word(), 0x0002_00C8);
        assert_eq!(Location::parse(l.word()), l);
        assert!(l.is_write_phase() && !l.is_read() && !l.is_commit());
        assert_eq!(l.phase_offset(), 256);

        let read = Location::parse(0x0000_00FF);
        assert!(read.is_read() && read.is_write_phase());
        let commit = Location::parse(0x0004_00FF);
        assert!(commit.is_commit() && !commit.is_write_phase());
        // One past the last block is nothing at all.
        let past = Location::parse(u32::from(NUM_BLOCKS));
        assert!(!past.block_in_range() && !past.is_read() && !past.is_commit());
    }

    #[test]
    fn a_block_read_carries_the_image_bytes_word_reversed() {
        let mut block = [0u8; BYTES_PER_BLOCK];
        block[..8].copy_from_slice(b"SAVEDATA");
        let location = Location {
            partition: 0,
            phase: 0,
            block: 7,
        };
        let mut payload = [0u32; BLOCK_READ_PAYLOAD_WORDS];
        block_read_payload(location, &block, &mut payload);
        assert_eq!(payload[0], function::STORAGE);
        assert_eq!(payload[1], 0x0000_0007);
        // The console's DMA reverses each word, so "SAVE" lands back in order.
        assert_eq!(payload[2].to_be_bytes(), *b"SAVE");
        assert_eq!(payload[3].to_be_bytes(), *b"DATA");
        assert_eq!(payload.len(), 130);
    }

    #[test]
    fn the_four_write_phases_fill_the_staging_block() {
        let mut staging = [0u8; BYTES_PER_BLOCK];
        for phase in 0..WRITES_PER_BLOCK {
            let data = [u32::from_be_bytes([phase; 4]); WORDS_PER_WRITE];
            let location = Location {
                partition: 0,
                phase,
                block: 3,
            };
            assert!(stage_block_write(location, &data, &mut staging));
        }
        assert_eq!(staging[0], 0);
        assert_eq!(staging[BYTES_PER_WRITE], 1);
        assert_eq!(staging[2 * BYTES_PER_WRITE], 2);
        assert_eq!(staging[BYTES_PER_BLOCK - 1], 3);
    }

    #[test]
    fn a_short_phase_or_the_commit_phase_stages_nothing() {
        let mut staging = [0xAAu8; BYTES_PER_BLOCK];
        let location = Location {
            partition: 0,
            phase: 0,
            block: 3,
        };
        // The console never sends a short phase; if it does we must not write a
        // partial block, because the commit would then flush half-stale bytes.
        assert!(!stage_block_write(location, &[0u32; 4], &mut staging));
        let commit = Location {
            phase: WRITES_PER_BLOCK,
            ..location
        };
        assert!(!stage_block_write(
            commit,
            &[0u32; WORDS_PER_WRITE],
            &mut staging
        ));
        assert!(staging.iter().all(|&b| b == 0xAA));
    }

    /// One write phase carrying `fill` in every byte.
    fn phase(block: u16, phase: u8, fill: u8) -> (Location, [u32; WORDS_PER_WRITE]) {
        (
            Location {
                partition: 0,
                phase,
                block,
            },
            [u32::from_be_bytes([fill; 4]); WORDS_PER_WRITE],
        )
    }

    fn commit_at(block: u16) -> Location {
        Location {
            partition: 0,
            phase: WRITES_PER_BLOCK,
            block,
        }
    }

    #[test]
    fn a_commit_needs_every_phase() {
        let mut staging = BlockStaging::new();
        // Phase 2 goes missing, which is what a dropped frame looks like.
        for ph in [0, 1, 3] {
            let (loc, data) = phase(7, ph, 0xC0 | ph);
            assert!(staging.stage(loc, &data));
        }
        // Committing here would write 128 bytes of zeros into the middle of a
        // save and answer ACK.
        assert!(staging.commit(commit_at(7)).is_none());

        // The refusal keeps the staging, so the resent phase completes it.
        let (loc, data) = phase(7, 2, 0xC2);
        assert!(staging.stage(loc, &data));
        let block = staging.commit(commit_at(7)).expect("all four phases in");
        assert_eq!(block[0], 0xC0);
        assert_eq!(block[BYTES_PER_WRITE], 0xC1);
        assert_eq!(block[2 * BYTES_PER_WRITE], 0xC2);
        assert_eq!(block[3 * BYTES_PER_WRITE], 0xC3);
    }

    #[test]
    fn a_commit_is_spent_once() {
        let mut staging = BlockStaging::new();
        for ph in 0..WRITES_PER_BLOCK {
            let (loc, data) = phase(9, ph, 0x11);
            assert!(staging.stage(loc, &data));
        }
        assert!(staging.commit(commit_at(9)).is_some());
        // A repeated commit must not write the same bytes again as if they were
        // fresh: the phases are gone with the first one.
        assert!(staging.commit(commit_at(9)).is_none());
    }

    #[test]
    fn a_commit_for_another_block_is_refused() {
        let mut staging = BlockStaging::new();
        for ph in 0..WRITES_PER_BLOCK {
            let (loc, data) = phase(4, ph, 0x22);
            assert!(staging.stage(loc, &data));
        }
        assert!(staging.commit(commit_at(5)).is_none());
        assert!(staging.commit(commit_at(4)).is_some());
    }

    #[test]
    fn changing_block_mid_write_drops_what_was_staged() {
        let mut staging = BlockStaging::new();
        for ph in [0, 1] {
            let (loc, data) = phase(1, ph, 0x33);
            assert!(staging.stage(loc, &data));
        }
        // The console moved on. Block 2 has one phase, so it cannot commit, and
        // block 1's two phases must not count towards it.
        let (loc, data) = phase(2, 0, 0x44);
        assert!(staging.stage(loc, &data));
        assert!(staging.commit(commit_at(2)).is_none());
        assert!(staging.commit(commit_at(1)).is_none());
    }

    #[test]
    fn a_refused_phase_stages_nothing_and_cannot_commit() {
        let mut staging = BlockStaging::new();
        for ph in 0..WRITES_PER_BLOCK {
            let (loc, data) = phase(6, ph, 0x55);
            assert!(staging.stage(loc, &data));
        }
        // A short payload for a block already staged: the phase is refused and
        // takes the staging with it, so nothing half-formed can commit.
        let loc = Location {
            partition: 0,
            phase: 1,
            block: 6,
        };
        assert!(!staging.stage(loc, &[0u32; 2]));
        assert!(staging.commit(commit_at(6)).is_none());
    }

    #[test]
    fn media_info_points_at_the_filesystem_the_bios_expects() {
        let info = default_media_info_payload();
        assert_eq!(info[0], function::STORAGE);
        // Each half is byte-swapped so the console reads 255, then 0.
        assert_eq!(info[1], half_words(255, 0));
        assert_eq!(info[1], 0xFF00_0000);
        assert_eq!(info[2], half_words(SYSTEM_BLOCK, FAT_BLOCK));
        assert_eq!(info[5], half_words(NUM_SAVE_AREA_BLOCKS, SAVE_AREA_BLOCK));
        assert_eq!(info[6], 0x0000_8000);
        // A game that has claimed a different save area is reported as it is,
        // and so is the volume field's low half; the geometry is not.
        let mut claimed = DEFAULT_MEDIA_INFO;
        claimed[3] = 0x0000_1234;
        claimed[4] = half_words(1, SAVE_AREA_BLOCK);
        claimed[0] = 0;
        let p = media_info_payload(&claimed);
        assert_eq!(p[5], half_words(1, SAVE_AREA_BLOCK));
        assert_eq!(p[4], half_words(NUM_FILE_INFO_BLOCKS, 0) | 0x1234);
        assert_eq!(
            p[1], DEFAULT_MEDIA_INFO[0],
            "geometry is never from the card"
        );
    }

    #[test]
    fn an_unformatted_root_block_answers_the_rom_defaults() {
        // Mid-"Delete All": the root block has lost its 0x55 marker and its
        // media info is zeroed. The console must still be told 200 save blocks.
        let mut image = [0u8; MEMORY_BYTES];
        format_image(&mut image);
        block_mut(&mut image, SYSTEM_BLOCK).fill(0);
        assert!(!is_formatted(&image));
        assert_eq!(media_info_of(&image), DEFAULT_MEDIA_INFO);
        assert_eq!(
            media_info_payload(&media_info_of(&image)),
            default_media_info_payload()
        );

        // Erased flash reads the same way.
        assert_eq!(media_info_of(&[0xFF; MEMORY_BYTES]), DEFAULT_MEDIA_INFO);

        // The card read off the dongle after a BIOS "Delete All": the marker
        // is there, the FAT and directory are sound, and the save-area word at
        // 0x50 is zero. It must report 200 save blocks, not none.
        format_image(&mut image);
        let save_area = MEDIA_INFO_WORD_OFFSET * 4 + 4 * 4;
        block_mut(&mut image, SYSTEM_BLOCK)[save_area..save_area + 4].fill(0);
        assert!(is_formatted(&image));
        assert_eq!(media_info_of(&image), DEFAULT_MEDIA_INFO);

        // A marker over a zeroed media info, which Flycast's fix tests for.
        format_image(&mut image);
        let info = MEDIA_INFO_WORD_OFFSET * 4;
        block_mut(&mut image, SYSTEM_BLOCK)[info..info + 24].fill(0);
        assert_eq!(media_info_of(&image), DEFAULT_MEDIA_INFO);

        // Once formatted, the card's own save-area word is reported again.
        format_image(&mut image);
        block_mut(&mut image, SYSTEM_BLOCK)[save_area..save_area + 4]
            .copy_from_slice(&half_words(1, SAVE_AREA_BLOCK).to_be_bytes());
        assert_eq!(
            media_info_payload(&media_info_of(&image))[5],
            half_words(1, SAVE_AREA_BLOCK)
        );
    }

    #[test]
    fn only_all_zero_or_all_ones_is_blank() {
        let mut image = [0u8; MEMORY_BYTES];
        assert_eq!(blank_fill(&image), Some(0x00));
        image.fill(0xFF);
        assert_eq!(blank_fill(&image), Some(0xFF));
        image[MEMORY_BYTES - 1] = 0x00;
        assert_eq!(blank_fill(&image), None);
        image.fill(0x55);
        assert_eq!(blank_fill(&image), None);
        assert_eq!(blank_fill(&[]), None);
        format_image(&mut image);
        assert_eq!(blank_fill(&image), None);
        assert!(is_formatted_system_block(block(&image, SYSTEM_BLOCK)));
        assert!(!is_formatted_system_block(&[0x55; 15]));
    }

    /// The assertions here are bytes read out of DreamPicoPort's
    /// `formatted_storage.bin`, a card a real Dreamcast has managed saves on.
    #[test]
    fn formatting_reproduces_a_real_formatted_card() {
        let mut image = [0u8; MEMORY_BYTES];
        format_image(&mut image);
        assert!(is_formatted(&image));

        let system = block(&image, SYSTEM_BLOCK);
        assert_eq!(&system[..16], &[0x55; 16]);
        assert_eq!(
            &system[16..24],
            &[0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00]
        );
        assert_eq!(
            &system[48..56],
            &[0x19, 0x99, 0x09, 0x09, 0x00, 0x00, 0x10, 0x00]
        );
        // The media info, verbatim from the file at block 255 offset 64.
        assert_eq!(
            &system[64..96],
            &[
                0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0xFE, 0x00, 0x01, 0x00, 0xFD, 0x00, 0x0D, 0x00,
                0x00, 0x00, 0xC8, 0x00, 0x1F, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0x00, 0x00,
            ]
        );

        // The FAT's last sixteen entries, verbatim from the file.
        let fat = block(&image, FAT_BLOCK);
        assert_eq!(
            &fat[480..512],
            &[
                0xFC, 0xFF, 0xFA, 0xFF, 0xF1, 0x00, 0xF2, 0x00, 0xF3, 0x00, 0xF4, 0x00, 0xF5, 0x00,
                0xF6, 0x00, 0xF7, 0x00, 0xF8, 0x00, 0xF9, 0x00, 0xFA, 0x00, 0xFB, 0x00, 0xFC, 0x00,
                0xFA, 0xFF, 0xFA, 0xFF,
            ]
        );
        // Every save-area block is free.
        assert_eq!(&fat[..4], &[0xFC, 0xFF, 0xFC, 0xFF]);
        // The directory is thirteen zeroed blocks, 241 to 253.
        assert!(block(&image, FILE_INFO_BLOCK).iter().all(|&b| b == 0));
        assert!(block(&image, 241).iter().all(|&b| b == 0));
        // The data area is erased, which is also what blank flash reads as.
        assert!(block(&image, 0).iter().all(|&b| b == 0xFF));
        assert!(!is_formatted(&[0xFF; MEMORY_BYTES]));
    }

    /// The first 88 bytes of a formatted card's root block (255) in **image
    /// order** — the block-byte contract, which the Pulsar firmware's own
    /// tests pin identically.
    ///
    /// The same bytes `formatting_reproduces_a_real_formatted_card` reads out
    /// of `DreamPicoPort`'s `formatted_storage.bin`, written out again here so
    /// the fixture the two repositories share is one literal table rather than
    /// a rule each side applies to its own constants.
    const ROOT_IMAGE: [u8; 0x58] = [
        0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, // 0x00
        0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, // 0x08
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, // 0x10  formatted
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x18
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x20
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x28
        0x19, 0x99, 0x09, 0x09, 0x00, 0x00, 0x10, 0x00, // 0x30  1999-09-09
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x38
        0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0xFE, 0x00, // 0x40  blocks-1; system, FAT
        0x01, 0x00, 0xFD, 0x00, 0x0D, 0x00, 0x00, 0x00, // 0x48  FAT count, dir; dir size
        0xC8, 0x00, 0x1F, 0x00, 0x00, 0x00, 0x80, 0x00, // 0x50  user blocks, save area
    ];

    /// The same 88 bytes as they go onto the wire — each word backwards,
    /// because a Maple word is sent least-significant byte first. This is what
    /// the Pulsar's capture decodes, and what it turns back into
    /// `ROOT_IMAGE`.
    const ROOT_WIRE: [u8; 0x58] = [
        0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, // 0x00
        0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, // 0x08
        0xFF, 0xFF, 0xFF, 0x01, 0x00, 0x00, 0x00, 0xFF, // 0x10
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x18
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x20
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x28
        0x09, 0x09, 0x99, 0x19, 0x00, 0x10, 0x00, 0x00, // 0x30
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // 0x38
        0x00, 0x00, 0x00, 0xFF, 0x00, 0xFE, 0x00, 0xFF, // 0x40
        0x00, 0xFD, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0D, // 0x48
        0x00, 0x1F, 0x00, 0xC8, 0x00, 0x80, 0x00, 0x00, // 0x50
    ];

    /// The block-byte contract (agreed with the Pulsar firmware, 2026-09-18):
    /// **everything above the wire carries image order.**
    ///
    /// The card's own reply is `ROOT_WIRE`; this side's image, and the `81 DATA`
    /// payload the Pulsar notifies, are `ROOT_IMAGE`. The test walks it the way
    /// the dongle does when it serves the console: image bytes in,
    /// `block_read_payload`'s words out, and those words onto the wire low byte
    /// first.
    #[test]
    fn a_block_goes_onto_the_wire_with_each_word_backwards() {
        let mut image = [0u8; MEMORY_BYTES];
        format_image(&mut image);
        let system = block(&image, SYSTEM_BLOCK);
        assert_eq!(&system[..ROOT_IMAGE.len()], &ROOT_IMAGE);

        let mut payload = [0u32; BLOCK_READ_PAYLOAD_WORDS];
        block_read_payload(
            Location {
                partition: 0,
                phase: 0,
                block: SYSTEM_BLOCK,
            },
            system,
            &mut payload,
        );
        assert_eq!(payload[0], function::STORAGE);

        let mut wire = [0u8; BYTES_PER_BLOCK];
        for (bytes, word) in wire.as_chunks_mut::<4>().0.iter_mut().zip(&payload[2..]) {
            *bytes = word.to_le_bytes();
        }
        assert_eq!(&wire[..ROOT_WIRE.len()], &ROOT_WIRE);

        // And the fixture is only worth having because the two differ: the
        // 0x55 run and the zero tail read the same either way.
        assert_ne!(ROOT_IMAGE, ROOT_WIRE);
    }

    #[test]
    fn an_lcd_frame_is_forty_eight_words_of_framebuffer() {
        let mut data = [0u32; LCD_WORDS];
        data[0] = u32::from_be_bytes([0x81, 0x42, 0x24, 0x18]);
        let mut frame = [0u8; LCD_BYTES];
        assert!(lcd_frame(&data, &mut frame));
        assert_eq!(&frame[..4], &[0x81, 0x42, 0x24, 0x18]);
        assert_eq!(frame.len(), 192);
        // A truncated frame is dropped rather than drawn half-updated.
        let mut untouched = [0xFFu8; LCD_BYTES];
        assert!(!lcd_frame(&data[..4], &mut untouched));
        assert!(untouched.iter().all(|&b| b == 0xFF));
    }

    #[test]
    fn lcd_info_reports_forty_eight_by_thirty_two() {
        assert_eq!(lcd_info_payload(), [function::LCD, 0x2F1F_1002]);
    }

    #[test]
    fn a_beep_round_trips_and_zero_is_silence() {
        let b = Beep {
            period: 0x2E,
            down: 0x0A,
        };
        assert_eq!(Beep::parse(b.word()), b);
        assert!(!b.is_off());
        // 500 kHz over 47 counts, high for 36 of them.
        assert_eq!(b.frequency_hz(), 500_000 / 47);
        assert_eq!(b.high_count(), 0x2E - 0x0A);
        assert!(Beep::OFF.is_off());
        assert!(Beep::parse(0).is_off());
        assert_eq!(Beep::OFF.frequency_hz(), 0);
        // Either byte zero is silence, which is how DreamPicoPort reads it too.
        assert!(Beep {
            period: 0x2E,
            down: 0
        }
        .is_off());
    }

    #[test]
    fn the_clock_round_trips() {
        let t = DateTime {
            year: 1999,
            month: 9,
            day: 9,
            hour: 23,
            minute: 59,
            second: 58,
            day_of_week: 4,
        };
        assert_eq!(DateTime::from_words(t.to_words()), t);
        assert_eq!(t.to_words()[0], 0x07CF_0909);
        assert_eq!(t.reply_payload()[0], function::TIMER);
    }

    /// Frame a host request to the VMU the way the receiver hands it over.
    struct Received {
        words: [u32; 64],
        len: usize,
    }

    fn request_of(cmd: u8, payload: &[u32]) -> Received {
        let mut words = [0u32; 64];
        words[0] = frame_word(cmd, SUB_SLOT_1, address::HOST_A, payload.len() as u8);
        words[1..1 + payload.len()].copy_from_slice(payload);
        words[1 + payload.len()] = u32::from(checksum(&words[..1 + payload.len()]));
        Received {
            words,
            len: 2 + payload.len(),
        }
    }

    #[test]
    fn requests_decode_to_their_functions_and_locations() {
        let w = request_of(command::DEVICE_REQUEST, &[]);
        let f = decode(&w.words[..w.len]).unwrap();
        assert_eq!(Request::parse(&f), Request::DeviceRequest);

        let w = request_of(command::BLOCK_READ, &[function::STORAGE, 0x0000_0042]);
        let f = decode(&w.words[..w.len]).unwrap();
        assert_eq!(
            Request::parse(&f),
            Request::BlockRead {
                function: function::STORAGE,
                location: Location {
                    partition: 0,
                    phase: 0,
                    block: 0x42
                },
            }
        );

        let w = request_of(command::GET_LAST_ERROR, &[function::STORAGE, 0x0004_0042]);
        let f = decode(&w.words[..w.len]).unwrap();
        let Request::Commit { location, .. } = Request::parse(&f) else {
            panic!("GET_LAST_ERROR is the commit");
        };
        assert!(location.is_commit());

        let w = request_of(command::SET_CONDITION, &[function::TIMER, 0x2E0A_0000]);
        let f = decode(&w.words[..w.len]).unwrap();
        let Request::SetCondition { data, .. } = Request::parse(&f) else {
            panic!("the beep arrives as SET_CONDITION");
        };
        assert_eq!(Beep::parse(data[0]).period, 0x2E);

        // A block command with no location word is not actionable.
        let w = request_of(command::BLOCK_WRITE, &[function::LCD]);
        let f = decode(&w.words[..w.len]).unwrap();
        assert_eq!(Request::parse(&f), Request::Unsupported);
    }

    /// Undo what the wire and the PIO receiver do to an encoded reply.
    fn decoded_reply(out: &[u32], n: usize) -> [u32; MAX_TX_WORDS] {
        let mut rx = [0u32; MAX_TX_WORDS];
        for (slot, word) in rx.iter_mut().zip(&out[1..n]) {
            *slot = word.swap_bytes();
        }
        rx
    }

    #[test]
    fn a_block_read_reply_fits_the_transmit_buffer() {
        let block = [0x5Au8; BYTES_PER_BLOCK];
        let mut payload = [0u32; BLOCK_READ_PAYLOAD_WORDS];
        block_read_payload(Location::default(), &block, &mut payload);
        let mut out = [0u32; MAX_TX_WORDS];
        let n = encode(
            command::DATA_TRANSFER,
            address::HOST_A,
            SUB_SLOT_1,
            &payload,
            &mut out,
        )
        .expect("a 130-word payload is inside the 255-word limit");
        assert_eq!(n, 3 + BLOCK_READ_PAYLOAD_WORDS);

        let rx = decoded_reply(&out, n);
        let frame = decode(&rx[..n - 1]).expect("the reply decodes");
        assert_eq!(frame.header.command, command::DATA_TRANSFER);
        assert_eq!(frame.payload.len(), BLOCK_READ_PAYLOAD_WORDS);
        assert_eq!(frame.payload[2].to_be_bytes(), [0x5A; 4]);
    }

    #[test]
    fn a_file_error_carries_one_word() {
        let mut out = [0u32; MAX_TX_WORDS];
        let n = file_error_reply(
            address::HOST_A,
            SUB_SLOT_1,
            file_error::OUT_OF_RANGE,
            &mut out,
        )
        .unwrap();
        assert_eq!(n, 4);
        let rx = decoded_reply(&out, n);
        let frame = decode(&rx[..n - 1]).unwrap();
        assert_eq!(frame.header.command, command::FILE_ERROR);
        assert_eq!(frame.payload, &[file_error::OUT_OF_RANGE]);
    }

    #[test]
    fn the_identity_reply_answers_only_identity_requests() {
        let mut out = [0u32; MAX_TX_WORDS];
        let n = identity_reply(
            &Request::DeviceRequest,
            address::HOST_A,
            SUB_SLOT_1,
            &mut out,
        )
        .expect("DEVICE_REQUEST is answered")
        .unwrap();
        let rx = decoded_reply(&out, n);
        let frame = decode(&rx[..n - 1]).unwrap();
        assert_eq!(frame.header.command, command::DEVICE_STATUS);
        assert_eq!(frame.header.sender, SUB_SLOT_1);
        assert_eq!(frame.payload, &DEVICE_INFO[..]);
        assert!(identity_reply(
            &Request::GetCondition {
                function: function::TIMER
            },
            address::HOST_A,
            SUB_SLOT_1,
            &mut out
        )
        .is_none());
    }

    // -- LCD chunking, the shape every fielded Pulsar receives ----------------

    /// A frame whose every byte is distinct mod 256, so a chunk taken from the
    /// wrong offset cannot accidentally match the right one.
    fn ramp_frame() -> [u8; LCD_BYTES] {
        let mut f = [0u8; LCD_BYTES];
        for (i, b) in f.iter_mut().enumerate() {
            *b = (i % 256) as u8;
        }
        f
    }

    #[test]
    fn lcd_chunks_are_four_writes_of_forty_nine_bytes() {
        assert_eq!(LCD_CHUNKS, 4);
        assert_eq!(LCD_CHUNK_LEN, 49);
        // Length alone tells the two shapes apart on the wire, so they must not
        // collide as the frame or the geometry changes.
        assert_ne!(LCD_CHUNK_LEN, LCD_BYTES);
        assert_eq!(LCD_CHUNK_BYTES * LCD_CHUNKS, LCD_BYTES);
    }

    #[test]
    fn lcd_chunk_row_offsets_are_zero_eight_sixteen_twenty_four() {
        let f = ramp_frame();
        let offsets = [0, 1, 2, 3].map(|i| lcd_chunk(&f, i)[0]);
        assert_eq!(offsets, [0, 8, 16, 24]);
    }

    #[test]
    fn lcd_chunk_carries_its_own_quarter() {
        let f = ramp_frame();
        for i in 0..LCD_CHUNKS {
            let c = lcd_chunk(&f, i);
            assert_eq!(&c[1..], &f[i * LCD_CHUNK_BYTES..][..LCD_CHUNK_BYTES]);
        }
    }

    #[test]
    fn lcd_chunks_reassemble_into_the_frame() {
        let f = ramp_frame();
        // What the receiver does: place each quarter by its row offset.
        let mut back = [0u8; LCD_BYTES];
        for i in 0..LCD_CHUNKS {
            let c = lcd_chunk(&f, i);
            let row = usize::from(c[0]);
            let at = row / LCD_CHUNK_ROWS * LCD_CHUNK_BYTES;
            back[at..at + LCD_CHUNK_BYTES].copy_from_slice(&c[1..]);
        }
        assert_eq!(back, f);
    }

    #[test]
    fn lcd_chunk_out_of_range_does_not_panic() {
        let f = ramp_frame();
        assert_eq!(lcd_chunk(&f, 9), lcd_chunk(&f, LCD_CHUNKS - 1));
    }
}

#[cfg(test)]
mod rotate_tests {
    use super::*;

    /// The property that matters: pixel `i` becomes pixel `last - i`.
    fn get(frame: &[u8; LCD_BYTES], i: usize) -> bool {
        frame[i / 8] & (0x80 >> (i % 8)) != 0
    }

    #[test]
    fn maps_every_pixel_to_its_opposite() {
        let mut frame = [0u8; LCD_BYTES];
        // A deterministic, thoroughly asymmetric fill.
        for (i, b) in frame.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(37).wrapping_add(11);
        }
        let out = rotate_180(&frame);
        let last = LCD_WIDTH * LCD_HEIGHT - 1;
        for i in 0..=last {
            assert_eq!(get(&out, i), get(&frame, last - i), "pixel {i}");
        }
    }

    #[test]
    fn is_its_own_inverse() {
        let mut frame = [0u8; LCD_BYTES];
        for (i, b) in frame.iter_mut().enumerate() {
            *b = (i as u8) ^ 0x5A;
        }
        assert_eq!(rotate_180(&rotate_180(&frame)), frame);
    }

    #[test]
    fn a_single_corner_pixel_crosses_to_the_far_corner() {
        // Top-left only. A byte-reverse alone would leave this in the top-right
        // byte with the wrong bit set, so this is the case that catches a
        // half-done rotation.
        let mut frame = [0u8; LCD_BYTES];
        frame[0] = 0x80;
        let out = rotate_180(&frame);
        assert_eq!(
            out[LCD_BYTES - 1],
            0x01,
            "must land in the bottom-right bit"
        );
        assert!(out[..LCD_BYTES - 1].iter().all(|&b| b == 0));
    }

    #[test]
    fn blank_and_full_are_unchanged() {
        assert_eq!(rotate_180(&[0x00; LCD_BYTES]), [0x00; LCD_BYTES]);
        assert_eq!(rotate_180(&[0xFF; LCD_BYTES]), [0xFF; LCD_BYTES]);
    }
}
