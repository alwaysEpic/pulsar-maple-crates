// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Maple Bus frame codec, shared by the firmware and its host tests.
//!
//! Everything here is pure: frame header, XOR checksum, the word stream the PIO
//! transmitter consumes and the word stream the PIO receiver produces, plus the
//! controller's identity block and condition words. Nothing touches hardware.
//!
//! # Word order
//!
//! A Maple frame is a sequence of 32-bit words sent least-significant byte first,
//! each byte most-significant bit first, followed by one checksum byte. "Natural"
//! words below are those `u32` values: the frame word is
//! `command << 24 | recipient << 16 | sender << 8 | len`, so `len` is the first
//! byte on the wire.
//!
//! The console's Maple DMA lands each word in memory byte-reversed relative to the
//! wire, which is why KallistiOS sees the controller function code as
//! `0x01000000` and why byte fields such as the product name read correctly in
//! memory but scrambled per word on the wire. [`controller::DEVICE_INFO`] is built
//! from that memory image so the strings arrive the way the BIOS expects.

#![no_std]
#![deny(unsafe_code)]

pub mod banks;
pub mod controller;
pub mod crumb;
pub mod fat;
pub mod identity;
pub mod keyboard;
pub mod layout;
pub mod progress;
pub mod screen;
pub mod vibration;
pub mod vmu;
pub mod vmu_card;
pub mod vmu_files;
pub mod vmu_link;
pub mod vmu_link_io;
pub mod vmu_queue;

/// Command codes (frame word byte 3).
pub mod command {
    pub const DEVICE_REQUEST: u8 = 0x01;
    pub const ALL_STATUS_REQUEST: u8 = 0x02;
    pub const RESET: u8 = 0x03;
    pub const SHUTDOWN: u8 = 0x04;
    pub const DEVICE_STATUS: u8 = 0x05;
    pub const ALL_STATUS: u8 = 0x06;
    pub const ACK: u8 = 0x07;
    pub const DATA_TRANSFER: u8 = 0x08;
    pub const GET_CONDITION: u8 = 0x09;
    pub const GET_MEMORY_INFO: u8 = 0x0A;
    pub const BLOCK_READ: u8 = 0x0B;
    pub const BLOCK_WRITE: u8 = 0x0C;
    pub const GET_LAST_ERROR: u8 = 0x0D;
    pub const SET_CONDITION: u8 = 0x0E;
    /// The LCD function's error reply.
    pub const LCD_ERROR: u8 = 0xFA;
    /// The storage function's error reply; the payload word says which error.
    pub const FILE_ERROR: u8 = 0xFB;
    pub const RESEND_REQUEST: u8 = 0xFC;
    pub const UNKNOWN_COMMAND: u8 = 0xFD;
    pub const FUNCTION_NOT_SUPPORTED: u8 = 0xFE;
}

/// Bus addresses. Bits 7-6 are the port, bit 5 marks the main peripheral, bits
/// 4-0 are the sub-peripheral slots it reports as attached.
pub mod address {
    /// The console, port A.
    pub const HOST_A: u8 = 0x00;
    /// The main peripheral on port A: us.
    pub const PORT_A_MAIN: u8 = 0x20;
    pub const PORT_MASK: u8 = 0xC0;
    pub const MAIN_BIT: u8 = 0x20;
    pub const SUB_MASK: u8 = 0x1F;
}

/// Function codes (device-info word 0 and the first payload word of most requests).
pub mod function {
    pub const CONTROLLER: u32 = 0x0000_0001;
    pub const STORAGE: u32 = 0x0000_0002;
    pub const LCD: u32 = 0x0000_0004;
    pub const TIMER: u32 = 0x0000_0008;
    pub const KEYBOARD: u32 = 0x0000_0040;
    pub const VIBRATION: u32 = 0x0000_0100;
}

/// Longest payload a frame can carry (the length byte).
pub const MAX_PAYLOAD_WORDS: usize = 255;
/// Received words: frame word, payload, checksum word.
pub const MAX_RX_WORDS: usize = 1 + MAX_PAYLOAD_WORDS + 1;
/// Transmit stream: bit count, frame word, payload, checksum word.
pub const MAX_TX_WORDS: usize = 1 + MAX_RX_WORDS;

/// Frame word from its fields.
#[must_use]
pub const fn frame_word(command: u8, recipient: u8, sender: u8, len: u8) -> u32 {
    (command as u32) << 24 | (recipient as u32) << 16 | (sender as u32) << 8 | len as u32
}

/// The four header fields of a frame word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    pub command: u8,
    pub recipient: u8,
    pub sender: u8,
    pub len: u8,
}

impl Header {
    #[must_use]
    pub const fn parse(word: u32) -> Self {
        Self {
            command: (word >> 24) as u8,
            recipient: (word >> 16) as u8,
            sender: (word >> 8) as u8,
            len: word as u8,
        }
    }

    #[must_use]
    pub const fn word(&self) -> u32 {
        frame_word(self.command, self.recipient, self.sender, self.len)
    }
}

/// XOR of every byte of every word: the Maple checksum.
#[must_use]
pub fn checksum(words: &[u32]) -> u8 {
    let x = words.iter().fold(0u32, |acc, w| acc ^ w);
    (x ^ (x >> 8) ^ (x >> 16) ^ (x >> 24)) as u8
}

/// A decoded frame borrowing the receive buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    pub header: Header,
    /// Exactly `header.len` words.
    pub payload: &'a [u32],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// Fewer than a frame word and a checksum word.
    TooShort,
    /// The length byte promises more words than arrived.
    Truncated,
    /// The checksum byte does not match.
    Checksum,
}

/// Convert a word as the PIO receiver pushes it (first wire byte in the top
/// byte) to its natural value.
#[must_use]
pub const fn rx_word(raw: u32) -> u32 {
    raw.swap_bytes()
}

/// Decode a received frame. `words` are natural words: the frame word, the
/// payload, and finally the checksum word whose low byte is the checksum (the
/// receiver pads the byte to a word). Extra words beyond the length byte are
/// tolerated, as long as the checksum still covers them.
pub fn decode(words: &[u32]) -> Result<Frame<'_>, DecodeError> {
    if words.len() < 2 {
        return Err(DecodeError::TooShort);
    }
    let (body, crc) = words.split_at(words.len() - 1);
    let header = Header::parse(body[0]);
    let len = header.len as usize;
    if body.len() - 1 < len {
        return Err(DecodeError::Truncated);
    }
    if checksum(body) != crc[0] as u8 {
        return Err(DecodeError::Checksum);
    }
    Ok(Frame {
        header,
        payload: &body[1..1 + len],
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncodeError {
    /// More than 255 payload words.
    PayloadTooLong,
    /// The output buffer is smaller than the stream.
    BufferTooSmall,
}

/// Build the transmit stream for one frame.
///
/// The stream is what the PIO transmitter consumes: the number of bits to send,
/// then every word byte-swapped so the shift-left machine puts the low byte on
/// the wire first, then the checksum in the top byte of a final word. Returns the
/// number of words written to `out`.
pub fn encode(
    command: u8,
    recipient: u8,
    sender: u8,
    payload: &[u32],
    out: &mut [u32],
) -> Result<usize, EncodeError> {
    if payload.len() > MAX_PAYLOAD_WORDS {
        return Err(EncodeError::PayloadTooLong);
    }
    let n = 3 + payload.len();
    if out.len() < n {
        return Err(EncodeError::BufferTooSmall);
    }
    let frame = frame_word(command, recipient, sender, payload.len() as u8);
    let mut crc = checksum(&[frame]);
    out[0] = tx_bit_count(payload.len());
    out[1] = frame.swap_bytes();
    for (slot, word) in out[2..2 + payload.len()].iter_mut().zip(payload) {
        *slot = word.swap_bytes();
        crc ^= checksum(&[*word]);
    }
    out[n - 1] = (crc as u32) << 24;
    Ok(n)
}

/// Bits on the wire for a frame with `payload_words` words: the frame word, the
/// payload, and one checksum byte.
#[must_use]
pub const fn tx_bit_count(payload_words: usize) -> u32 {
    ((1 + payload_words) as u32) * 32 + 8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_word_layout() {
        // Host asks port A's controller for its identity: len 0.
        assert_eq!(
            frame_word(
                command::DEVICE_REQUEST,
                address::PORT_A_MAIN,
                address::HOST_A,
                0
            ),
            0x0120_0000
        );
        // GET_CONDITION carries one payload word.
        assert_eq!(
            frame_word(
                command::GET_CONDITION,
                address::PORT_A_MAIN,
                address::HOST_A,
                1
            ),
            0x0920_0001
        );
        let h = Header::parse(0x0920_0001);
        assert_eq!(
            h,
            Header {
                command: 0x09,
                recipient: 0x20,
                sender: 0x00,
                len: 1
            }
        );
        assert_eq!(h.word(), 0x0920_0001);
    }

    #[test]
    fn checksum_is_bytewise_xor() {
        assert_eq!(checksum(&[0x0120_0000]), 0x21);
        assert_eq!(checksum(&[0x0920_0001, 0x0000_0001]), 0x29);
        assert_eq!(checksum(&[0xFFFF_FFFF]), 0x00);
        assert_eq!(checksum(&[]), 0x00);
    }

    #[test]
    fn decode_device_request() {
        // As the receiver delivers it after rx_word: frame word, checksum word.
        let words = [0x0120_0000, 0x0000_0021];
        let f = decode(&words).unwrap();
        assert_eq!(f.header.command, command::DEVICE_REQUEST);
        assert_eq!(f.header.recipient, address::PORT_A_MAIN);
        assert_eq!(f.header.sender, address::HOST_A);
        assert_eq!(f.payload, &[]);
    }

    #[test]
    fn decode_get_condition() {
        let words = [0x0920_0001, 0x0000_0001, 0x0000_0029];
        let f = decode(&words).unwrap();
        assert_eq!(f.header.command, command::GET_CONDITION);
        assert_eq!(f.payload, &[function::CONTROLLER]);
    }

    #[test]
    fn decode_rejects_bad_checksum_and_short_frames() {
        assert_eq!(
            decode(&[0x0920_0001, 0x0000_0001, 0x0000_0028]),
            Err(DecodeError::Checksum)
        );
        assert_eq!(decode(&[0x0120_0000]), Err(DecodeError::TooShort));
        assert_eq!(
            decode(&[0x0920_0001, 0x0000_0029]),
            Err(DecodeError::Truncated)
        );
    }

    #[test]
    fn decode_tolerates_extra_words_covered_by_the_checksum() {
        // A VMU's extended device info answers with more words than its length
        // byte claims; the checksum still covers them all.
        let body = [0x0620_0001, 0x1111_1111, 0x2222_2222];
        let words = [body[0], body[1], body[2], checksum(&body) as u32];
        let f = decode(&words).unwrap();
        assert_eq!(f.payload, &[0x1111_1111]);
    }

    #[test]
    fn rx_word_puts_first_wire_byte_low() {
        // The receiver shifts left, so the first byte on the wire (len) ends in
        // the top byte of the raw word.
        assert_eq!(rx_word(0x0000_2001), 0x0120_0000);
    }

    #[test]
    fn encode_device_status_stream() {
        let payload = [0xAABB_CCDD, 0x0000_0001];
        let mut out = [0u32; 8];
        let n = encode(
            command::DEVICE_STATUS,
            address::HOST_A,
            address::PORT_A_MAIN,
            &payload,
            &mut out,
        )
        .unwrap();
        assert_eq!(n, 5);
        // 3 words * 32 + 8 checksum bits.
        assert_eq!(out[0], 104);
        // Frame 0x05002002 byte-swapped: 02 20 00 05 leaves the wire as 02,20,00,05.
        assert_eq!(out[1], 0x0220_0005);
        assert_eq!(out[2], 0xDDCC_BBAA);
        assert_eq!(out[3], 0x0100_0000);
        let crc = checksum(&[0x0500_2002, 0xAABB_CCDD, 0x0000_0001]);
        assert_eq!(out[4], (crc as u32) << 24);
    }

    #[test]
    fn encode_bit_count_matches_the_pio_contract() {
        // The transmitter requires (bits - 8) % 32 == 0 and bits >= 40.
        for words in [0usize, 1, 3, 28, 255] {
            let bits = tx_bit_count(words);
            assert_eq!((bits - 8) % 32, 0);
            assert!(bits >= 40);
        }
    }

    #[test]
    fn encode_then_decode_round_trip() {
        let payload = [function::CONTROLLER, 0xFFFF_0000, 0x8080_8080];
        let mut out = [0u32; MAX_TX_WORDS];
        let n = encode(
            command::DATA_TRANSFER,
            address::HOST_A,
            address::PORT_A_MAIN,
            &payload,
            &mut out,
        )
        .unwrap();
        // Undo what the wire does: the receiver would hand back natural words,
        // with the checksum byte in the low byte of the last word.
        let mut rx = [0u32; MAX_RX_WORDS];
        for (i, w) in out[1..n - 1].iter().enumerate() {
            rx[i] = w.swap_bytes();
        }
        rx[n - 2] = out[n - 1] >> 24;
        let f = decode(&rx[..n - 1]).unwrap();
        assert_eq!(f.header.command, command::DATA_TRANSFER);
        assert_eq!(f.header.recipient, address::HOST_A);
        assert_eq!(f.header.sender, address::PORT_A_MAIN);
        assert_eq!(f.payload, &payload);
    }

    #[test]
    fn encode_limits() {
        let big = [0u32; 256];
        let mut out = [0u32; MAX_TX_WORDS + 1];
        assert_eq!(
            encode(0x08, 0, 0x20, &big, &mut out),
            Err(EncodeError::PayloadTooLong)
        );
        let mut small = [0u32; 2];
        assert_eq!(
            encode(0x08, 0, 0x20, &[], &mut small),
            Err(EncodeError::BufferTooSmall)
        );
        let mut just = [0u32; 3];
        assert_eq!(encode(0x08, 0, 0x20, &[], &mut just), Ok(3));
    }
}
