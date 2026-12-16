// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! The device-info block every Maple peripheral answers `DEVICE_REQUEST` with.
//!
//! Both the controller and the VMU reply with the same 112-byte structure, and
//! `ALL_STATUS` extends it with an 80-byte version string. Only the field values
//! differ, so the image builder lives here and each peripheral supplies its own
//! [`Identity`].
//!
//! The image is laid out as the console stores it in memory, because that is the
//! only order the fields are readable in: the console's Maple DMA reverses every
//! word, so a natural word goes into the image big-endian and the `u16` currents
//! go in little-endian. See the crate docs on word order.

/// Words in a `DEVICE_STATUS` reply.
pub const DEVICE_INFO_WORDS: usize = 28;
/// Words in an `ALL_STATUS` reply: the device info plus the version string.
pub const ALL_STATUS_WORDS: usize = 48;
/// Bytes in the full image, the `ALL_STATUS` payload.
pub const IMAGE_BYTES: usize = ALL_STATUS_WORDS * 4;

const NAME_FIELD: usize = 30;
const LICENCE_FIELD: usize = 60;
const VERSION_FIELD: usize = 80;

/// What one peripheral says about itself.
pub struct Identity {
    /// Bitwise OR of every [`crate::function`] code this peripheral implements.
    pub functions: u32,
    /// Per-function detail words. Slot 0 describes the highest function code
    /// present, slot 2 the lowest; unused slots are zero. That ordering is the
    /// bus's, not ours — a VMU lists timer, LCD, storage in that order.
    pub function_data: [u32; 3],
    /// Region byte; `0xFF` is all regions.
    pub region: u8,
    /// Connector direction byte.
    pub direction: u8,
    /// Product name, space padded to 30 bytes.
    pub product_name: &'static str,
    /// Licence line, space padded to 60 bytes.
    pub licence: &'static str,
    /// Free-form version string, space padded to 80 bytes. `ALL_STATUS` only.
    pub version: &'static str,
    /// Standby and maximum current draw, in tenths of a milliamp.
    pub standby_current: u16,
    pub max_current: u16,
}

impl Identity {
    /// The memory image: the fields laid out as the console reads them back.
    const fn image(&self) -> [u8; IMAGE_BYTES] {
        // Spaces, not zeros: the string fields are space padded and the BIOS
        // shows them verbatim.
        let mut m = [b' '; IMAGE_BYTES];
        let fc = self.functions.to_be_bytes();
        let fd0 = self.function_data[0].to_be_bytes();
        let fd1 = self.function_data[1].to_be_bytes();
        let fd2 = self.function_data[2].to_be_bytes();
        let mut k = 0;
        while k < 4 {
            m[k] = fc[k];
            m[4 + k] = fd0[k];
            m[8 + k] = fd1[k];
            m[12 + k] = fd2[k];
            k += 1;
        }
        let mut i = 16;
        m[i] = self.region;
        m[i + 1] = self.direction;
        i += 2;
        i = put_str(&mut m, i, NAME_FIELD, self.product_name.as_bytes());
        i = put_str(&mut m, i, LICENCE_FIELD, self.licence.as_bytes());
        let sb = self.standby_current.to_le_bytes();
        let mx = self.max_current.to_le_bytes();
        m[i] = sb[0];
        m[i + 1] = sb[1];
        m[i + 2] = mx[0];
        m[i + 3] = mx[1];
        i += 4;
        put_str(&mut m, i, VERSION_FIELD, self.version.as_bytes());
        m
    }

    /// Natural words from the image: each word holds four consecutive bytes with
    /// the first at the top, so the wire (low byte first) carries them reversed
    /// and the console's DMA reverses them back.
    ///
    /// `N` is [`DEVICE_INFO_WORDS`] for a `DEVICE_STATUS` reply or
    /// [`ALL_STATUS_WORDS`] for `ALL_STATUS`; the shorter one simply stops before
    /// the version string.
    #[must_use]
    pub const fn words<const N: usize>(&self) -> [u32; N] {
        assert!(N <= ALL_STATUS_WORDS, "image is 48 words");
        let m = self.image();
        let mut w = [0u32; N];
        let mut i = 0;
        while i < N {
            w[i] = u32::from_be_bytes([m[4 * i], m[4 * i + 1], m[4 * i + 2], m[4 * i + 3]]);
            i += 1;
        }
        w
    }
}

const fn put_str(m: &mut [u8; IMAGE_BYTES], at: usize, field: usize, s: &[u8]) -> usize {
    assert!(s.len() <= field, "string longer than its field");
    let mut k = 0;
    while k < s.len() {
        m[at + k] = s[k];
        k += 1;
    }
    at + field
}

/// The licence line every first-party peripheral carries.
pub const SEGA_LICENCE: &str = "Produced By or Under License From SEGA ENTERPRISES,LTD.";
