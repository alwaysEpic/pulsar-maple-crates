// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! Why the dongle last reset, carried across the reset in three of the
//! watchdog's scratch registers, and the diagnostic line that shows it.
//!
//! There is no debugger on the bench, and the reset reason used to be a
//! `defmt` line nobody could read. The first console bench of the microSD
//! banks (2026-09-30) rebooted several times mid-switch and damaged the card,
//! and nothing said why. So the firmware leaves breadcrumbs where a reset does
//! not clear them: what faulted (a panic's file and line, a HardFault's PC, a
//! core 1 that stopped), and the last microSD operation with whether it had
//! finished. A watchdog timeout with no fault recorded is core 0 stalled.
//!
//! The packing is here so it is tested; the registers are the firmware's.

use core::fmt::{self, Write};

use crate::banks::Slot;

/// What the chip says caused the reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// Power-on, a debug probe, or picotool: nothing in scratch is ours.
    PowerOn,
    /// The watchdog was triggered on purpose: our panic and fault handlers.
    Forced,
    /// The watchdog ran out.
    TimedOut,
}

/// What faulted, as the handlers recorded it. Scratch 2's top byte.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    None,
    /// `file` is four characters of the file name, `line` its line.
    Panic {
        file: [u8; 4],
        line: u16,
    },
    HardFault {
        pc: u32,
    },
    /// Core 1's heartbeat had stopped when core 0 last looked.
    Core1Hang,
}

const PANIC: u8 = b'P';
const HARD_FAULT: u8 = b'F';
const CORE1_HANG: u8 = b'H';

/// A microSD operation, for the breadcrumb.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SdOp {
    Mount = b'M',
    /// The presence poll's `SEND_STATUS`.
    Check = b'C',
    /// Reading a directory or the FAT.
    Scan = b'D',
    /// Making a file or a directory: the only metadata writes there are.
    Create = b'N',
    Read = b'R',
    Write = b'W',
}

impl SdOp {
    fn from_u8(b: u8) -> Option<Self> {
        Some(match b {
            b'M' => Self::Mount,
            b'C' => Self::Check,
            b'D' => Self::Scan,
            b'N' => Self::Create,
            b'R' => Self::Read,
            b'W' => Self::Write,
            _ => return None,
        })
    }
}

/// The last microSD operation. Scratch 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SdCrumb {
    pub op: SdOp,
    pub slot: Option<Slot>,
    /// The 4 KiB sector of the file, where there is one.
    pub sector: u8,
    /// Started and not finished: the reset came in the middle of it.
    pub busy: bool,
}

impl SdCrumb {
    #[must_use]
    pub fn pack(self) -> u32 {
        let slot = match self.slot {
            None => 0xFF,
            Some(Slot::Bank(n)) => n & 0x7F,
            Some(Slot::Held(n)) => 0x80 | (n & 0x7F),
        };
        u32::from_be_bytes([self.op as u8, slot, self.sector, u8::from(self.busy)])
    }

    #[must_use]
    pub fn unpack(w: u32) -> Option<Self> {
        let [op, slot, sector, flags] = w.to_be_bytes();
        Some(Self {
            op: SdOp::from_u8(op)?,
            slot: match slot {
                0xFF => None,
                n if n & 0x80 != 0 => Some(Slot::Held(n & 0x7F)),
                n => Some(Slot::Bank(n)),
            },
            sector,
            busy: flags & 1 != 0,
        })
    }
}

/// Scratch 2 and 3 for `fault`, keeping `resets`, the count since power-on.
#[must_use]
pub fn pack_fault(fault: Fault, resets: u8) -> (u32, u32) {
    let (kind, low, tag) = match fault {
        Fault::None => (0, 0, 0),
        Fault::Panic { file, line } => (PANIC, line, u32::from_be_bytes(file)),
        Fault::HardFault { pc } => (HARD_FAULT, 0, pc),
        Fault::Core1Hang => (CORE1_HANG, 0, 0),
    };
    (
        u32::from_be_bytes([kind, resets, 0, 0]) | u32::from(low),
        tag,
    )
}

/// The resets since power-on, from scratch 2.
#[must_use]
pub fn resets(word: u32) -> u8 {
    word.to_be_bytes()[1]
}

#[must_use]
pub fn unpack_fault(word: u32, tag: u32) -> Fault {
    match word.to_be_bytes()[0] {
        PANIC => Fault::Panic {
            file: tag.to_be_bytes(),
            line: word as u16,
        },
        HARD_FAULT => Fault::HardFault { pc: tag },
        CORE1_HANG => Fault::Core1Hang,
        _ => Fault::None,
    }
}

/// Four characters that say which file panicked: the file's name, or its
/// directory's for a `mod.rs` or `lib.rs`, which say nothing.
#[must_use]
pub fn file_tag(path: &str) -> [u8; 4] {
    let mut parts = path.rsplit(['/', '\\']);
    let mut name = parts.next().unwrap_or("");
    if matches!(name, "mod.rs" | "lib.rs") {
        name = parts.next().unwrap_or(name);
    }
    let mut tag = [b'?'; 4];
    for (t, b) in tag.iter_mut().zip(name.bytes()) {
        *t = if b.is_ascii_graphic() { b } else { b'?' };
    }
    tag
}

/// Everything the diagnostic line shows about the last reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    pub reason: Reason,
    pub fault: Fault,
    pub resets: u8,
    pub sd: Option<SdCrumb>,
}

impl Report {
    /// From the chip's reason and the three scratch words as the reset left
    /// them. After a power-on they are not ours, so they say nothing.
    #[must_use]
    pub fn read(reason: Reason, sd: u32, fault: u32, tag: u32) -> Self {
        if reason == Reason::PowerOn {
            return Self {
                reason,
                fault: Fault::None,
                resets: 0,
                sd: None,
            };
        }
        Self {
            reason,
            fault: unpack_fault(fault, tag),
            resets: resets(fault),
            sd: SdCrumb::unpack(sd),
        }
    }

    /// One letter for what happened: `-` power-on, `P` panic, `F` HardFault,
    /// `H` core 1 hung, `W` core 0 stalled (the dog ran out with neither core
    /// having said anything), `R` a forced reset with no fault recorded.
    #[must_use]
    pub fn letter(&self) -> char {
        match (self.reason, self.fault) {
            (Reason::PowerOn, _) => '-',
            (_, Fault::Panic { .. }) => 'P',
            (_, Fault::HardFault { .. }) => 'F',
            (_, Fault::Core1Hang) => 'H',
            (Reason::TimedOut, Fault::None) => 'W',
            (Reason::Forced, Fault::None) => 'R',
        }
    }

    /// The panel line: `W3 Wb9.12!` is the third reset since power-on, core 0
    /// stalled, in the middle of writing sector 12 of bank 9. The count shows
    /// 9 for nine or more, and the microSD part comes before the fault's
    /// detail, so the longest line, `P9 Wh03.31! volu:1216`, is the panel's 21
    /// characters and a longer line number loses its last digit, not the `!`.
    pub fn write_line(&self, out: &mut impl Write) -> fmt::Result {
        write!(out, "{}", self.letter())?;
        if self.reason == Reason::PowerOn {
            return Ok(());
        }
        write!(out, "{}", self.resets.min(9))?;
        if let Some(sd) = self.sd {
            write!(out, " {}", sd.op as u8 as char)?;
            match sd.slot {
                Some(Slot::Bank(n)) => write!(out, "b{}.{}", n, sd.sector)?,
                Some(Slot::Held(n)) => write!(out, "h{:02}.{}", n, sd.sector)?,
                None => {}
            }
            if sd.busy {
                out.write_char('!')?;
            }
        }
        match self.fault {
            Fault::Panic { file, line } => {
                let file = core::str::from_utf8(&file).unwrap_or("????");
                write!(out, " {}:{}", file, line)?;
            }
            Fault::HardFault { pc } => write!(out, " {:08x}", pc)?,
            Fault::None | Fault::Core1Hang => {}
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::string::String;

    use super::*;

    fn line(r: &Report) -> String {
        let mut s = String::new();
        r.write_line(&mut s).unwrap();
        s
    }

    #[test]
    fn the_sd_crumb_round_trips() {
        for c in [
            SdCrumb {
                op: SdOp::Write,
                slot: Some(Slot::Bank(9)),
                sector: 31,
                busy: true,
            },
            SdCrumb {
                op: SdOp::Create,
                slot: Some(Slot::Held(99)),
                sector: 0,
                busy: false,
            },
            SdCrumb {
                op: SdOp::Mount,
                slot: None,
                sector: 0,
                busy: true,
            },
        ] {
            assert_eq!(SdCrumb::unpack(c.pack()), Some(c));
        }
        // Scratch after a power-on, or before any SD operation.
        assert_eq!(SdCrumb::unpack(0), None);
    }

    #[test]
    fn the_fault_round_trips_and_keeps_the_count() {
        for f in [
            Fault::None,
            Fault::Panic {
                file: *b"volu",
                line: 1216,
            },
            Fault::HardFault { pc: 0x1000_4a2c },
            Fault::Core1Hang,
        ] {
            let (w, t) = pack_fault(f, 7);
            assert_eq!(unpack_fault(w, t), f);
            assert_eq!(resets(w), 7);
        }
    }

    #[test]
    fn a_file_tag_names_the_file_not_mod_rs() {
        assert_eq!(&file_tag("src/vmu/banks.rs"), b"bank");
        assert_eq!(&file_tag("src/vmu/mod.rs"), b"vmu?");
        assert_eq!(
            &file_tag("/Users/x/.cargo/registry/src/embedded-sdmmc-0.10.0/src/volume_mgr.rs"),
            b"volu"
        );
        assert_eq!(&file_tag("C:\\src\\sd.rs"), b"sd.r");
        assert_eq!(&file_tag(""), b"????");
    }

    #[test]
    fn a_stall_mid_write_reads_as_one_line() {
        let sd = SdCrumb {
            op: SdOp::Write,
            slot: Some(Slot::Bank(9)),
            sector: 12,
            busy: true,
        };
        let (w, t) = pack_fault(Fault::None, 3);
        let r = Report::read(Reason::TimedOut, sd.pack(), w, t);
        assert_eq!(line(&r), "W3 Wb9.12!");
    }

    #[test]
    fn each_fault_has_its_letter() {
        let sd = SdCrumb {
            op: SdOp::Write,
            slot: Some(Slot::Held(3)),
            sector: 31,
            busy: true,
        }
        .pack();
        let panic = pack_fault(
            Fault::Panic {
                file: *b"bank",
                line: 652,
            },
            3,
        );
        let r = Report::read(Reason::Forced, sd, panic.0, panic.1);
        assert_eq!(line(&r), "P3 Wh03.31! bank:652");
        // The longest there is fits the panel's 21 columns, count capped.
        let worst = pack_fault(
            Fault::Panic {
                file: *b"volu",
                line: 1216,
            },
            200,
        );
        let r = Report::read(Reason::Forced, sd, worst.0, worst.1);
        assert_eq!(line(&r), "P9 Wh03.31! volu:1216");
        assert_eq!(line(&r).len(), 21);
        // A panic whose reset never came (a fault inside `defmt`): the dog
        // bit instead, and the panic is still what it was.
        let r = Report::read(Reason::TimedOut, 0, panic.0, panic.1);
        assert_eq!(line(&r), "P3 bank:652");
        let f = pack_fault(Fault::HardFault { pc: 0x1000_4a2c }, 1);
        assert_eq!(
            line(&Report::read(Reason::Forced, 0, f.0, f.1)),
            "F1 10004a2c"
        );
        let h = pack_fault(Fault::Core1Hang, 2);
        let done = SdCrumb {
            op: SdOp::Check,
            slot: None,
            sector: 0,
            busy: false,
        }
        .pack();
        assert_eq!(
            line(&Report::read(Reason::TimedOut, done, h.0, h.1)),
            "H2 C"
        );
        let n = pack_fault(Fault::None, 1);
        assert_eq!(line(&Report::read(Reason::Forced, 0, n.0, n.1)), "R1");
    }

    #[test]
    fn a_power_on_ignores_what_scratch_holds() {
        let (w, t) = pack_fault(Fault::Core1Hang, 9);
        let r = Report::read(Reason::PowerOn, 0x5701_0001, w, t);
        assert_eq!(line(&r), "-");
        assert_eq!(r.resets, 0);
    }
}
