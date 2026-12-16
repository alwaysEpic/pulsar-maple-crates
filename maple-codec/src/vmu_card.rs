// SPDX-License-Identifier: GPL-3.0-or-later
// Additional permission under GNU GPL version 3 section 7: see LICENSE-EXCEPTION.md.

//! A memory card as the console sees it: every frame addressed to one, answered.
//!
//! [`crate::vmu`] says what the bytes mean; this is the dispatch over it, the
//! part every firmware that serves a card would otherwise write again. It was
//! written twice in the bridge, once for the VMU in slot 1 and once for the
//! storage-only card in slot 2, and a second dongle on another chip needs it a
//! third time. The two differed only in which functions they answer, which is
//! [`Kind`].
//!
//! Everything here is pure and nothing waits. Where the blocks live, what a
//! write costs and when it reaches flash are the firmware's, behind
//! [`Backing`]. The card owns only what belongs to the conversation itself: the
//! block being staged, and the clock the console set.
//!
//! # A card that is not there
//!
//! Whether the slot shows a card at all is the caller's decision, because an
//! absent card answers nothing and that is not a reply this can encode. Call
//! [`Card::absent`] for every frame that arrives while it is out, so a block
//! half staged for the card that left cannot be committed into the one that
//! comes back.

use crate::vmu::{
    self, file_error, Beep, BlockStaging, DateTime, Location, Request, BLOCK_READ_PAYLOAD_WORDS,
    BYTES_PER_BLOCK, MEDIA_INFO_WORDS, STORAGE_ONLY_ALL_STATUS, STORAGE_ONLY_DEVICE_INFO,
};
use crate::{command, encode, function, EncodeError};

/// What stands behind the card. Called from wherever the bus is answered, so
/// nothing here may wait: a write goes into RAM and is made durable later.
pub trait Backing {
    /// Copy block `number` out. `false` if there is no such block or the image
    /// cannot be read now; the console is told the drive is not ready.
    fn read_block(&mut self, number: u16, out: &mut [u8; BYTES_PER_BLOCK]) -> bool;

    /// Take a whole block the console has committed. `false` if it was not
    /// taken; the console is told the write failed and keeps its copy.
    fn write_block(&mut self, number: u16, data: &[u8; BYTES_PER_BLOCK]) -> bool;

    /// The media info as the card holds it: [`vmu::media_info_of`] its image.
    fn media_info(&mut self) -> [u32; MEDIA_INFO_WORDS];

    /// The console drew on the screen: the payload of the LCD's `BLOCK_WRITE`,
    /// which [`vmu::lcd_frame`] unpacks. `false` if it is not a frame. Only a
    /// [`Kind::Vmu`] card calls this.
    fn lcd_frame(&mut self, _data: &[u32]) -> bool {
        false
    }

    /// The console set the buzzer. Only a [`Kind::Vmu`] card calls this.
    fn beep(&mut self, _beep: Beep) {}
}

/// Which card the console is told it has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A stock VMU: storage, the screen and the clock with its buzzer.
    Vmu,
    /// Storage and nothing else ([`vmu::STORAGE_ONLY_IDENTITY`]).
    StorageOnly,
}

/// One card on the bus: the block a `BLOCK_WRITE` is filling, and the clock.
pub struct Card {
    kind: Kind,
    /// The block the four write phases fill, and which of them have arrived. A
    /// commit is refused unless it names the staged block and every phase is
    /// in; see [`BlockStaging`].
    staging: BlockStaging,
    /// The console sets the clock; until it does this is what a formatted card
    /// claims, which is what a real VMU with a dead battery reports.
    clock: DateTime,
}

impl Card {
    #[must_use]
    pub const fn new(kind: Kind) -> Self {
        Self {
            kind,
            staging: BlockStaging::new(),
            clock: DateTime {
                year: 1999,
                month: 9,
                day: 9,
                hour: 0,
                minute: 0,
                second: 0,
                day_of_week: 0,
            },
        }
    }

    /// A frame arrived while the slot shows no card. Anything half staged
    /// belonged to the card that left; clearing on the way out, not on the way
    /// back in, means a card put back mid-write cannot commit a block built
    /// from two cards.
    pub fn absent(&mut self) {
        self.staging.clear();
    }

    /// Whether this card answers `function` at all.
    fn has(&self, function: u32) -> bool {
        match self.kind {
            Kind::Vmu => matches!(
                function,
                function::STORAGE | function::LCD | function::TIMER
            ),
            Kind::StorageOnly => function == function::STORAGE,
        }
    }

    /// Answer one frame addressed to the card at `me`.
    pub fn respond(
        &mut self,
        request: &Request<'_>,
        host: u8,
        me: u8,
        backing: &mut impl Backing,
        out: &mut [u32],
    ) -> Result<usize, EncodeError> {
        let identity = match self.kind {
            Kind::Vmu => vmu::identity_reply(request, host, me, out),
            Kind::StorageOnly => vmu::identity_reply_as(
                request,
                host,
                me,
                &STORAGE_ONLY_DEVICE_INFO,
                &STORAGE_ONLY_ALL_STATUS,
                out,
            ),
        };
        if let Some(reply) = identity {
            return reply;
        }
        let not_supported =
            |out: &mut [u32]| encode(command::FUNCTION_NOT_SUPPORTED, host, me, &[], out);
        match *request {
            Request::Reset | Request::Shutdown => {
                // A reset drops anything half staged; the console will resend.
                self.staging.clear();
                encode(command::ACK, host, me, &[], out)
            }
            Request::MemoryInfo { function } if self.has(function) => match function {
                function::STORAGE => {
                    let payload = vmu::media_info_payload(&backing.media_info());
                    encode(command::DATA_TRANSFER, host, me, &payload, out)
                }
                function::LCD => encode(
                    command::DATA_TRANSFER,
                    host,
                    me,
                    &vmu::lcd_info_payload(),
                    out,
                ),
                _ => not_supported(out),
            },
            Request::BlockRead { function, location } if self.has(function) => match function {
                function::STORAGE => Self::block_read(location, host, me, backing, out),
                // The timer's only readable block is the clock.
                function::TIMER => encode(
                    command::DATA_TRANSFER,
                    host,
                    me,
                    &self.clock.reply_payload(),
                    out,
                ),
                _ => not_supported(out),
            },
            Request::BlockWrite {
                function,
                location,
                data,
            } if self.has(function) => match function {
                function::STORAGE => {
                    if self.staging.stage(location, data) {
                        encode(command::ACK, host, me, &[], out)
                    } else {
                        vmu::file_error_reply(host, me, file_error::OUT_OF_RANGE, out)
                    }
                }
                function::LCD => {
                    if backing.lcd_frame(data) {
                        encode(command::ACK, host, me, &[], out)
                    } else {
                        encode(command::LCD_ERROR, host, me, &[], out)
                    }
                }
                _ => {
                    if data.len() >= 2 {
                        self.clock = DateTime::from_words([data[0], data[1]]);
                    }
                    encode(command::ACK, host, me, &[], out)
                }
            },
            Request::Commit { function, location } if function == function::STORAGE => {
                self.commit(location, host, me, backing, out)
            }
            Request::SetCondition { function, data } if self.has(function) => match function {
                function::TIMER => {
                    if let Some(&word) = data.first() {
                        backing.beep(Beep::parse(word));
                    }
                    encode(command::ACK, host, me, &[], out)
                }
                // A real VMU answers the LCD's SET_CONDITION with an empty data
                // transfer, not an error.
                function::LCD => encode(command::DATA_TRANSFER, host, me, &[function::LCD, 0], out),
                _ => not_supported(out),
            },
            Request::GetCondition { function } if self.has(function) => {
                if function == function::TIMER {
                    encode(command::DATA_TRANSFER, host, me, &vmu::TIMER_CONDITION, out)
                } else {
                    not_supported(out)
                }
            }
            // A function this card does not have. A storage-only card said so in
            // its identity, and a console that asks anyway gets the answer a
            // real card with no clock would give.
            Request::MemoryInfo { .. }
            | Request::BlockRead { .. }
            | Request::BlockWrite { .. }
            | Request::Commit { .. }
            | Request::SetCondition { .. }
            | Request::GetCondition { .. } => not_supported(out),
            _ => encode(command::UNKNOWN_COMMAND, host, me, &[], out),
        }
    }

    fn block_read(
        location: Location,
        host: u8,
        me: u8,
        backing: &mut impl Backing,
        out: &mut [u32],
    ) -> Result<usize, EncodeError> {
        if !location.is_read() {
            return vmu::file_error_reply(host, me, file_error::OUT_OF_RANGE, out);
        }
        let mut block = [0u8; BYTES_PER_BLOCK];
        if !backing.read_block(location.block, &mut block) {
            return vmu::file_error_reply(host, me, file_error::DRIVE_NOT_READY, out);
        }
        let mut payload = [0u32; BLOCK_READ_PAYLOAD_WORDS];
        vmu::block_read_payload(location, &block, &mut payload);
        encode(command::DATA_TRANSFER, host, me, &payload, out)
    }

    /// `GET_LAST_ERROR` is how a storage write commits: the staged block goes to
    /// the backing whole.
    fn commit(
        &mut self,
        location: Location,
        host: u8,
        me: u8,
        backing: &mut impl Backing,
        out: &mut [u32],
    ) -> Result<usize, EncodeError> {
        // Not just "is this the staged block": every one of the four phases has
        // to have arrived. A commit after a dropped phase would otherwise write
        // 128 bytes of zeros into the middle of a save and answer ACK.
        let Some(block) = self.staging.commit(location) else {
            return vmu::file_error_reply(host, me, file_error::OUT_OF_RANGE, out);
        };
        if backing.write_block(location.block, block) {
            encode(command::ACK, host, me, &[], out)
        } else {
            vmu::file_error_reply(host, me, file_error::WRITE_FAILED, out)
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::vmu::{
        LCD_BYTES, LCD_WORDS, MEMORY_BYTES, SUB_SLOT_1, SUB_SLOT_2, WORDS_PER_WRITE,
        WRITES_PER_BLOCK,
    };
    use crate::{address, Header, MAX_TX_WORDS};
    use std::boxed::Box;
    use std::vec::Vec;

    /// A formatted card in RAM, and what the console did to its extras.
    struct Ram {
        image: Box<[u8; MEMORY_BYTES]>,
        writes: Vec<u16>,
        lcd: Option<[u8; LCD_BYTES]>,
        beep: Option<Beep>,
        refuse: bool,
    }

    impl Ram {
        fn new() -> Self {
            let mut image: Box<[u8; MEMORY_BYTES]> = std::vec![0u8; MEMORY_BYTES]
                .into_boxed_slice()
                .try_into()
                .unwrap();
            vmu::format_image(&mut image);
            Self {
                image,
                writes: Vec::new(),
                lcd: None,
                beep: None,
                refuse: false,
            }
        }
    }

    impl Backing for Ram {
        fn read_block(&mut self, number: u16, out: &mut [u8; BYTES_PER_BLOCK]) -> bool {
            if self.refuse {
                return false;
            }
            *out = *vmu::block(&self.image, number);
            true
        }

        fn write_block(&mut self, number: u16, data: &[u8; BYTES_PER_BLOCK]) -> bool {
            if self.refuse {
                return false;
            }
            *vmu::block_mut(&mut self.image, number) = *data;
            self.writes.push(number);
            true
        }

        fn media_info(&mut self) -> [u32; MEDIA_INFO_WORDS] {
            vmu::media_info_of(&self.image)
        }

        fn lcd_frame(&mut self, data: &[u32]) -> bool {
            let mut frame = [0u8; LCD_BYTES];
            let taken = vmu::lcd_frame(data, &mut frame);
            if taken {
                self.lcd = Some(frame);
            }
            taken
        }

        fn beep(&mut self, beep: Beep) {
            self.beep = Some(beep);
        }
    }

    /// The reply's command and payload, read back out of the transmit words.
    fn ask(card: &mut Card, me: u8, ram: &mut Ram, request: &Request<'_>) -> (u8, Vec<u32>) {
        let mut out = [0u32; MAX_TX_WORDS];
        let n = card
            .respond(request, address::HOST_A, me, ram, &mut out)
            .expect("the reply fits");
        let header = Header::parse(out[1].swap_bytes());
        assert_eq!(header.sender, me);
        assert_eq!(header.recipient, address::HOST_A);
        let payload = out[2..n - 1].iter().map(|w| w.swap_bytes()).collect();
        (header.command, payload)
    }

    fn at(block: u16, phase: u8) -> Location {
        Location {
            partition: 0,
            phase,
            block,
        }
    }

    /// Send write phases `phases` of `block`, each word carrying its phase.
    fn stage(card: &mut Card, me: u8, ram: &mut Ram, block: u16, phases: &[u8]) {
        for &phase in phases {
            let data = [0xA0A0_A0A0 + u32::from(phase); WORDS_PER_WRITE];
            let (cmd, _) = ask(
                card,
                me,
                ram,
                &Request::BlockWrite {
                    function: function::STORAGE,
                    location: at(block, phase),
                    data: &data,
                },
            );
            assert_eq!(cmd, command::ACK);
        }
    }

    fn commit(card: &mut Card, me: u8, ram: &mut Ram, block: u16) -> (u8, Vec<u32>) {
        ask(
            card,
            me,
            ram,
            &Request::Commit {
                function: function::STORAGE,
                location: at(block, WRITES_PER_BLOCK),
            },
        )
    }

    #[test]
    fn each_kind_answers_with_its_own_identity() {
        let mut ram = Ram::new();
        let (cmd, info) = ask(
            &mut Card::new(Kind::Vmu),
            SUB_SLOT_1,
            &mut ram,
            &Request::DeviceRequest,
        );
        assert_eq!(cmd, command::DEVICE_STATUS);
        assert_eq!(info, vmu::DEVICE_INFO);

        let (cmd, info) = ask(
            &mut Card::new(Kind::StorageOnly),
            SUB_SLOT_2,
            &mut ram,
            &Request::DeviceRequest,
        );
        assert_eq!(cmd, command::DEVICE_STATUS);
        assert_eq!(info, STORAGE_ONLY_DEVICE_INFO);
        let (cmd, _) = ask(
            &mut Card::new(Kind::StorageOnly),
            SUB_SLOT_2,
            &mut ram,
            &Request::AllStatusRequest,
        );
        assert_eq!(cmd, command::ALL_STATUS);
    }

    #[test]
    fn four_phases_and_a_commit_write_one_block_that_reads_back() {
        for (kind, me) in [(Kind::Vmu, SUB_SLOT_1), (Kind::StorageOnly, SUB_SLOT_2)] {
            let mut ram = Ram::new();
            let mut card = Card::new(kind);
            stage(&mut card, me, &mut ram, 0x42, &[0, 1, 2, 3]);
            assert!(
                ram.writes.is_empty(),
                "nothing reaches the card before the commit"
            );
            assert_eq!(commit(&mut card, me, &mut ram, 0x42).0, command::ACK);
            assert_eq!(ram.writes, [0x42]);

            let (cmd, payload) = ask(
                &mut card,
                me,
                &mut ram,
                &Request::BlockRead {
                    function: function::STORAGE,
                    location: at(0x42, 0),
                },
            );
            assert_eq!(cmd, command::DATA_TRANSFER);
            assert_eq!(payload.len(), BLOCK_READ_PAYLOAD_WORDS);
            assert_eq!(payload[0], function::STORAGE);
            assert_eq!(payload[2], 0xA0A0_A0A0);
            assert_eq!(payload[2 + 3 * WORDS_PER_WRITE], 0xA0A0_A0A3);
        }
    }

    #[test]
    fn a_commit_after_a_dropped_phase_writes_nothing_and_a_resend_recovers() {
        let mut ram = Ram::new();
        let mut card = Card::new(Kind::Vmu);
        stage(&mut card, SUB_SLOT_1, &mut ram, 7, &[0, 1, 3]);
        let (cmd, payload) = commit(&mut card, SUB_SLOT_1, &mut ram, 7);
        assert_eq!(cmd, command::FILE_ERROR);
        assert_eq!(payload, [file_error::OUT_OF_RANGE]);
        assert!(ram.writes.is_empty());

        stage(&mut card, SUB_SLOT_1, &mut ram, 7, &[2]);
        assert_eq!(commit(&mut card, SUB_SLOT_1, &mut ram, 7).0, command::ACK);
        assert_eq!(ram.writes, [7]);
    }

    #[test]
    fn a_block_staged_before_the_card_left_or_a_reset_is_not_committed() {
        let mut ram = Ram::new();
        let mut card = Card::new(Kind::StorageOnly);
        stage(&mut card, SUB_SLOT_2, &mut ram, 9, &[0, 1, 2, 3]);
        card.absent();
        assert_eq!(
            commit(&mut card, SUB_SLOT_2, &mut ram, 9).0,
            command::FILE_ERROR
        );

        stage(&mut card, SUB_SLOT_2, &mut ram, 9, &[0, 1, 2, 3]);
        assert_eq!(
            ask(&mut card, SUB_SLOT_2, &mut ram, &Request::Reset).0,
            command::ACK
        );
        assert_eq!(
            commit(&mut card, SUB_SLOT_2, &mut ram, 9).0,
            command::FILE_ERROR
        );
        assert!(ram.writes.is_empty());
    }

    #[test]
    fn a_backing_that_refuses_is_reported_not_acked() {
        let mut ram = Ram::new();
        let mut card = Card::new(Kind::Vmu);
        stage(&mut card, SUB_SLOT_1, &mut ram, 3, &[0, 1, 2, 3]);
        ram.refuse = true;
        let (cmd, payload) = commit(&mut card, SUB_SLOT_1, &mut ram, 3);
        assert_eq!(
            (cmd, payload),
            (command::FILE_ERROR, std::vec![file_error::WRITE_FAILED])
        );

        let (cmd, payload) = ask(
            &mut card,
            SUB_SLOT_1,
            &mut ram,
            &Request::BlockRead {
                function: function::STORAGE,
                location: at(3, 0),
            },
        );
        assert_eq!(
            (cmd, payload),
            (command::FILE_ERROR, std::vec![file_error::DRIVE_NOT_READY])
        );
    }

    #[test]
    fn a_read_past_the_card_or_with_a_phase_is_out_of_range() {
        let mut ram = Ram::new();
        let mut card = Card::new(Kind::Vmu);
        for location in [at(vmu::NUM_BLOCKS, 0), at(0, 1)] {
            let (cmd, payload) = ask(
                &mut card,
                SUB_SLOT_1,
                &mut ram,
                &Request::BlockRead {
                    function: function::STORAGE,
                    location,
                },
            );
            assert_eq!(
                (cmd, payload),
                (command::FILE_ERROR, std::vec![file_error::OUT_OF_RANGE])
            );
        }
    }

    #[test]
    fn media_info_is_the_backings() {
        let mut ram = Ram::new();
        let expected = vmu::media_info_payload(&vmu::media_info_of(&ram.image));
        let (cmd, payload) = ask(
            &mut Card::new(Kind::StorageOnly),
            SUB_SLOT_2,
            &mut ram,
            &Request::MemoryInfo {
                function: function::STORAGE,
            },
        );
        assert_eq!(cmd, command::DATA_TRANSFER);
        assert_eq!(payload, expected);
    }

    #[test]
    fn a_vmu_takes_the_screen_the_clock_and_the_beep() {
        let mut ram = Ram::new();
        let mut card = Card::new(Kind::Vmu);
        let me = SUB_SLOT_1;

        let frame = [0x1234_5678u32; LCD_WORDS];
        let lcd = |data| Request::BlockWrite {
            function: function::LCD,
            location: at(0, 0),
            data,
        };
        assert_eq!(ask(&mut card, me, &mut ram, &lcd(&frame)).0, command::ACK);
        assert_eq!(ram.lcd.unwrap()[..4], [0x12, 0x34, 0x56, 0x78]);
        assert_eq!(
            ask(&mut card, me, &mut ram, &lcd(&frame[1..])).0,
            command::LCD_ERROR
        );
        let (cmd, payload) = ask(
            &mut card,
            me,
            &mut ram,
            &Request::MemoryInfo {
                function: function::LCD,
            },
        );
        assert_eq!(
            (cmd, payload),
            (command::DATA_TRANSFER, vmu::lcd_info_payload().to_vec())
        );

        let set = DateTime {
            year: 2026,
            month: 12,
            day: 15,
            hour: 20,
            minute: 5,
            second: 30,
            day_of_week: 1,
        };
        let words = set.to_words();
        let write = Request::BlockWrite {
            function: function::TIMER,
            location: at(0, 0),
            data: &words,
        };
        assert_eq!(ask(&mut card, me, &mut ram, &write).0, command::ACK);
        let read = Request::BlockRead {
            function: function::TIMER,
            location: at(0, 0),
        };
        assert_eq!(ask(&mut card, me, &mut ram, &read).1, set.reply_payload());

        let beep = Request::SetCondition {
            function: function::TIMER,
            data: &[0x2E0A_0000],
        };
        assert_eq!(ask(&mut card, me, &mut ram, &beep).0, command::ACK);
        assert_eq!(ram.beep, Some(Beep::parse(0x2E0A_0000)));

        let (cmd, payload) = ask(
            &mut card,
            me,
            &mut ram,
            &Request::GetCondition {
                function: function::TIMER,
            },
        );
        assert_eq!(
            (cmd, payload),
            (command::DATA_TRANSFER, vmu::TIMER_CONDITION.to_vec())
        );
        let (cmd, payload) = ask(
            &mut card,
            me,
            &mut ram,
            &Request::SetCondition {
                function: function::LCD,
                data: &[],
            },
        );
        assert_eq!(
            (cmd, payload),
            (command::DATA_TRANSFER, std::vec![function::LCD, 0])
        );
    }

    #[test]
    fn a_storage_only_card_has_no_screen_clock_or_beep() {
        let mut ram = Ram::new();
        let mut card = Card::new(Kind::StorageOnly);
        let frame = [0u32; LCD_WORDS];
        let requests = [
            Request::MemoryInfo {
                function: function::LCD,
            },
            Request::BlockRead {
                function: function::TIMER,
                location: at(0, 0),
            },
            Request::BlockWrite {
                function: function::LCD,
                location: at(0, 0),
                data: &frame,
            },
            Request::BlockWrite {
                function: function::TIMER,
                location: at(0, 0),
                data: &frame[..2],
            },
            Request::Commit {
                function: function::LCD,
                location: at(0, 4),
            },
            Request::SetCondition {
                function: function::TIMER,
                data: &[0x2E0A_0000],
            },
            Request::GetCondition {
                function: function::TIMER,
            },
        ];
        for request in &requests {
            let (cmd, _) = ask(&mut card, SUB_SLOT_2, &mut ram, request);
            assert_eq!(cmd, command::FUNCTION_NOT_SUPPORTED, "{request:?}");
        }
        assert!(ram.lcd.is_none() && ram.beep.is_none());
    }

    #[test]
    fn what_no_card_has_is_refused_by_function_or_by_command() {
        let mut ram = Ram::new();
        let mut card = Card::new(Kind::Vmu);
        let me = SUB_SLOT_1;
        for request in [
            Request::MemoryInfo {
                function: function::TIMER,
            },
            Request::MemoryInfo {
                function: function::VIBRATION,
            },
            Request::GetCondition {
                function: function::STORAGE,
            },
            Request::SetCondition {
                function: function::STORAGE,
                data: &[],
            },
            Request::Commit {
                function: function::LCD,
                location: at(0, 4),
            },
        ] {
            let (cmd, _) = ask(&mut card, me, &mut ram, &request);
            assert_eq!(cmd, command::FUNCTION_NOT_SUPPORTED, "{request:?}");
        }
        let (cmd, _) = ask(&mut card, me, &mut ram, &Request::Unsupported);
        assert_eq!(cmd, command::UNKNOWN_COMMAND);
    }
}
