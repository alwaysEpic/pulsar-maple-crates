# Pulsar Maple Crates

[![CI](https://github.com/alwaysEpic/pulsar-maple-crates/actions/workflows/ci.yml/badge.svg)](https://github.com/alwaysEpic/pulsar-maple-crates/actions/workflows/ci.yml)
[![License: GPL-3.0-or-later](https://img.shields.io/badge/License-GPL--3.0--or--later-blue.svg)](LICENSE)

The hardware-free half of the [Pulsar](https://github.com/alwaysEpic/pulsar-dreamcast-ble)
dongle firmwares: two `no_std` Rust crates with no dependencies, tested on a host.

- **`maple-codec`**: the Dreamcast's Maple Bus as data. Frames and checksums, the
  controller, the VMU as a memory card and a screen, the vibration pack, and the link that
  carries a VMU docked in a Pulsar.
- **`pulsar-hid`**: the Pulsar's BLE HID report parsed into a controller condition, its
  chords, and rumble on the way back.

## Who uses them

- **[Pulsar Maple Bridge](https://github.com/alwaysEpic/pulsar-maple-bridge)**: firmware
  for RP2350 Pico2Maple hardware such as the MicroSap.
- An ESP32-C6 dongle firmware, in development.

Both pin a commit of this repo, so a fix lands here once and each firmware takes it when it
moves its pin. ADR numbers and bare `src/...` paths in the comments are the bridge's:
[its decisions](https://github.com/alwaysEpic/pulsar-maple-bridge/tree/main/docs/decisions).

## Using them

```toml
maple-codec = { git = "https://github.com/alwaysEpic/pulsar-maple-crates", rev = "<full commit hash on main>" }
pulsar-hid = { git = "https://github.com/alwaysEpic/pulsar-maple-crates", rev = "<full commit hash on main>" }
```

Give both the same `rev`, everywhere in a workspace: Cargo treats two revisions of a crate
as two crates, and their types stop matching.
[Changing a crate](docs/reference/changing_a_crate.md) has the rest.

## Checks

```bash
./scripts/gate.sh
```

That the crates have no dependencies, formatting, the host tests, clippy, the docs, and a
`no_std` build for the RP2350 and the ESP32-C6. CI runs the same script on Linux, where one
test is skipped: the FAT image checked by Apple's `fsck_msdos` runs only on a Mac.
`rust-toolchain.toml` pins the toolchain.

## License

[GNU General Public License v3.0 or later](LICENSE), with an additional permission,
[`LICENSE-EXCEPTION.md`](LICENSE-EXCEPTION.md), so that firmware for Espressif chips can
link these crates with Espressif's binary radio libraries.

From other projects we take ideas, formats and references, and no code, with one
exception: DreamPicoPort, which is MIT.

- The VMU's block geometry, default media info and formatted-card bytes are ported from
  [DreamPicoPort](https://github.com/OrangeFox86/DreamPicoPort)'s client library, by James
  Smith of OrangeFox86 (MIT); the notice is in
  [`licenses/DreamPicoPort-MIT.txt`](licenses/DreamPicoPort-MIT.txt)
  (`maple-codec/src/vmu.rs`). The controller and VMU reply tables follow it too
  (`maple-codec/src/controller.rs`).
- The microSD card files follow [Pico2Maple](https://github.com/cluoma/Pico2Maple-fw)'s
  format and layout, by cluoma: a raw 128 KiB image per bank in VMU-dump order (the format VMU Explorer reads too), ten
  banks,
  and `/pico2maple/vmuNN.bin` used in place (`maple-codec/src/banks.rs`).
- The memory card's reply to the BIOS's "Delete All" follows the fix
  [Flycast](https://github.com/flyinghead/flycast) made for the same reset
  ([flycast#98](https://github.com/flyinghead/flycast/issues/98)) (`maple-codec/src/vmu.rs`).
- The vibration pack's identity, condition word and auto-stop setting follow the
  [Jump Pack page](https://dreamcast.wiki/Jump_pack_peripheral) on dreamcast.wiki,
  [KallistiOS](https://github.com/KallistiOS/KallistiOS)'s `dc/maple/purupuru.h`, and
  Flycast's model of the pack (`maple_sega_purupuru`) (`maple-codec/src/vibration.rs`).
- The keyboard follows Sega's [Maple Bus keyboard specification](https://segaretro.org/images/2/24/Ft6_090e.pdf).
  Its currents are [BlueRetro](https://github.com/darthcloud/BlueRetro)'s, as is the lesson that a game needs
  the keys in the order they were pressed (`maple-codec/src/keyboard.rs`).
- The controller condition's byte order follows KallistiOS's `cont_cond_t` and
  DreamPicoPort (`maple-codec/src/controller.rs`, `pulsar-hid/src/lib.rs`).
