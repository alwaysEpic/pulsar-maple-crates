---
type: reference
created: 2026-12-16
tags: [cargo, pins, workflow]
---

How a change to these crates reaches a firmware: one commit here, then a pin move there, with a local path patch in between that is never committed.

# Changing a crate

## The steps

1. In the firmware, point Cargo at your checkout of this repo while you work on both:

   ```toml
   [patch."https://github.com/alwaysEpic/pulsar-maple-crates"]
   maple-codec = { path = "../pulsar-maple-crates/maple-codec" }
   pulsar-hid = { path = "../pulsar-maple-crates/pulsar-hid" }
   ```

   The paths are relative to the firmware's workspace root and assume this repo is checked
   out beside it; adjust them from anywhere else.

2. Make the change here, with a host test. `scripts/gate.sh`, commit, and get it onto `main`.
3. In the firmware, delete the patch, set every `rev` to the new commit's full hash,
   regenerate `Cargo.lock`, and commit that with whatever the firmware needed.

## The rules

- **Never commit the patch.** A firmware that names a local path builds on one machine.
- **Pin a commit on `main`, by full hash.** A commit that is later rebased away breaks
  every build that names it, so `main` here is never force-pushed.
- **Move every pin together.** Cargo treats one crate at two revisions as two crates. If a
  firmware's workspace pins these in more than one `Cargo.toml`, a pin left behind gives it
  a second copy whose types do not match the first. `cargo tree -i maple-codec` must show
  one.
- **`pulsar-hid` depends on `maple-codec` by relative path**, for the same reason: a git
  dependency there would be a second copy.
- **No dependencies, and above all no embassy crate.** Each firmware pins its own embassy,
  and embassy-time's driver may link only once in a binary. The gate fails on any
  dependency at all.
- **Both chips, every commit.** The gate builds for `thumbv8m.main-none-eabihf` (RP2350)
  and `riscv32imac-unknown-none-elf` (ESP32-C6) on the older of the two firmwares'
  toolchains.
- **Logic that can run on a host belongs here, with tests.** What needs a chip, a radio or
  a clock stays in the firmware.
