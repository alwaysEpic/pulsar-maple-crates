#!/usr/bin/env bash
# The gate: run before every commit; CI runs it too. Formatting, the host tests,
# clippy, the docs, and a no_std build for each chip the firmwares run on.
set -euo pipefail
cd "$(dirname "$0")/.."

RED='\033[0;31m'; GREEN='\033[0;32m'; NC='\033[0m'
pass() { echo -e "${GREEN}PASS${NC} $1"; }
fail() { echo -e "${RED}FAIL${NC} $1"; exit 1; }

# Each firmware pins its own embassy, and embassy-time's driver may link only
# once in a binary: an embassy crate here would break one of them or both. So
# the crates depend on nothing but each other, on any target and with any
# feature, and that is what is checked.
echo "=== No dependencies ==="
tree=$(cargo tree --workspace --prefix none --target all --all-features --edges normal,build,dev) \
  || fail "cargo tree"
if echo "$tree" | grep -vE '^(maple-codec|pulsar-hid) v[^ ]+ \(/[^)]*\)( \(\*\))?$' | grep .; then
  fail "the crates depend on something (above)"
else
  pass "no dependencies"
fi

echo "=== Formatting ==="
cargo fmt --all --check && pass "cargo fmt --check" || fail "cargo fmt --check (run 'cargo fmt --all')"

echo "=== Host tests ==="
cargo test --workspace --quiet && pass "cargo test" || fail "cargo test"

echo "=== Clippy: host, tests included ==="
cargo clippy --workspace --all-targets -- -D warnings && pass "clippy host" || fail "clippy host"

echo "=== Docs ==="
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps --quiet && pass "cargo doc" || fail "cargo doc"

# The RP2350 (Pulsar Maple Bridge) and the ESP32-C6 (the Espressif dongle).
for t in thumbv8m.main-none-eabihf riscv32imac-unknown-none-elf; do
  echo "=== no_std: $t ==="
  cargo clippy --workspace --release --target "$t" -- -D warnings && pass "clippy $t" || fail "clippy $t"
  cargo build --workspace --release --target "$t" && pass "build $t" || fail "build $t"
done
echo; echo -e "${GREEN}GATE GREEN${NC}"
