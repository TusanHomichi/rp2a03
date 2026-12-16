# Contributing to rp2a03

## Clean-room policy

`rp2a03` is strictly clean-room MIT-licensed code derived exclusively from
public hardware documentation (such as NESdev hardware specifications, Yamaha
OPLL / YM2149 / MOS 6502 public documentation, and hardware test measurements).
Do not copy or port code from GPL/LGPL or proprietary emulators.

## Verification commands

```sh
cargo fmt --all --check
cargo clippy --locked --offline --all-targets -- -D warnings
cargo check --locked --offline --lib --target thumbv7em-none-eabihf
RUSTDOCFLAGS="-D warnings" cargo doc --locked --offline --no-deps
cargo test --locked --offline --all-targets
cargo test --locked --offline --doc
cargo package --locked --offline
```
