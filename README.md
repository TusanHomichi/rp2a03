# rp2a03

[![CI](https://github.com/TusanHomichi/rp2a03/actions/workflows/ci.yml/badge.svg)](https://github.com/TusanHomichi/rp2a03/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/rp2a03.svg)](https://crates.io/crates/rp2a03)
[![docs.rs](https://docs.rs/rp2a03/badge.svg)](https://docs.rs/rp2a03)

A clean-room, dependency-free, `#![no_std]` Rust emulator of the NES / Famicom
**Ricoh RP2A03** (NTSC) and **RP2A07** (PAL) audio subsystem: the 5-channel APU
(2× Pulse with hardware sweep, Triangle, 15-bit LFSR Noise, 1-bit DMC with CPU
DMA cycle-stealing, non-linear resistor-ladder DAC, and hardware analog filter
stage), a BCD-less 6502 CPU + zero-allocation `.nsf`/`.nsfe` player, and all
**6 Famicom expansion audio chips** (Konami **VRC6**, Konami **VRC7**, Nintendo
**FDS**, Nintendo **MMC5**, Namco **163**, and Sunsoft **5B**).

The library forbids unsafe code, has zero third-party dependencies, works on
bare-metal `#![no_std]` targets, and is released under the [MIT license](LICENSE).
Part of a clean-room retro audio family alongside
[opn2](https://github.com/TusanHomichi/opn2),
[sn76489](https://github.com/TusanHomichi/sn76489), and
[s-apu](https://github.com/TusanHomichi/s-apu).

## Hear it

With Rust 1.88 or later, synthesize a multi-channel NES + VRC6 chiptune WAV
([`examples/chiptune.rs`](examples/chiptune.rs)), render an `.nsf` or `.nsfe`
soundtrack ([`examples/nsf.rs`](examples/nsf.rs)), or run the throughput
benchmark ([`examples/bench.rs`](examples/bench.rs)):

```sh
git clone https://github.com/TusanHomichi/rp2a03.git
cd rp2a03
cargo run --release --example chiptune -- chiptune.wav
cargo run --release --example nsf -- track.nsf track.wav
cargo run --release --example bench -- [track.nsf ...]
```

## Use it in a Rust project

```sh
cargo add rp2a03
```

```rust
use rp2a03::{OutputFilter, Region, Rp2a03};

let mut apu = Rp2a03::new(Region::Ntsc).with_output_filter(OutputFilter::NesAnalog);
apu.write_register(0x4015, 0x01); // Enable Pulse 1
apu.write_register(0x4000, 0xBF); // 50% duty, constant volume 15
apu.write_register(0x4002, 0xFD); // ~440 Hz period low
apu.write_register(0x4003, 0x00); // period high + length reload

let mut frames = [[0.0_f32; 2]; 512];
apu.render_stereo_f32(48_000, &mut frames);
assert!(frames.iter().any(|[l, r]| l.abs() > 0.05 && l == r));
```

| If your host needs | Use |
| --- | --- |
| Standalone NES / Famicom APU (`$4000..=$4017`) | `Rp2a03::new(Region::Ntsc \| Pal \| Dendy)` |
| Famicom expansion audio (VRC6, VRC7, FDS, MMC5, N163, 5B) | `with_expansions(ExpansionFlags::VRC6.union(...))` |
| Zero-allocation `#![no_std]` `.nsf` & `.nsfe` playback | `NsfPlayer::from_bytes(&bytes)` |
| Cycle-accurate emulator bus integration + DMC DMA | `step_cycles(cycles, &mut read_mem)` & `take_dmc_stall_cycles()` |
| Polyphase BLIP, boxcar, or nearest resampling | `with_resample_mode(ResampleMode::BandLimited \| Average \| Nearest)` |
| Real NES 90 Hz / 440 Hz HPF + 14 kHz LPF analog stage | `with_output_filter(OutputFilter::NesAnalog)` |
| Host channel muting & status inspection | `set_mute_mask(mask)`, `apu().snapshot()`, `read_status(open_bus)` |
| Deterministic binary save states | `save_state_into(&mut buf)` and `load_state(&buf)` |

## Hardware fidelity

- **Core RP2A03 / RP2A07 APU:** Exact NTSC and PAL Noise/DMC/frame-counter
  tables, `$4017` 4-step (240 Hz) and 5-step (192 Hz) sequencer with odd/even
  CPU-cycle 3-vs-4 cycle reset jitter, 3-cycle Frame IRQ assertion and `$4015`
  clear rules, Pulse 1 one's-complement vs. Pulse 2 two's-complement sweep
  negation, Triangle linear counter & ultrasonic protection, 15-bit LFSR Noise
  (long & metallic short mode), 7-bit DMC with `$FFFF -> $8000` DMA reader and
  stall cycle accounting, and the exact non-linear Pulse + TND DAC mixer
  (preserving DMC cross-modulation of Triangle & Noise).
- **All 6 Famicom Expansion Chips:** Konami **VRC6** (2 variable-duty pulses +
  sawtooth + `$9003` scaling/halt), Konami **VRC7** (6-channel 2-operator OPLL
  FM synth with all 15 built-in VRC7 ROM patches + custom patch), Nintendo
  **FDS** (64×6-bit wavetable + 32×3-bit FM modulation unit + envelopes),
  Nintendo **MMC5** (2 pulses + 8-bit PCM), Namco **163** (1–8 multiplexed
  wavetable channels in 128-byte RAM), and Sunsoft **5B** (YM2149 3-channel PSG
  with 16 envelope shapes and 1.5 dB/step log DAC).
- **Band-Limited Performance:** Block-batched 128-phase × 8-tap
  Blackman-windowed sinc BLIP resampler (`ResampleMode::BandLimited`) with
  decoupled per-channel loops, O(1) GF(2) Noise LFSR jumps, cached 4 KiB PRG
  code-page 6502 execution, zero-copy bankswitched PRG views, factored 4-step
  parallel-prefix `DcBlock` / `NesAnalog` filtering with vectorized IEEE-754
  `f32 -> i16` output, and pure-integer channel-outer VRC7 FM synthesis
  (`STATE_SIZE == 320` bytes; ~1.39× geomean faster than C++ `-O3` `libgme`
  across all 6 commercial Famicom expansion `.nsf` soundtracks @ 48 kHz, and
  ~1.27× geomean even with full 3-pole `NesAnalog` filtering).

## Contribute

See [Contributing](CONTRIBUTING.md) for clean-room guidelines and test
commands, or run `cargo doc --no-deps --open` for the API.
