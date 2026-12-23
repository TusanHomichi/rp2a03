# Changelog

All notable changes to `rp2a03` are documented in this file.

## [Unreleased]

### Fixed
- **NSF drivers running from RAM:** The block renderer took the RAM page for an uncached code bank and fetched zeros, so a driver that copies itself to `$0200` stayed silent.
- **Long `PLAY` calls:** A `PLAY` that outlasts its period now runs to its `RTS` instead of being restarted from the top every frame.

## [0.1.3] - 2026-12-22

### Added
- `NsfPlayer::from_bytes_uninit` and `NsfPlayer::from_file_uninit` constructors for tracing harnesses that need to observe or budget `INIT` without executing it implicitly on construction.
- `const fn` qualification on `NsfPlayer::file` and `NsfPlayer::current_track`.

### Fixed
- **NSF tracing return & cycle-budget accuracy:** `select_track_traced` and `step_play_frame_traced` now verify the CPU halted at the exact `$3F03`/`$3F07` trampoline sentinel (rejecting unexpected `KIL`/`JAM` opcodes inside driver code) and enforce an inclusive `cycles <= max_cycles` budget.
- **DMC stall isolation & frame alignment:** Unified APU/DMA stall stepping across `INIT`, `PLAY`, and idle frame periods so DMC DMA stalls triggered during `INIT`/`PLAY` are accounted immediately, idle-period stalls never leak into the next `PLAY`, and traced first-`PLAY` timing matches live `render_*` frame scheduling.
- **6502 read-modify-write bus fidelity:** Absolute/indexed `INC`, `DEC`, `ASL`, `LSR`, `ROL`, and `ROR` instructions now emit the hardware dummy write of the original value before writing the modified value.

## [0.1.2] - 2026-12-22

### Added
- **Zero-allocation `#![no_std]` NSF APU register-write tracing:** Added `ApuRegisterWrite`, `NsfRoutineStats`, `NsfPlayer::select_track_traced`, and `NsfPlayer::step_play_frame_traced` to capture ordered `$4000..=$4013`, `$4015`, and `$4017` register writes with cycle offsets, `$5FF6..=$5FFF` bank-switch counts, full FDS/expansion/DMC DMA support, and cycle-budget termination.

### Fixed
- Satisfied Rust 1.99+ `clippy::needless_range_loop` in the Sunsoft 5B tone counter loop under `-D warnings`.

## [0.1.1] - 2026-12-16

### Improved
- **Konami VRC7 / YM2413 (OPLL) hardware accuracy:** Added the hardware `DAMP` re-key stage (rate-14 carrier ramp to silence before resetting operator phases and starting attack), exact YM2413 Table III-7 7-bit envelope generator counter and logarithmic attack curve, exact Table III-6 modulator feedback (`0, π/16..4π`), exact `±8π` full-scale modulator-to-carrier FM phase deviation, and free-running hardware 3.70 Hz AM (210×64-sample triangle, 0..4.875 dB) and 6.07 Hz PM (±13.5 cents) LFOs unified across both `BandLimited` and `Average` resamplers.
- **NSF hardware frame timing:** Mapped historical NSF sentinel rates (`16_666` / `16_667` µs `$411A`/`$411B` on NTSC; `20_000` µs `$4E20` on PAL) in `NsfFile::play_period_cycles` to exact NES/Famicom PPU NMI frame periods (`29_781` NTSC cycles / `60.0988 Hz`; `33_248` PAL cycles / `50.0070 Hz`) while preserving non-standard driver speeds verbatim.
- **Performance:** Added 16-sample register-resident filter blocks (`as_chunks::<16>()`) with vectorized IEEE-754 magic-bias `f32 -> i16` conversion, factored `NesAnalog` partial-fraction gains, compact cold-split 6502 execution, and nibble-packed register-resident VRC7 EG rate descriptors.

## [0.1.0] - 2026-12-16

### Added
- Clean-room `#![no_std]`, `#![forbid(unsafe_code)]`, zero-dependency Ricoh RP2A03 (NTSC) / RP2A07 (PAL) / Dendy 5-channel NES APU emulator.
- Hardware-accurate Pulse 1 & 2 (one's-complement vs. two's-complement sweep), Triangle (linear counter + length counter), 15-bit LFSR Noise (NTSC/PAL tables, long & short modes), 1-bit DMC (NTSC/PAL rate tables, DMA callback + stall cycle accounting), `$4017` frame counter (4-step/5-step, odd/even 3-vs-4 cycle reset jitter, Frame IRQ), and exact non-linear Pulse + TND DAC mixing.
- All 6 Famicom expansion audio chips: Konami VRC6, Konami VRC7 (with 15 built-in VRC7 patches + custom patch), Nintendo FDS, Nintendo MMC5, Namco 163, and Sunsoft 5B.
- Block-batched 128-phase × 8-tap Blackman-windowed sinc BLIP resampler (`ResampleMode::BandLimited`, plus `Average` and `Nearest`) with decoupled per-channel loops, O(1) GF(2) Noise LFSR jump tables, register-resident lazy-synced 6502 `PLAY` execution, zero-copy bankswitched PRG views, and pure-integer channel-outer VRC7 FM synthesis.
- Hardware `#![no_std]` output filters (`OutputFilter::NesAnalog` 90 Hz + 440 Hz HPF → 14 kHz LPF in 4-step parallel-prefix partial-fraction form, `DcBlock`, `LowPass`, `None`).
- Clean-room BCD-less MOS 6502 CPU (`Cpu6502`) and zero-allocation `#![no_std]` `.nsf` (v1/v2) and `.nsfe` player (`NsfPlayer`) with `$5FF6..=$5FFF` bankswitching.
- Deterministic atomic binary save states (`save_state_into`, `load_state`, `STATE_SIZE = 320`).
- Examples: `chiptune` (NES + VRC6 WAV), `nsf` (`.nsf`/`.nsfe` WAV renderer), and `bench` (throughput benchmark).
