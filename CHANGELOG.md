# Changelog

All notable changes to `rp2a03` are documented in this file.

## [Unreleased]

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
