//! A clean-room, `#![no_std]`, zero-dependency, `#![forbid(unsafe_code)]` model
//! of the NES / Famicom **Ricoh RP2A03** (NTSC) / **RP2A07** (PAL) / Dendy audio
//! subsystem, BCD-less MOS 6502 CPU, zero-allocation `.nsf` / `.nsfe` player,
//! and all six Famicom cartridge expansion audio chips:
//!
//! - **Core APU ([`Apu`])**: 2 pulse channels (one's- vs two's-complement sweep),
//!   triangle (linear + length + ultrasonic protection), 15-bit LFSR noise,
//!   1-bit DMC with `$FFFF -> $8000` DMA reader and stall cycle accounting,
//!   4-step / 5-step `$4017` frame counter with odd/even jitter and Frame IRQ,
//!   and the non-linear Pulse + TND DAC mixer.
//! - **Famicom expansion audio ([`ExpansionSet`])**: Konami VRC6, Konami VRC7
//!   (OPLL-variant FM), Nintendo FDS wavetable + FM modulator, Nintendo MMC5,
//!   Namco 163 (1–8 wavetable channels), and Sunsoft 5B (YM2149F / AY-3-8910).
//! - **Audio output**: event-driven polyphase BLEP resampler ([`ResampleMode`])
//!   and selectable hardware analog output filters ([`OutputFilter`]).
//! - **NSF / NSFe playback ([`NsfFile`], [`NsfPlayer`])**: built-in BCD-less
//!   MOS 6502 ([`Cpu6502`]), `$5FF6..=$5FFF` bankswitching, FDS RAM mapping,
//!   DMC DMA, and zero-allocation streaming playback.
//! - **Save states ([`Rp2a03::save_state_into`], [`Rp2a03::load_state`])**:
//!   fixed-size deterministic binary serialization.
//!
//! # Quick start
//!
//! ```rust
//! use rp2a03::{Region, Rp2a03};
//!
//! let mut apu = Rp2a03::new(Region::Ntsc);
//! apu.write_register(0x4015, 0x01); // Enable Pulse 1
//! apu.write_register(0x4000, 0xBF); // 50% duty, constant volume 15
//! apu.write_register(0x4002, 0xFD); // ~440 Hz period low
//! apu.write_register(0x4003, 0x00); // period high + length reload
//!
//! let mut frames = [[0.0_f32; 2]; 512];
//! apu.render_stereo_f32(48_000, &mut frames);
//! assert!(frames.iter().any(|[l, r]| l.abs() > 0.05 && l == r));
//! ```

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

#[cfg(doctest)]
#[doc = include_str!("../README.md")]
mod readme {}

pub mod apu;
pub mod cpu6502;
pub mod expansion;
pub mod filter;
pub mod nsf;
pub mod resample_blep;
pub mod state;

pub use apu::{Apu, ApuChannelSnapshot, DENDY_CLOCK_HZ, NTSC_CLOCK_HZ, PAL_CLOCK_HZ, Region};
pub use cpu6502::{Bus6502, Cpu6502};
pub use expansion::{
    ExpansionFlags, ExpansionSet, FdsAudio, Mmc5Audio, N163Audio, Sunsoft5bAudio, Vrc6Audio,
    Vrc7Audio,
};
pub use filter::OutputFilter;
pub use nsf::{
    ApuRegisterWrite, NSF_MAGIC, NSFE_MAGIC, NsfError, NsfFile, NsfPlayer, NsfRoutineStats,
};
pub use resample_blep::ResampleMode;
pub use state::{STATE_SIZE, StateError};

use filter::FilterState;
use resample_blep::{BLIP_BLOCK, BlepResampler, BlipBlock};

/// Standalone NES / Famicom Ricoh RP2A03 (NTSC) / RP2A07 (PAL) audio subsystem
/// with optional Famicom expansion audio chips, event-driven polyphase BLEP
/// resampling, hardware analog filtering, and deterministic binary save states.
#[derive(Debug, Clone)]
pub struct Rp2a03 {
    pub(crate) apu: Apu,
    pub(crate) expansions: ExpansionSet,
    pub(crate) clock_hz: u32,
    pub(crate) resampler: BlepResampler,
    pub(crate) filter: FilterState,
}

impl Default for Rp2a03 {
    fn default() -> Self {
        Self::new(Region::Ntsc)
    }
}

impl Rp2a03 {
    /// Creates a new RP2A03 / RP2A07 audio chip in its power-on state with
    /// [`ResampleMode::BandLimited`] (BLEP) and [`OutputFilter::DcBlock`].
    pub fn new(region: Region) -> Self {
        Self {
            apu: Apu::new(region),
            expansions: ExpansionSet::new(ExpansionFlags::NONE),
            clock_hz: region.cpu_clock_hz(),
            resampler: BlepResampler::new(ResampleMode::BandLimited),
            filter: FilterState::new(OutputFilter::DcBlock),
        }
    }

    /// Enables one or more Famicom cartridge expansion audio chips.
    pub fn with_expansions(mut self, flags: ExpansionFlags) -> Self {
        self.expansions.flags = flags;
        self
    }

    /// Overrides the nominal CPU clock rate in hertz.
    pub fn with_clock_hz(mut self, clock_hz: u32) -> Self {
        self.clock_hz = clock_hz.max(1);
        self
    }

    /// Selects the resampling quality mode (default: [`ResampleMode::BandLimited`]).
    pub fn with_resample_mode(mut self, mode: ResampleMode) -> Self {
        self.resampler.mode = mode;
        self
    }

    /// Selects the analog output filter stage (default: [`OutputFilter::DcBlock`]).
    pub fn with_output_filter(mut self, filter: OutputFilter) -> Self {
        self.filter.set_mode(filter);
        self
    }

    /// Resets the APU, all enabled expansion chips, resampler, and filter state.
    pub fn reset(&mut self) {
        self.apu.reset();
        self.expansions.reset();
        self.resampler.reset();
        self.filter.reset();
    }

    /// Active region timing.
    pub fn region(&self) -> Region {
        self.apu.region()
    }

    /// Configured CPU clock rate in hertz.
    pub fn clock_hz(&self) -> u32 {
        self.clock_hz
    }

    /// Enabled Famicom expansion audio flags.
    pub fn expansion_flags(&self) -> ExpansionFlags {
        self.expansions.flags
    }

    /// Updates enabled Famicom expansion audio flags at runtime.
    pub fn set_expansion_flags(&mut self, flags: ExpansionFlags) {
        self.expansions.flags = flags;
    }

    /// Updates the resampling mode at runtime.
    pub fn set_resample_mode(&mut self, mode: ResampleMode) {
        self.resampler.mode = mode;
    }

    /// Updates the analog output filter at runtime.
    pub fn set_output_filter(&mut self, filter: OutputFilter) {
        self.filter.set_mode(filter);
    }

    /// Sets the host channel mute mask (`bits 0..=4`: Pulse 1, Pulse 2, Triangle, Noise, DMC).
    pub fn set_mute_mask(&mut self, mask: u8) {
        self.apu.set_mute_mask(mask);
    }

    /// Returns the host channel mute mask (`bits 0..=4`).
    pub fn mute_mask(&self) -> u8 {
        self.apu.mute_mask()
    }

    /// Immutable reference to the core 5-channel [`Apu`].
    pub fn apu(&self) -> &Apu {
        &self.apu
    }

    /// Mutable reference to the core 5-channel [`Apu`].
    pub fn apu_mut(&mut self) -> &mut Apu {
        &mut self.apu
    }

    /// Immutable reference to the Famicom [`ExpansionSet`].
    pub fn expansions(&self) -> &ExpansionSet {
        &self.expansions
    }

    /// Mutable reference to the Famicom [`ExpansionSet`].
    pub fn expansions_mut(&mut self) -> &mut ExpansionSet {
        &mut self.expansions
    }

    /// Whether Frame Counter IRQ or DMC IRQ is currently asserted.
    pub fn irq_pending(&self) -> bool {
        self.apu.irq_pending()
    }

    /// Drains any accumulated DMC DMA CPU stall cycles.
    pub fn take_dmc_stall_cycles(&mut self) -> u32 {
        self.apu.take_dmc_stall_cycles()
    }

    /// Writes a core APU (`$4000..=$4017`) or enabled expansion register
    /// (with zero-filled DMC DMA reads; use [`Rp2a03::write_register_with_dma`]
    /// when hosting a live CPU memory bus).
    pub fn write_register(&mut self, addr: u16, val: u8) {
        let mut zero_dma = |_: u16| 0u8;
        self.write_register_with_dma(addr, val, &mut zero_dma);
    }

    /// Writes a core APU (`$4000..=$4017`) or enabled expansion register, using
    /// `read_mem` if `$4015` triggers an immediate DMC DMA fetch.
    pub fn write_register_with_dma<F: FnMut(u16) -> u8>(
        &mut self,
        addr: u16,
        val: u8,
        read_mem: &mut F,
    ) {
        if (0x4000..=0x4017).contains(&addr) {
            self.apu.write_register(addr, val, read_mem);
        }
        if !self.expansions.flags.is_empty() {
            let _ = self.expansions.write_register(addr, val);
        }
    }

    /// Writes directly to any enabled expansion audio chip claiming `addr`.
    pub fn write_expansion(&mut self, addr: u16, val: u8) -> bool {
        self.expansions.write_register(addr, val)
    }

    /// Reads an expansion audio register if claimed by an enabled chip.
    pub fn read_expansion(&mut self, addr: u16) -> Option<u8> {
        self.expansions.read_register(addr)
    }

    /// Reads `$4015` APU status (clearing Frame IRQ while preserving DMC IRQ
    /// and open-bus bit 5).
    pub fn read_status(&mut self, open_bus: u8) -> u8 {
        self.apu.read_status(open_bus)
    }

    /// Current instantaneous mixed DAC output (2A03 + enabled expansions, before filtering).
    #[inline(always)]
    pub fn current_mix(&self) -> f32 {
        self.apu.current_mix() + self.expansions.output()
    }

    /// Steps the core APU and enabled expansion chips by `cycles` CPU cycles
    /// without rendering host PCM (useful for NES emulators driving the bus).
    pub fn step_cycles<F: FnMut(u16) -> u8>(&mut self, cycles: u32, read_mem: &mut F) {
        self.apu.step_cycles(cycles, read_mem);
        self.expansions.step_cycles(cycles);
    }

    #[inline]
    pub(crate) fn prepare_filter(&mut self, rate_hz: u32) {
        self.filter.prepare(rate_hz);
    }

    /// Anchors BLIP per-group baseline levels to the current resting DAC state
    /// without injecting a startup DC step (used after NSF `INIT` and reset).
    pub(crate) fn sync_resampler_baseline(&mut self) {
        self.resampler.reset();
        self.filter.reset();
        self.resampler.last_apu = self.apu.current_group_levels();
        let bits = self.expansions.flags.bits();
        self.resampler.last_exp = [
            if (bits & ExpansionFlags::VRC6.bits()) != 0 {
                self.expansions.vrc6.output()
            } else {
                0.0
            },
            if (bits & ExpansionFlags::VRC7.bits()) != 0 {
                self.expansions.vrc7.output()
            } else {
                0.0
            },
            if (bits & ExpansionFlags::FDS.bits()) != 0 {
                self.expansions.fds.output()
            } else {
                0.0
            },
            if (bits & ExpansionFlags::MMC5.bits()) != 0 {
                self.expansions.mmc5.output()
            } else {
                0.0
            },
            if (bits & ExpansionFlags::N163.bits()) != 0 {
                self.expansions.n163.output()
            } else {
                0.0
            },
            if (bits & ExpansionFlags::SUNSOFT_5B.bits()) != 0 {
                self.expansions.sunsoft5b.output()
            } else {
                0.0
            },
        ];
    }

    #[inline(always)]
    pub(crate) fn cycles_until_host_sample(&self, rate_hz: u32) -> u32 {
        self.resampler.cycles_until_sample(self.clock_hz, rate_hz)
    }

    /// Renders ONLY the core 2A03 APU for `cycles` CPU cycles into `blip`.
    #[inline]
    pub(crate) fn render_apu_only_into_blip<F: FnMut(u16) -> u8>(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        blip: &mut BlipBlock,
        read_mem: &mut F,
    ) {
        self.apu.render_blip(
            cycles,
            cyc_off,
            &mut self.resampler.last_apu,
            blip,
            read_mem,
        );
    }

    /// Renders ONLY the enabled expansion chips for `cycles` CPU cycles into `blip`.
    #[inline]
    pub(crate) fn render_exp_only_into_blip(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        blip: &mut BlipBlock,
    ) {
        if !self.expansions.flags.is_empty() {
            self.expansions
                .render_blip(cycles, cyc_off, &mut self.resampler.last_exp, blip);
        }
    }

    /// Renders `cycles` CPU cycles starting at `cyc_off` directly into a
    /// stack-allocated [`BlipBlock`] using decoupled per-group loops.
    #[inline]
    pub(crate) fn render_span_into_blip<F: FnMut(u16) -> u8>(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        blip: &mut BlipBlock,
        read_mem: &mut F,
    ) {
        self.render_apu_only_into_blip(cycles, cyc_off, blip, read_mem);
        self.render_exp_only_into_blip(cycles, cyc_off, blip);
    }

    /// Scalar event-driven inner engine used for `Average` and `Nearest` modes.
    #[inline]
    pub(crate) fn advance_and_emit<F: FnMut(u16) -> u8, E: FnMut(f32)>(
        &mut self,
        mut cycles: u32,
        rate_hz: u32,
        read_mem: &mut F,
        emit: &mut E,
    ) {
        let clock_hz = self.clock_hz;
        let pal = matches!(self.apu.region, Region::Pal);
        let has_exp = !self.expansions.flags.is_empty();

        while cycles > 0 {
            let to_sample = self.resampler.cycles_until_sample(clock_hz, rate_hz);
            if to_sample == 0 {
                let raw = self.resampler.emit_sample_scalar(clock_hz);
                emit(self.filter.process(raw));
                continue;
            }

            let mut step = cycles
                .min(to_sample)
                .min(self.apu.cycles_until_next_event());
            if has_exp {
                step = step.min(self.expansions.cycles_until_next_event());
            }
            step = step.max(1);

            let level = self.apu.cached_mix
                + if has_exp {
                    self.expansions.output()
                } else {
                    0.0
                };
            self.resampler.commit_span_scalar(level, step, rate_hz);

            self.apu.advance_chunk(step, pal, read_mem);
            self.apu.recompute_mix();
            if has_exp {
                self.expansions.step_cycles(step);
            }
            cycles -= step;

            while self.resampler.phase >= i64::from(clock_hz) {
                let raw = self.resampler.emit_sample_scalar(clock_hz);
                emit(self.filter.process(raw));
            }
        }
    }

    /// Renders `out.len()` mono `f32` samples at `sample_rate_hz`.
    pub fn render_mono_f32(&mut self, sample_rate_hz: u32, out: &mut [f32]) {
        let mut zero_dma = |_: u16| 0u8;
        self.render_mono_f32_with_dma(sample_rate_hz, out, &mut zero_dma);
    }

    /// Renders `out.len()` mono `f32` samples at `sample_rate_hz` with a custom
    /// DMC DMA memory callback.
    pub fn render_mono_f32_with_dma<F: FnMut(u16) -> u8>(
        &mut self,
        sample_rate_hz: u32,
        out: &mut [f32],
        read_mem: &mut F,
    ) {
        let rate = sample_rate_hz.max(1);
        self.filter.prepare(rate);
        if self.resampler.mode == ResampleMode::BandLimited && rate <= self.clock_hz {
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let (block_cycles, mut block) =
                    self.resampler.begin_blip_block(n, self.clock_hz, rate);
                self.render_span_into_blip(block_cycles, 0, &mut block, read_mem);
                self.resampler
                    .finish_blip_block(&block, block_cycles, self.clock_hz, rate);
                self.filter.drain_blip_mono_f32(
                    &block.buf,
                    block.has_deltas,
                    &mut self.resampler.integrator,
                    &mut out[pos..pos + n],
                );
                pos += n;
            }
            self.apu.recompute_mix();
            return;
        }

        let mut idx = 0usize;
        while idx < out.len() {
            let need = self
                .resampler
                .cycles_until_sample(self.clock_hz, rate)
                .max(1);
            let mut emit = |s: f32| {
                if idx < out.len() {
                    out[idx] = s;
                    idx += 1;
                }
            };
            self.advance_and_emit(need, rate, read_mem, &mut emit);
        }
    }

    /// Renders `out.len()` stereo `f32` frames at `sample_rate_hz`.
    pub fn render_stereo_f32(&mut self, sample_rate_hz: u32, out: &mut [[f32; 2]]) {
        let mut zero_dma = |_: u16| 0u8;
        self.render_stereo_f32_with_dma(sample_rate_hz, out, &mut zero_dma);
    }

    /// Renders `out.len()` stereo `f32` frames at `sample_rate_hz` with a custom
    /// DMC DMA memory callback.
    pub fn render_stereo_f32_with_dma<F: FnMut(u16) -> u8>(
        &mut self,
        sample_rate_hz: u32,
        out: &mut [[f32; 2]],
        read_mem: &mut F,
    ) {
        let rate = sample_rate_hz.max(1);
        self.filter.prepare(rate);
        if self.resampler.mode == ResampleMode::BandLimited && rate <= self.clock_hz {
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let (block_cycles, mut block) =
                    self.resampler.begin_blip_block(n, self.clock_hz, rate);
                self.render_span_into_blip(block_cycles, 0, &mut block, read_mem);
                self.resampler
                    .finish_blip_block(&block, block_cycles, self.clock_hz, rate);
                self.filter.drain_blip_stereo_f32(
                    &block.buf,
                    block.has_deltas,
                    &mut self.resampler.integrator,
                    &mut out[pos..pos + n],
                );
                pos += n;
            }
            self.apu.recompute_mix();
            return;
        }

        let mut idx = 0usize;
        while idx < out.len() {
            let need = self
                .resampler
                .cycles_until_sample(self.clock_hz, rate)
                .max(1);
            let mut emit = |s: f32| {
                if idx < out.len() {
                    out[idx] = [s, s];
                    idx += 1;
                }
            };
            self.advance_and_emit(need, rate, read_mem, &mut emit);
        }
    }

    /// Renders `out.len()` stereo `i16` PCM frames at `sample_rate_hz`.
    pub fn render_stereo_i16(&mut self, sample_rate_hz: u32, out: &mut [[i16; 2]]) {
        let rate = sample_rate_hz.max(1);
        self.filter.prepare(rate);
        let mut zero_dma = |_: u16| 0u8;
        if self.resampler.mode == ResampleMode::BandLimited && rate <= self.clock_hz {
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let (block_cycles, mut block) =
                    self.resampler.begin_blip_block(n, self.clock_hz, rate);
                self.render_span_into_blip(block_cycles, 0, &mut block, &mut zero_dma);
                self.resampler
                    .finish_blip_block(&block, block_cycles, self.clock_hz, rate);
                self.filter.drain_blip_stereo_i16(
                    &block.buf,
                    block.has_deltas,
                    &mut self.resampler.integrator,
                    &mut out[pos..pos + n],
                );
                pos += n;
            }
            self.apu.recompute_mix();
            return;
        }

        let mut idx = 0usize;
        while idx < out.len() {
            let need = self
                .resampler
                .cycles_until_sample(self.clock_hz, rate)
                .max(1);
            let mut emit = |s: f32| {
                if idx < out.len() {
                    let v = (s * 32_767.0).clamp(-32_768.0, 32_767.0) as i16;
                    out[idx] = [v, v];
                    idx += 1;
                }
            };
            self.advance_and_emit(need, rate, &mut zero_dma, &mut emit);
        }
    }

    /// Additively mixes `out.len()` stereo `f32` frames scaled by `gain`.
    pub fn mix_stereo_f32(&mut self, sample_rate_hz: u32, gain: f32, out: &mut [[f32; 2]]) {
        let rate = sample_rate_hz.max(1);
        self.filter.prepare(rate);
        let mut zero_dma = |_: u16| 0u8;
        if self.resampler.mode == ResampleMode::BandLimited && rate <= self.clock_hz {
            let mut tmp = [0.0_f32; BLIP_BLOCK];
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let (block_cycles, mut block) =
                    self.resampler.begin_blip_block(n, self.clock_hz, rate);
                self.render_span_into_blip(block_cycles, 0, &mut block, &mut zero_dma);
                self.resampler
                    .finish_blip_block(&block, block_cycles, self.clock_hz, rate);
                self.filter.drain_blip_mono_f32(
                    &block.buf,
                    block.has_deltas,
                    &mut self.resampler.integrator,
                    &mut tmp[..n],
                );
                for (dst, &s) in out[pos..pos + n].iter_mut().zip(&tmp[..n]) {
                    let g = s * gain;
                    dst[0] += g;
                    dst[1] += g;
                }
                pos += n;
            }
            return;
        }

        let mut idx = 0usize;
        while idx < out.len() {
            let need = self
                .resampler
                .cycles_until_sample(self.clock_hz, rate)
                .max(1);
            let mut emit = |s: f32| {
                if idx < out.len() {
                    let g = s * gain;
                    out[idx][0] += g;
                    out[idx][1] += g;
                    idx += 1;
                }
            };
            self.advance_and_emit(need, rate, &mut zero_dma, &mut emit);
        }
    }

    /// Serializes the core RP2A03/RP2A07 APU, resampler, and filter state into `out`.
    pub fn save_state_into(&self, out: &mut [u8]) -> Result<usize, StateError> {
        state::save_into(self, out)
    }

    /// Atomically restores core RP2A03/RP2A07 state from `bytes` (leaving `self`
    /// unchanged if validation fails).
    pub fn load_state(&mut self, bytes: &[u8]) -> Result<(), StateError> {
        state::load_from(self, bytes)
    }
}
