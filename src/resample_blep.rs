//! Event-driven polyphase band-limited impulse (BLIP) resampler for the
//! 1.789773 MHz / 1.662607 MHz RP2A03/RP2A07 audio clock (`#![no_std]`).
//!
//! Uses a 16-byte-aligned 128-phase × 8-tap Blackman-windowed `f32` sinc
//! impulse table (32 bytes per phase row, auto-vectorizing directly to 2 SSE2
//! `mulps`/`addps` ops on baseline x86-64 and 1 AVX2 FMA) with exact `i64`
//! zero-drift rational timing and commutative block-batched delta accumulation.

/// Resampling quality mode for converting CPU-clocked APU output to host PCM.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum ResampleMode {
    /// Event-driven 128-phase × 8-tap Blackman-windowed sinc BLIP resampler
    /// (sub-cycle step placement, zero DC drift).
    #[default]
    BandLimited,
    /// Exact cycle-weighted boxcar integration over each host sample window.
    Average,
    /// Point-sampled output at each host sample boundary (fastest).
    Nearest,
}

pub(crate) const BLIP_TAPS: usize = 8;
pub(crate) const BLIP_BLOCK: usize = 1024;
const BLIP_PHASE_BITS: u32 = 7;
const BLIP_PHASES: usize = 1 << BLIP_PHASE_BITS;

/// Compile-time `sin(x)` via Cody-Waite range reduction to `[-pi/2, pi/2]` and
/// a degree-11 minimax-grade Taylor polynomial.
const fn const_sin(mut x: f64) -> f64 {
    const PI: f64 = core::f64::consts::PI;
    const TWO_PI: f64 = core::f64::consts::TAU;
    const HALF_PI: f64 = core::f64::consts::FRAC_PI_2;

    while x > PI {
        x -= TWO_PI;
    }
    while x < -PI {
        x += TWO_PI;
    }
    if x > HALF_PI {
        x = PI - x;
    } else if x < -HALF_PI {
        x = -PI - x;
    }
    let x2 = x * x;
    x * (1.0
        - x2 * (1.0 / 6.0
            - x2 * (1.0 / 120.0
                - x2 * (1.0 / 5040.0 - x2 * (1.0 / 362_880.0 - x2 / 39_916_800.0)))))
}

const fn const_cos(x: f64) -> f64 {
    const_sin(x + core::f64::consts::FRAC_PI_2)
}

#[repr(align(16))]
struct AlignedKernel([[f32; BLIP_TAPS]; BLIP_PHASES]);

/// Generates `BLIP_PHASES` rows of 8-tap Blackman-windowed sinc impulse bins,
/// normalized so each phase sums to `1.0`.
const fn build_blip_kernel() -> AlignedKernel {
    const PI: f64 = core::f64::consts::PI;
    const CUTOFF: f64 = 0.86;
    const HALF_WIN: f64 = 3.5;
    const WIN_WIDTH: f64 = 7.0;
    const INTEGRATE_STEPS: usize = 64;

    let mut table = [[0.0_f32; BLIP_TAPS]; BLIP_PHASES];
    let mut phase = 0usize;
    while phase < BLIP_PHASES {
        let frac = (phase as f64 + 0.5) / (BLIP_PHASES as f64);
        let mut bins = [0.0_f64; BLIP_TAPS];
        let mut total = 0.0_f64;

        let mut k = 0usize;
        while k < BLIP_TAPS {
            let mut bin_sum = 0.0_f64;
            let mut j = 0usize;
            while j < INTEGRATE_STEPS {
                let pos = (k as f64) + ((j as f64) + 0.5) / (INTEGRATE_STEPS as f64);
                let t = pos - (HALF_WIN + frac);
                if t >= -HALF_WIN && t <= HALF_WIN {
                    let u = (t + HALF_WIN) / WIN_WIDTH;
                    let win = 0.42 - 0.5 * const_cos(2.0 * PI * u) + 0.08 * const_cos(4.0 * PI * u);
                    let x = PI * CUTOFF * t;
                    let sinc = if x > -1e-9 && x < 1e-9 {
                        CUTOFF
                    } else {
                        CUTOFF * const_sin(x) / x
                    };
                    bin_sum += sinc * win;
                }
                j += 1;
            }
            bins[k] = bin_sum;
            total += bin_sum;
            k += 1;
        }

        let inv_total = 1.0 / total;
        let mut sum_f32 = 0.0_f64;
        let mut k = 0usize;
        while k < BLIP_TAPS {
            let v = (bins[k] * inv_total) as f32;
            table[phase][k] = v;
            sum_f32 += v as f64;
            k += 1;
        }
        let center = if frac < 0.5 { 3 } else { 4 };
        table[phase][center] = ((table[phase][center] as f64) + (1.0 - sum_f32)) as f32;
        phase += 1;
    }
    AlignedKernel(table)
}

static BLIP_KERNEL: AlignedKernel = build_blip_kernel();

/// Stack-allocated delta accumulator for a single block of up to [`BLIP_BLOCK`]
/// host output samples.
///
/// Additions are commutative and associative, allowing independent channels
/// (2A03 Pulses, 2A03 TND, and every Famicom expansion chip) to emit their
/// transitions directly into the same block in tight per-channel loops.
pub(crate) struct BlipBlock {
    pub(crate) buf: [f32; BLIP_BLOCK + BLIP_TAPS],
    pub(crate) len: usize,
    pub(crate) base_q32: u64,
    pub(crate) step_q32: u64,
    pub(crate) has_deltas: bool,
}

impl BlipBlock {
    /// Creates an empty reusable stack block.
    #[inline]
    pub(crate) fn empty() -> Self {
        Self {
            buf: [0.0_f32; BLIP_BLOCK + BLIP_TAPS],
            len: 0,
            base_q32: 0,
            step_q32: 0,
            has_deltas: false,
        }
    }

    /// Re-initializes an existing stack block in-place (zero struct-copy overhead).
    #[inline]
    pub(crate) fn prepare(
        &mut self,
        len: usize,
        base_q32: u64,
        step_q32: u64,
        tail: &[f32; BLIP_TAPS],
    ) {
        let clamped = len.min(BLIP_BLOCK);
        self.buf[..BLIP_TAPS].copy_from_slice(tail);
        self.buf[BLIP_TAPS..clamped + BLIP_TAPS].fill(0.0);
        self.len = clamped;
        self.base_q32 = base_q32;
        self.step_q32 = step_q32;
        self.has_deltas = tail.iter().any(|&x| x != 0.0);
    }

    /// Initializes a stack block seeded with the previous block's 8-tap tail.
    #[inline]
    pub(crate) fn new(len: usize, base_q32: u64, step_q32: u64, tail: &[f32; BLIP_TAPS]) -> Self {
        let mut buf = [0.0_f32; BLIP_BLOCK + BLIP_TAPS];
        buf[..BLIP_TAPS].copy_from_slice(tail);
        let has_deltas = tail.iter().any(|&x| x != 0.0);
        Self {
            buf,
            len: len.min(BLIP_BLOCK),
            base_q32,
            step_q32,
            has_deltas,
        }
    }

    /// Converts a CPU cycle offset within the current block to Q32 sample position.
    #[inline(always)]
    pub(crate) fn cycle_to_q32(&self, cycle_offset: u32) -> u64 {
        self.base_q32
            .wrapping_add(u64::from(cycle_offset).wrapping_mul(self.step_q32))
    }

    /// Injects a non-zero band-limited step of normalized amplitude `delta` at
    /// Q32 fractional sample position `pos_q32`.
    #[inline(always)]
    pub(crate) fn add_delta_q32_nonzero(&mut self, pos_q32: u64, delta: f32) {
        self.has_deltas = true;
        let idx = ((pos_q32 >> 32) as usize).min(BLIP_BLOCK);
        let phase = ((pos_q32 >> (32 - BLIP_PHASE_BITS)) as usize) & (BLIP_PHASES - 1);
        let kernel = &BLIP_KERNEL.0[phase];
        let dst = &mut self.buf[idx..idx + BLIP_TAPS];
        for k in 0..BLIP_TAPS {
            dst[k] += delta * kernel[k];
        }
    }

    /// Injects a band-limited step of normalized amplitude `delta` at Q32
    /// fractional sample position `pos_q32`.
    #[inline(always)]
    pub(crate) fn add_delta_q32(&mut self, pos_q32: u64, delta: f32) {
        if delta == 0.0 {
            return;
        }
        self.add_delta_q32_nonzero(pos_q32, delta);
    }

    /// Fast phase-matched 2-tap linear step injection for high-rate 1-bit DPCM
    /// (±2 LSB = -48 dB steps): preserves exact DC sum and exact group delay
    /// (`3.5 + frac`) matching the 8-tap sinc kernel.
    #[inline(always)]
    pub(crate) fn add_delta_linear_q32(&mut self, pos_q32: u64, delta: f32) {
        self.has_deltas = true;
        let idx = ((pos_q32 >> 32) as usize).min(BLIP_BLOCK);
        let frac = f32::from((pos_q32 >> 16) as u16) * (1.0 / 65_536.0);
        let d1 = delta * frac;
        self.buf[idx + 3] += delta - d1;
        self.buf[idx + 4] += d1;
    }

    /// Injects a band-limited step at CPU cycle offset `cycle_offset` within this block.
    #[inline(always)]
    pub(crate) fn add_delta_at_cycle(&mut self, cycle_offset: u32, delta: f32) {
        if delta != 0.0 {
            let pos_q32 = self.cycle_to_q32(cycle_offset);
            self.add_delta_q32(pos_q32, delta);
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct BlepResampler {
    pub(crate) mode: ResampleMode,
    /// Exact rational phase numerator in `[0, clock_hz)`: advances by
    /// `out_rate` per CPU cycle and subtracts `clock_hz` per emitted sample.
    pub(crate) phase: i64,
    /// Running BLIP integrator (`f64` for negligible drift across hours).
    pub(crate) integrator: f64,
    /// 8-sample BLIP impulse overlap carried across block boundaries.
    pub(crate) tail: [f32; BLIP_TAPS],
    /// Last emitted normalized levels `[pulse, triangle, noise, dmc]`.
    pub(crate) last_apu: [f32; 4],
    pub(crate) last_exp: [f32; 6],
    /// Scalar state for `Average` and `Nearest` modes.
    pub(crate) last_level: f32,
    pub(crate) box_accum: f32,
    pub(crate) box_cycles: u32,
    /// Cached Q32 `out_rate / clock_hz` ratio to avoid per-block divisions.
    cached_clock_hz: u32,
    cached_rate_hz: u32,
    cached_step_q32: u64,
}

impl Default for BlepResampler {
    fn default() -> Self {
        Self::new(ResampleMode::BandLimited)
    }
}

impl BlepResampler {
    pub(crate) fn new(mode: ResampleMode) -> Self {
        Self {
            mode,
            phase: 0,
            integrator: 0.0,
            tail: [0.0; BLIP_TAPS],
            last_apu: [0.0; 4],
            last_exp: [0.0; 6],
            last_level: 0.0,
            box_accum: 0.0,
            box_cycles: 0,
            cached_clock_hz: 0,
            cached_rate_hz: 0,
            cached_step_q32: 0,
        }
    }

    pub(crate) fn reset(&mut self) {
        let mode = self.mode;
        *self = Self::new(mode);
    }

    #[inline(always)]
    pub(crate) fn step_q32(&mut self, clock_hz: u32, out_rate_hz: u32) -> u64 {
        if self.cached_clock_hz != clock_hz || self.cached_rate_hz != out_rate_hz {
            self.cached_clock_hz = clock_hz;
            self.cached_rate_hz = out_rate_hz;
            self.cached_step_q32 =
                ((u128::from(out_rate_hz) << 32) / u128::from(clock_hz.max(1))) as u64;
        }
        self.cached_step_q32
    }

    /// Re-initializes an existing [`BlipBlock`] in-place and returns the exact
    /// number of CPU cycles required to produce `samples` host samples.
    #[inline]
    pub(crate) fn begin_blip_block_into(
        &mut self,
        samples: usize,
        clock_hz: u32,
        out_rate_hz: u32,
        block: &mut BlipBlock,
    ) -> u32 {
        let step_q32 = self.step_q32(clock_hz, out_rate_hz);
        let base_q32 = if self.phase > 0 {
            (((self.phase as u128) << 32) / u128::from(clock_hz.max(1))) as u64
        } else {
            0
        };
        let need_num = i64::from(samples as u32) * i64::from(clock_hz) - self.phase;
        let block_cycles = if need_num <= 0 {
            0
        } else {
            ((need_num + i64::from(out_rate_hz) - 1) / i64::from(out_rate_hz)) as u32
        };
        block.prepare(samples, base_q32, step_q32, &self.tail);
        block_cycles
    }

    /// Exact number of CPU cycles required to produce `samples` host samples,
    /// plus a stack-allocated [`BlipBlock`] seeded with `self.tail`.
    #[inline]
    pub(crate) fn begin_blip_block(
        &mut self,
        samples: usize,
        clock_hz: u32,
        out_rate_hz: u32,
    ) -> (u32, BlipBlock) {
        let step_q32 = self.step_q32(clock_hz, out_rate_hz);
        let base_q32 = if self.phase > 0 {
            (((self.phase as u128) << 32) / u128::from(clock_hz.max(1))) as u64
        } else {
            0
        };
        let need_num = i64::from(samples as u32) * i64::from(clock_hz) - self.phase;
        let block_cycles = if need_num <= 0 {
            0
        } else {
            ((need_num + i64::from(out_rate_hz) - 1) / i64::from(out_rate_hz)) as u32
        };
        let block = BlipBlock::new(samples, base_q32, step_q32, &self.tail);
        (block_cycles, block)
    }

    /// Advances exact rational phase for a completed `BlipBlock` and saves its
    /// 8-tap overlap tail for the next block.
    #[inline]
    pub(crate) fn finish_blip_block(
        &mut self,
        block: &BlipBlock,
        block_cycles: u32,
        clock_hz: u32,
        out_rate_hz: u32,
    ) {
        let n = block.len;
        self.tail.copy_from_slice(&block.buf[n..n + BLIP_TAPS]);
        self.phase += i64::from(block_cycles) * i64::from(out_rate_hz)
            - i64::from(n as u32) * i64::from(clock_hz);
    }

    /// Computes how many whole CPU cycles remain until the next host sample
    /// boundary (used by `Average` and `Nearest` modes).
    #[inline(always)]
    pub(crate) fn cycles_until_sample(&self, clock_hz: u32, out_rate_hz: u32) -> u32 {
        let rem = i64::from(clock_hz) - self.phase;
        if rem <= 0 {
            return 0;
        }
        let step = i64::from(out_rate_hz);
        ((rem + step - 1) / step) as u32
    }

    /// Advances `Average` / `Nearest` resampler by `cycles` CPU cycles at `level`.
    #[inline(always)]
    pub(crate) fn commit_span_scalar(&mut self, level: f32, cycles: u32, out_rate_hz: u32) {
        match self.mode {
            ResampleMode::Average => {
                self.last_level = level;
                self.box_accum += level * (cycles as f32);
                self.box_cycles += cycles;
                self.phase += i64::from(cycles) * i64::from(out_rate_hz);
            }
            ResampleMode::Nearest | ResampleMode::BandLimited => {
                self.last_level = level;
                self.phase += i64::from(cycles) * i64::from(out_rate_hz);
            }
        }
    }

    /// Consumes one host output sample for `Average` / `Nearest` modes.
    #[inline(always)]
    pub(crate) fn emit_sample_scalar(&mut self, clock_hz: u32) -> f32 {
        self.phase -= i64::from(clock_hz);
        match self.mode {
            ResampleMode::Average => {
                let out = if self.box_cycles > 0 {
                    self.box_accum / (self.box_cycles as f32)
                } else {
                    self.last_level
                };
                self.box_accum = 0.0;
                self.box_cycles = 0;
                out
            }
            ResampleMode::Nearest | ResampleMode::BandLimited => self.last_level,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blip_kernel_sums_to_one_and_converges_cleanly_to_unit_step() {
        for (p, row) in BLIP_KERNEL.0.iter().enumerate() {
            let sum: f64 = row.iter().map(|&t| f64::from(t)).sum();
            assert!((sum - 1.0).abs() < 1e-6, "phase {p} sum mismatch: {sum}");
        }

        let tail = [0.0_f32; BLIP_TAPS];
        let mut block = BlipBlock::new(24, 0, 1u64 << 32, &tail);
        block.add_delta_q32(0x4000_0000, 1.0); // frac = 0.25

        let mut acc = 0.0_f64;
        let mut samples = [0.0_f32; 24];
        for (i, slot) in samples.iter_mut().enumerate() {
            acc += f64::from(block.buf[i]);
            *slot = acc as f32;
        }
        assert!(samples[0].abs() < 0.01, "leading sample {}", samples[0]);
        assert!(
            samples[3] > 0.35 && samples[3] < 0.85,
            "mid sample {}",
            samples[3]
        );
        assert!(
            (samples[20] - 1.0).abs() < 1e-6,
            "settled sample {}",
            samples[20]
        );
    }

    #[test]
    fn blip_zero_drift_on_opposite_steps_at_different_phases() {
        let tail = [0.0_f32; BLIP_TAPS];
        let mut block = BlipBlock::new(32, 0, 1u64 << 32, &tail);
        block.add_delta_q32(0x4CCD_0000, 1.0); // sample 0, frac ~0.3
        block.add_delta_q32((1u64 << 32) | 0xB333_0000, -1.0); // sample 1, frac ~0.7

        let mut acc = 0.0_f64;
        for &v in &block.buf[..32] {
            acc += f64::from(v);
        }
        assert!(acc.abs() < 1e-6, "integrator drifted: {acc}");
    }
}
