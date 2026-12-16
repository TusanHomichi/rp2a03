//! `#![no_std]` output analog filter stages for NES / Famicom audio.
//!
//! Models the documented NES hardware 3-stage analog filter chain
//! (90 Hz high-pass → 440 Hz high-pass → 14 kHz low-pass), a simple
//! 20 Hz DC blocker, or a custom single-pole low-pass filter.

/// Optional `#![no_std]` analog output filter applied after resampling.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum OutputFilter {
    /// Unfiltered resampled DAC output.
    None,
    /// Single-pole ~20 Hz DC blocker (removes the positive bias of the
    /// unipolar non-linear 2A03 DAC without rolling off bass).
    #[default]
    DcBlock,
    /// Real NES / Famicom hardware analog output path:
    /// 90 Hz 1st-order HPF → 440 Hz 1st-order HPF → 14 kHz 1st-order LPF.
    NesAnalog,
    /// 20 Hz DC blocker followed by a single-pole low-pass filter at the given
    /// cutoff frequency in hertz.
    LowPass(f32),
}

const TAU: f32 = core::f32::consts::TAU;

/// Deterministic `#![no_std]` approximation of `exp(-x)` for `x >= 0`.
#[inline]
fn exp_neg(x: f32) -> f32 {
    if x <= 0.0 {
        return 1.0;
    }
    if x >= 20.0 {
        return 0.0;
    }
    // Range-reduce via squaring: exp(-x) = (exp(-x / 16))^16
    let u = -x * (1.0 / 16.0);
    let mut t = 1.0 + u * (1.0 + u * (0.5 + u * (1.0 / 6.0 + u * (1.0 / 24.0))));
    t *= t;
    t *= t;
    t *= t;
    t *= t;
    t.clamp(0.0, 1.0)
}

#[derive(Debug, Clone, Copy, Default)]
struct Hpf1 {
    prev_in: f32,
    prev_out: f32,
    r: f32,
}

impl Hpf1 {
    #[inline]
    fn configure(&mut self, cutoff_hz: f32, sample_rate_hz: u32) {
        let sr = (sample_rate_hz.max(1)) as f32;
        self.r = exp_neg(TAU * cutoff_hz / sr);
    }

    #[inline(always)]
    fn process(&mut self, x: f32) -> f32 {
        let y = x - self.prev_in + self.r * self.prev_out;
        self.prev_in = x;
        self.prev_out = y;
        y
    }

    #[inline]
    fn reset(&mut self) {
        self.prev_in = 0.0;
        self.prev_out = 0.0;
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct Lpf1 {
    prev_out: f32,
    alpha: f32,
}

impl Lpf1 {
    #[inline]
    fn configure(&mut self, cutoff_hz: f32, sample_rate_hz: u32) {
        let sr = (sample_rate_hz.max(1)) as f32;
        let a = 1.0 - exp_neg(TAU * cutoff_hz.max(1.0) / sr);
        self.alpha = a.clamp(0.0, 1.0);
    }

    #[inline(always)]
    fn process(&mut self, x: f32) -> f32 {
        let y = self.prev_out + self.alpha * (x - self.prev_out);
        self.prev_out = y;
        y
    }

    #[inline]
    fn reset(&mut self) {
        self.prev_out = 0.0;
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct FilterState {
    mode: OutputFilter,
    configured_rate: u32,
    hpf1: Hpf1,
    hpf2: Hpf1,
    lpf: Lpf1,
    /// Parallel partial-fraction state & coefficients for `NesAnalog`
    /// (`H_d(z) = sum_i c_i / (1 - p_i z^-1)`), mathematically identical to
    /// the 3-stage cascade `90 Hz HPF -> 440 Hz HPF -> 14 kHz LPF` while
    /// cutting the serial IIR critical path latency by 3×.
    pf_s: [f32; 3],
    pf_p: [f32; 3],
    pf_c: [f32; 3],
}

#[inline(always)]
fn f32_to_i16_stereo_scaled(src: &[f32], scale: f32, out: &mut [[i16; 2]]) {
    // IEEE-754 magic-bias conversion: for any finite x in [-32768.0, 32767.0],
    // adding 1.5 * 2^23 aligns the integer part into the low 16 mantissa bits
    // in exact two's complement (rounded to nearest-even), allowing LLVM to
    // auto-vectorize 4–8 stereo frames at once via SSE2 mulps/maxps/cmpltps/addps/packssdw!
    const MAGIC: f32 = 12_582_912.0;
    for (dst, &x) in out.iter_mut().zip(src.iter()) {
        let s = ((x * scale).clamp(-32_768.0, 32_767.0) + MAGIC).to_bits() as i16;
        *dst = [s, s];
    }
}

#[inline(always)]
fn f32_to_i16_stereo(src: &[f32], out: &mut [[i16; 2]]) {
    const MAGIC: f32 = 12_582_912.0;
    for (dst, &x) in out.iter_mut().zip(src.iter()) {
        let s = (x.clamp(-32_768.0, 32_767.0) + MAGIC).to_bits() as i16;
        *dst = [s, s];
    }
}

#[inline(always)]
fn simd4_add(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3]]
}

#[inline(always)]
fn simd4_scale(a: [f32; 4], s: f32) -> [f32; 4] {
    [a[0] * s, a[1] * s, a[2] * s, a[3] * s]
}

impl Default for FilterState {
    fn default() -> Self {
        Self::new(OutputFilter::DcBlock)
    }
}

/// Flushes tiny subnormal-approaching filter states to zero to avoid x86-64
/// denormal floating-point microcode penalties during silent passages.
#[inline(always)]
fn flush_denormal(x: f32) -> f32 {
    if x.abs() < 1e-15 { 0.0 } else { x }
}

impl FilterState {
    pub(crate) fn new(mode: OutputFilter) -> Self {
        Self {
            mode,
            configured_rate: 0,
            hpf1: Hpf1::default(),
            hpf2: Hpf1::default(),
            lpf: Lpf1::default(),
            pf_s: [0.0; 3],
            pf_p: [0.0; 3],
            pf_c: [0.0; 3],
        }
    }

    pub(crate) fn mode(&self) -> OutputFilter {
        self.mode
    }

    pub(crate) fn set_mode(&mut self, mode: OutputFilter) {
        if self.mode != mode {
            self.mode = mode;
            self.configured_rate = 0;
            self.reset();
        }
    }

    pub(crate) fn reset(&mut self) {
        self.hpf1.reset();
        self.hpf2.reset();
        self.lpf.reset();
        self.pf_s = [0.0; 3];
    }

    #[inline]
    pub(crate) fn prepare(&mut self, sample_rate_hz: u32) {
        if self.configured_rate == sample_rate_hz {
            return;
        }
        self.configured_rate = sample_rate_hz;
        match self.mode {
            OutputFilter::None => {}
            OutputFilter::DcBlock => {
                self.hpf1.configure(20.0, sample_rate_hz);
            }
            OutputFilter::NesAnalog => {
                self.hpf1.configure(90.0, sample_rate_hz);
                self.hpf2.configure(440.0, sample_rate_hz);
                self.lpf.configure(14_000.0, sample_rate_hz);
                let p1 = f64::from(self.hpf1.r);
                let p2 = f64::from(self.hpf2.r);
                let a3 = f64::from(self.lpf.alpha);
                let p3 = 1.0 - a3;
                let c1 = a3 * p1 * (p1 - 1.0) / ((p1 - p2) * (p1 - p3));
                let c2 = a3 * p2 * (p2 - 1.0) / ((p2 - p1) * (p2 - p3));
                let c3 = a3 * p3 * (p3 - 1.0) / ((p3 - p1) * (p3 - p2));
                self.pf_p = [p1 as f32, p2 as f32, p3 as f32];
                self.pf_c = [c1 as f32, c2 as f32, c3 as f32];
            }
            OutputFilter::LowPass(cutoff_hz) => {
                self.hpf1.configure(20.0, sample_rate_hz);
                self.lpf.configure(cutoff_hz, sample_rate_hz);
            }
        }
    }

    #[inline(always)]
    pub(crate) fn process(&mut self, sample: f32) -> f32 {
        match self.mode {
            OutputFilter::None => sample,
            OutputFilter::DcBlock => self.hpf1.process(sample),
            OutputFilter::NesAnalog => {
                let s = self.hpf1.process(sample);
                let s = self.hpf2.process(s);
                self.lpf.process(s)
            }
            OutputFilter::LowPass(_) => {
                let s = self.hpf1.process(sample);
                self.lpf.process(s)
            }
        }
    }

    /// Integrates/filters `delta_buf[..out.len()]` in a branch-free loop.
    ///
    /// For high-pass-fronted modes (`DcBlock`, `NesAnalog`, `LowPass`), the
    /// first-order HPF identity `y[n] = (x[n] - x[n-1]) + r * y[n-1]` is fed
    /// directly by the BLIP impulse `d[n] = x[n] - x[n-1]`, eliminating the
    /// running integrator from the critical dependency chain.
    #[inline]
    pub(crate) fn drain_blip_mono_f32(
        &mut self,
        delta_buf: &[f32],
        has_deltas: bool,
        integrator: &mut f64,
        out: &mut [f32],
    ) {
        let deltas = &delta_buf[..out.len()];
        match self.mode {
            OutputFilter::None => {
                if !has_deltas {
                    out.fill(*integrator as f32);
                    return;
                }
                let mut acc = *integrator;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    acc += f64::from(d);
                    *dst = acc as f32;
                }
                *integrator = acc;
            }
            OutputFilter::DcBlock => {
                if !has_deltas && self.hpf1.prev_out == 0.0 {
                    out.fill(0.0);
                    return;
                }
                let mut y1 = self.hpf1.prev_out;
                let r1 = self.hpf1.r;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    y1 = d + r1 * y1;
                    *dst = y1;
                }
                self.hpf1.prev_out = flush_denormal(y1);
            }
            OutputFilter::NesAnalog => {
                if !has_deltas && self.pf_s[0] == 0.0 && self.pf_s[1] == 0.0 && self.pf_s[2] == 0.0
                {
                    out.fill(0.0);
                    return;
                }
                let [mut s0, mut s1, mut s2] = self.pf_s;
                let [p0, p1, p2] = self.pf_p;
                let [c0, c1, c2] = self.pf_c;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    s0 = p0 * s0 + c0 * d;
                    s1 = p1 * s1 + c1 * d;
                    s2 = p2 * s2 + c2 * d + 1e-18_f32;
                    *dst = (s0 + s1) + s2;
                }
                self.pf_s = [flush_denormal(s0), flush_denormal(s1), flush_denormal(s2)];
            }
            OutputFilter::LowPass(_) => {
                if !has_deltas && self.hpf1.prev_out == 0.0 && self.lpf.prev_out == 0.0 {
                    out.fill(0.0);
                    return;
                }
                let mut y1 = self.hpf1.prev_out;
                let r1 = self.hpf1.r;
                let mut y3 = self.lpf.prev_out;
                let a3 = self.lpf.alpha;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    y1 = d + r1 * y1;
                    y3 += a3 * (y1 - y3);
                    *dst = y3;
                }
                self.hpf1.prev_out = flush_denormal(y1);
                self.lpf.prev_out = flush_denormal(y3);
            }
        }
    }

    #[inline]
    pub(crate) fn drain_blip_stereo_f32(
        &mut self,
        delta_buf: &[f32],
        has_deltas: bool,
        integrator: &mut f64,
        out: &mut [[f32; 2]],
    ) {
        let deltas = &delta_buf[..out.len()];
        match self.mode {
            OutputFilter::None => {
                if !has_deltas {
                    let y = *integrator as f32;
                    out.fill([y, y]);
                    return;
                }
                let mut acc = *integrator;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    acc += f64::from(d);
                    let y = acc as f32;
                    *dst = [y, y];
                }
                *integrator = acc;
            }
            OutputFilter::DcBlock => {
                if !has_deltas && self.hpf1.prev_out == 0.0 {
                    out.fill([0.0, 0.0]);
                    return;
                }
                let mut y1 = self.hpf1.prev_out;
                let r1 = self.hpf1.r;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    y1 = d + r1 * y1;
                    *dst = [y1, y1];
                }
                self.hpf1.prev_out = flush_denormal(y1);
            }
            OutputFilter::NesAnalog => {
                if !has_deltas && self.pf_s[0] == 0.0 && self.pf_s[1] == 0.0 && self.pf_s[2] == 0.0
                {
                    out.fill([0.0, 0.0]);
                    return;
                }
                let [mut s0, mut s1, mut s2] = self.pf_s;
                let [p0, p1, p2] = self.pf_p;
                let [c0, c1, c2] = self.pf_c;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    s0 = p0 * s0 + c0 * d;
                    s1 = p1 * s1 + c1 * d;
                    s2 = p2 * s2 + c2 * d + 1e-18_f32;
                    let y = (s0 + s1) + s2;
                    *dst = [y, y];
                }
                self.pf_s = [flush_denormal(s0), flush_denormal(s1), flush_denormal(s2)];
            }
            OutputFilter::LowPass(_) => {
                if !has_deltas && self.hpf1.prev_out == 0.0 && self.lpf.prev_out == 0.0 {
                    out.fill([0.0, 0.0]);
                    return;
                }
                let mut y1 = self.hpf1.prev_out;
                let r1 = self.hpf1.r;
                let mut y3 = self.lpf.prev_out;
                let a3 = self.lpf.alpha;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    y1 = d + r1 * y1;
                    y3 += a3 * (y1 - y3);
                    *dst = [y3, y3];
                }
                self.hpf1.prev_out = flush_denormal(y1);
                self.lpf.prev_out = flush_denormal(y3);
            }
        }
    }

    #[inline]
    pub(crate) fn drain_blip_stereo_i16(
        &mut self,
        delta_buf: &[f32],
        has_deltas: bool,
        integrator: &mut f64,
        out: &mut [[i16; 2]],
    ) {
        let deltas = &delta_buf[..out.len()];
        match self.mode {
            OutputFilter::None => {
                if !has_deltas {
                    let s = ((*integrator as f32) * 32_767.0) as i16;
                    out.fill([s, s]);
                    return;
                }
                let mut acc = *integrator;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    acc += f64::from(d);
                    let s = ((acc as f32) * 32_767.0) as i16;
                    *dst = [s, s];
                }
                *integrator = acc;
            }
            OutputFilter::DcBlock => {
                if !has_deltas && self.hpf1.prev_out == 0.0 {
                    out.fill([0, 0]);
                    return;
                }
                // 4-step parallel prefix recurrence in normalized f32 (eliminates
                // per-sample scalar * 32767.0) processed in register-resident
                // 16-sample blocks (zero 4 KiB stack memset!) into SSE2 i16 output.
                let r1 = self.hpf1.r;
                let r2 = r1 * r1;
                let r3 = r2 * r1;
                let r4 = r2 * r2;
                let mut y = self.hpf1.prev_out;
                let (d_chunks, d_rem) = deltas.as_chunks::<16>();
                let (o_chunks, o_rem) = out.as_chunks_mut::<16>();
                for (dc, oc) in d_chunks.iter().zip(o_chunks.iter_mut()) {
                    let mut buf = [0.0_f32; 16];
                    for k in 0..4 {
                        let base = k * 4;
                        let d0 = dc[base];
                        let d1 = dc[base + 1];
                        let d2 = dc[base + 2];
                        let d3 = dc[base + 3];
                        let t1 = r1 * d0 + d1;
                        let t2 = r1 * t1 + d2;
                        let t3 = r1 * t2 + d3;
                        buf[base] = r1 * y + d0;
                        buf[base + 1] = r2 * y + t1;
                        buf[base + 2] = r3 * y + t2;
                        y = r4 * y + t3;
                        buf[base + 3] = y;
                    }
                    f32_to_i16_stereo_scaled(&buf, 32_767.0, oc);
                }
                for (&d, dst) in d_rem.iter().zip(o_rem.iter_mut()) {
                    y = d + r1 * y;
                    let s = (y * 32_767.0) as i16;
                    *dst = [s, s];
                }
                self.hpf1.prev_out = flush_denormal(y);
            }
            OutputFilter::NesAnalog => {
                if !has_deltas && self.pf_s[0] == 0.0 && self.pf_s[1] == 0.0 && self.pf_s[2] == 0.0
                {
                    out.fill([0, 0]);
                    return;
                }
                // Factor each pole's gain c_k out of the recurrence:
                //   u_k[n] = p_k * u_k[n-1] + d[n],  y[n] = c0*u0 + c1*u1 + c2*u2
                // Eliminates all per-sample c_k * d multiplies and lets the 3-pole
                // linear combination run in 4-wide SSE2 mulps + addps with zero
                // horizontal lane extractions!
                let [p0, p1, p2] = self.pf_p;
                let [c0_raw, c1_raw, c2_raw] = self.pf_c;
                let mut u0 = if c0_raw != 0.0 {
                    self.pf_s[0] / c0_raw
                } else {
                    0.0
                };
                let mut u1 = if c1_raw != 0.0 {
                    self.pf_s[1] / c1_raw
                } else {
                    0.0
                };
                let mut u2 = if c2_raw != 0.0 {
                    self.pf_s[2] / c2_raw
                } else {
                    0.0
                };
                let c0 = c0_raw * 32_767.0;
                let c1 = c1_raw * 32_767.0;
                let c2 = c2_raw * 32_767.0;

                let p0_2 = p0 * p0;
                let p0_3 = p0_2 * p0;
                let p0_4 = p0_2 * p0_2;
                let p1_2 = p1 * p1;
                let p1_3 = p1_2 * p1;
                let p1_4 = p1_2 * p1_2;
                let p2_2 = p2 * p2;
                let p2_3 = p2_2 * p2;
                let p2_4 = p2_2 * p2_2;

                let (d_chunks, d_rem) = deltas.as_chunks::<16>();
                let (o_chunks, o_rem) = out.as_chunks_mut::<16>();
                for (dc, oc) in d_chunks.iter().zip(o_chunks.iter_mut()) {
                    let mut buf = [0.0_f32; 16];
                    for k in 0..4 {
                        let base = k * 4;
                        let d0 = dc[base];
                        let d1 = dc[base + 1];
                        let d2 = dc[base + 2];
                        let d3 = dc[base + 3];

                        let t0_1 = p0 * d0 + d1;
                        let t0_2 = p0 * t0_1 + d2;
                        let t0_3 = p0 * t0_2 + d3;
                        let v0 = [
                            p0 * u0 + d0,
                            p0_2 * u0 + t0_1,
                            p0_3 * u0 + t0_2,
                            p0_4 * u0 + t0_3,
                        ];
                        u0 = v0[3];

                        let t1_1 = p1 * d0 + d1;
                        let t1_2 = p1 * t1_1 + d2;
                        let t1_3 = p1 * t1_2 + d3;
                        let v1 = [
                            p1 * u1 + d0,
                            p1_2 * u1 + t1_1,
                            p1_3 * u1 + t1_2,
                            p1_4 * u1 + t1_3,
                        ];
                        u1 = v1[3];

                        let t2_1 = p2 * d0 + d1;
                        let t2_2 = p2 * t2_1 + d2;
                        let t2_3 = p2 * t2_2 + d3 + 1e-18_f32;
                        let v2 = [
                            p2 * u2 + d0,
                            p2_2 * u2 + t2_1,
                            p2_3 * u2 + t2_2,
                            p2_4 * u2 + t2_3,
                        ];
                        u2 = v2[3];

                        let y = simd4_add(
                            simd4_add(simd4_scale(v0, c0), simd4_scale(v1, c1)),
                            simd4_scale(v2, c2),
                        );
                        buf[base] = y[0];
                        buf[base + 1] = y[1];
                        buf[base + 2] = y[2];
                        buf[base + 3] = y[3];
                    }
                    f32_to_i16_stereo(&buf, oc);
                }
                for (&d, dst) in d_rem.iter().zip(o_rem.iter_mut()) {
                    u0 = p0 * u0 + d;
                    u1 = p1 * u1 + d;
                    u2 = p2 * u2 + d + 1e-18_f32;
                    let o = ((c0 * u0 + c1 * u1) + c2 * u2) as i16;
                    *dst = [o, o];
                }
                self.pf_s = [
                    flush_denormal(u0 * c0_raw),
                    flush_denormal(u1 * c1_raw),
                    flush_denormal(u2 * c2_raw),
                ];
            }
            OutputFilter::LowPass(_) => {
                if !has_deltas && self.hpf1.prev_out == 0.0 && self.lpf.prev_out == 0.0 {
                    out.fill([0, 0]);
                    return;
                }
                let mut y1 = self.hpf1.prev_out * 32_767.0;
                let r1 = self.hpf1.r;
                let mut y3 = self.lpf.prev_out * 32_767.0;
                let a3 = self.lpf.alpha;
                for (&d, dst) in deltas.iter().zip(out.iter_mut()) {
                    y1 = d * 32_767.0 + r1 * y1;
                    y3 += a3 * (y1 - y3);
                    let s = y3 as i16;
                    *dst = [s, s];
                }
                const INV: f32 = 1.0 / 32_767.0;
                self.hpf1.prev_out = flush_denormal(y1 * INV);
                self.lpf.prev_out = flush_denormal(y3 * INV);
            }
        }
    }

    pub(crate) fn snapshot_fields(&self) -> [f32; 8] {
        [
            self.hpf1.prev_in,
            self.hpf1.prev_out,
            self.hpf2.prev_in,
            self.hpf2.prev_out,
            self.lpf.prev_out,
            self.pf_s[0],
            self.pf_s[1],
            self.pf_s[2],
        ]
    }

    pub(crate) fn restore_fields(&mut self, fields: [f32; 8]) {
        self.hpf1.prev_in = fields[0];
        self.hpf1.prev_out = fields[1];
        self.hpf2.prev_in = fields[2];
        self.hpf2.prev_out = fields[3];
        self.lpf.prev_out = fields[4];
        self.pf_s = [fields[5], fields[6], fields[7]];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nes_analog_parallel_partial_fractions_match_cascade_exactly() {
        let mut cascade = FilterState::new(OutputFilter::NesAnalog);
        let mut parallel = FilterState::new(OutputFilter::NesAnalog);
        cascade.prepare(48_000);
        parallel.prepare(48_000);

        let mut deltas = [0.0_f32; 512];
        deltas[0] = 0.5;
        deltas[17] = -0.35;
        deltas[64] = 0.42;
        deltas[200] = -0.57;

        let mut expected = [0.0_f32; 512];
        let mut acc = 0.0_f32;
        for i in 0..512 {
            acc += deltas[i];
            expected[i] = cascade.process(acc);
        }

        let mut actual = [0.0_f32; 512];
        let mut integ = 0.0_f64;
        parallel.drain_blip_mono_f32(&deltas, true, &mut integ, &mut actual);

        for i in 0..512 {
            let diff = (expected[i] - actual[i]).abs();
            assert!(
                diff < 1e-5,
                "sample {i} mismatch: cascade={} parallel={} diff={diff}",
                expected[i],
                actual[i]
            );
        }

        // Also verify stereo i16 parallel-prefix + magic-bias conversion matches within 1 LSB.
        let mut parallel_i16 = FilterState::new(OutputFilter::NesAnalog);
        parallel_i16.prepare(48_000);
        let mut actual_i16 = [[0i16; 2]; 512];
        let mut integ_i16 = 0.0_f64;
        parallel_i16.drain_blip_stereo_i16(&deltas, true, &mut integ_i16, &mut actual_i16);
        for i in 0..512 {
            let want = (expected[i] * 32_767.0).clamp(-32_768.0, 32_767.0).round() as i16;
            assert_eq!(actual_i16[i][0], actual_i16[i][1]);
            assert!(
                (i32::from(actual_i16[i][0]) - i32::from(want)).abs() <= 1,
                "i16 sample {i} mismatch: want={want} got={}",
                actual_i16[i][0]
            );
        }
    }

    #[test]
    fn f32_to_i16_magic_handles_extremes_and_rounding() {
        let input = [
            -1e9_f32, -32_768.6, -32_768.0, -1.0, -0.4, 0.0, 0.4, 1.0, 32_767.0, 32_767.9, 1e9,
        ];
        let expected = [
            -32_768i16, -32_768, -32_768, -1, 0, 0, 0, 1, 32_767, 32_767, 32_767,
        ];
        let mut out = [[0i16; 2]; 11];
        f32_to_i16_stereo(&input, &mut out);
        for (i, (&want, &got)) in expected.iter().zip(out.iter()).enumerate() {
            assert_eq!(got, [want, want], "mismatch at index {i} for {}", input[i]);
        }
    }
}
