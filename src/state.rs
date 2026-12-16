//! Deterministic, atomic binary save states for [`crate::Rp2a03`] (`#![no_std]`).

use crate::Rp2a03;
use crate::apu::{Apu, Region};
use crate::expansion::ExpansionFlags;
use crate::filter::OutputFilter;
use crate::resample_blep::ResampleMode;

const STATE_MAGIC: [u8; 4] = *b"RP2A";
const STATE_VERSION: u16 = 1;

/// Exact byte length of a serialized [`Rp2a03`] core APU + resampler + filter snapshot.
pub const STATE_SIZE: usize = 320;

/// Errors returned by [`Rp2a03::save_state_into`] or [`Rp2a03::load_state`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateError {
    /// Destination buffer is smaller than [`STATE_SIZE`], or input length differs.
    InvalidLength { expected: usize, actual: usize },
    /// Missing `"RP2A"` magic bytes.
    InvalidMagic,
    /// Snapshot version does not match this library version.
    UnsupportedVersion(u16),
    /// Enum discriminant or field invariant is invalid.
    CorruptData,
}

impl core::fmt::Display for StateError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidLength { expected, actual } => {
                write!(f, "invalid state length: expected {expected}, got {actual}")
            }
            Self::InvalidMagic => f.write_str("invalid rp2a03 state magic"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported rp2a03 state version {v}"),
            Self::CorruptData => f.write_str("corrupt rp2a03 state payload"),
        }
    }
}

impl core::error::Error for StateError {}

struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Writer<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn u8(&mut self, v: u8) {
        self.buf[self.pos] = v;
        self.pos += 1;
    }
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }
    fn u16(&mut self, v: u16) {
        self.buf[self.pos..self.pos + 2].copy_from_slice(&v.to_le_bytes());
        self.pos += 2;
    }
    fn u32(&mut self, v: u32) {
        self.buf[self.pos..self.pos + 4].copy_from_slice(&v.to_le_bytes());
        self.pos += 4;
    }
    fn u64(&mut self, v: u64) {
        self.buf[self.pos..self.pos + 8].copy_from_slice(&v.to_le_bytes());
        self.pos += 8;
    }
    fn f64(&mut self, v: f64) {
        self.u64(v.to_bits());
    }
    fn i64(&mut self, v: i64) {
        self.buf[self.pos..self.pos + 8].copy_from_slice(&v.to_le_bytes());
        self.pos += 8;
    }
    fn f32(&mut self, v: f32) {
        self.u32(v.to_bits());
    }
}

struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn u8(&mut self) -> u8 {
        let v = self.buf[self.pos];
        self.pos += 1;
        v
    }
    fn bool(&mut self) -> Result<bool, StateError> {
        match self.u8() {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(StateError::CorruptData),
        }
    }
    fn u16(&mut self) -> u16 {
        let v = u16::from_le_bytes([self.buf[self.pos], self.buf[self.pos + 1]]);
        self.pos += 2;
        v
    }
    fn u32(&mut self) -> u32 {
        let v = u32::from_le_bytes([
            self.buf[self.pos],
            self.buf[self.pos + 1],
            self.buf[self.pos + 2],
            self.buf[self.pos + 3],
        ]);
        self.pos += 4;
        v
    }
    fn f64(&mut self) -> Result<f64, StateError> {
        let v = f64::from_bits(self.u64());
        if v.is_finite() {
            Ok(v)
        } else {
            Err(StateError::CorruptData)
        }
    }
    fn u64(&mut self) -> u64 {
        let mut a = [0u8; 8];
        a.copy_from_slice(&self.buf[self.pos..self.pos + 8]);
        self.pos += 8;
        u64::from_le_bytes(a)
    }
    fn i64(&mut self) -> i64 {
        let mut a = [0u8; 8];
        a.copy_from_slice(&self.buf[self.pos..self.pos + 8]);
        self.pos += 8;
        i64::from_le_bytes(a)
    }
    fn f32(&mut self) -> Result<f32, StateError> {
        let v = f32::from_bits(self.u32());
        if v.is_finite() {
            Ok(v)
        } else {
            Err(StateError::CorruptData)
        }
    }
}

pub(crate) fn save_into(chip: &Rp2a03, out: &mut [u8]) -> Result<usize, StateError> {
    if out.len() < STATE_SIZE {
        return Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: out.len(),
        });
    }
    out[..STATE_SIZE].fill(0);
    let mut w = Writer::new(out);
    for b in STATE_MAGIC {
        w.u8(b);
    }
    w.u16(STATE_VERSION);
    w.u8(match chip.apu.region {
        Region::Ntsc => 0,
        Region::Pal => 1,
        Region::Dendy => 2,
    });
    w.u8(chip.expansions.flags.bits());
    w.u32(chip.clock_hz);
    w.u8(match chip.resampler.mode {
        ResampleMode::BandLimited => 0,
        ResampleMode::Average => 1,
        ResampleMode::Nearest => 2,
    });
    match chip.filter.mode() {
        OutputFilter::None => {
            w.u8(0);
            w.f32(0.0);
        }
        OutputFilter::DcBlock => {
            w.u8(1);
            w.f32(0.0);
        }
        OutputFilter::NesAnalog => {
            w.u8(2);
            w.f32(0.0);
        }
        OutputFilter::LowPass(hz) => {
            w.u8(3);
            w.f32(hz);
        }
    }

    // Core APU state
    let a = &chip.apu;
    for p in [&a.pulse1, &a.pulse2] {
        w.bool(p.enabled);
        w.u8(p.duty);
        w.u8(p.duty_pos);
        w.bool(p.length_halt);
        w.u8(p.length_counter);
        w.bool(p.envelope.start);
        w.bool(p.envelope.loop_flag);
        w.bool(p.envelope.constant_volume);
        w.u8(p.envelope.volume_or_period);
        w.u8(p.envelope.divider);
        w.u8(p.envelope.decay_level);
        w.bool(p.sweep_enabled);
        w.u8(p.sweep_period);
        w.bool(p.sweep_negate);
        w.u8(p.sweep_shift);
        w.bool(p.sweep_reload);
        w.u8(p.sweep_divider);
        w.u16(p.timer_period);
        w.u16(p.timer_counter);
    }

    w.bool(a.triangle.enabled);
    w.bool(a.triangle.control_flag);
    w.u8(a.triangle.linear_reload_value);
    w.bool(a.triangle.linear_reload_flag);
    w.u8(a.triangle.linear_counter);
    w.u8(a.triangle.length_counter);
    w.u16(a.triangle.timer_period);
    w.u16(a.triangle.timer_counter);
    w.u8(a.triangle.step_pos);

    w.bool(a.noise.enabled);
    w.bool(a.noise.length_halt);
    w.u8(a.noise.length_counter);
    w.bool(a.noise.envelope.start);
    w.bool(a.noise.envelope.loop_flag);
    w.bool(a.noise.envelope.constant_volume);
    w.u8(a.noise.envelope.volume_or_period);
    w.u8(a.noise.envelope.divider);
    w.u8(a.noise.envelope.decay_level);
    w.bool(a.noise.mode);
    w.u8(a.noise.period_index);
    w.u16(a.noise.timer_counter);
    w.u16(a.noise.lfsr);

    w.bool(a.dmc.irq_enabled);
    w.bool(a.dmc.irq_flag);
    w.bool(a.dmc.loop_flag);
    w.u8(a.dmc.rate_index);
    w.u8(a.dmc.output_level);
    w.u8(a.dmc.sample_addr_reg);
    w.u8(a.dmc.sample_len_reg);
    w.u16(a.dmc.current_addr);
    w.u16(a.dmc.bytes_remaining);
    match a.dmc.sample_buffer {
        Some(b) => {
            w.u8(1);
            w.u8(b);
        }
        None => {
            w.u8(0);
            w.u8(0);
        }
    }
    w.u8(a.dmc.shift_register);
    w.u8(a.dmc.bits_remaining);
    w.bool(a.dmc.silence);
    w.u16(a.dmc.timer_counter);
    w.u32(a.dmc.pending_dma_stalls);

    w.u64(a.cpu_cycle);
    w.u32(a.frame_cycle);
    w.bool(a.frame_mode_5step);
    w.bool(a.irq_inhibit);
    w.bool(a.frame_irq);
    w.u8(a.frame_reset_delay);
    w.u8(a.mute_mask);

    // Resampler & Filter state
    w.i64(chip.resampler.phase);
    w.f64(chip.resampler.integrator);
    for &v in &chip.resampler.last_apu {
        w.f32(v);
    }
    for &e in &chip.resampler.last_exp {
        w.f32(e);
    }
    for &s in &chip.resampler.tail {
        w.f32(s);
    }
    w.f32(chip.resampler.last_level);
    w.f32(chip.resampler.box_accum);
    w.u32(chip.resampler.box_cycles);
    for f in chip.filter.snapshot_fields() {
        w.f32(f);
    }

    debug_assert!(w.pos <= STATE_SIZE);
    Ok(STATE_SIZE)
}

pub(crate) fn load_from(chip: &mut Rp2a03, bytes: &[u8]) -> Result<(), StateError> {
    if bytes.len() != STATE_SIZE {
        return Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: bytes.len(),
        });
    }
    if bytes[..4] != STATE_MAGIC {
        return Err(StateError::InvalidMagic);
    }
    let mut r = Reader::new(&bytes[4..]);
    let version = r.u16();
    if version != STATE_VERSION {
        return Err(StateError::UnsupportedVersion(version));
    }

    let region = match r.u8() {
        0 => Region::Ntsc,
        1 => Region::Pal,
        2 => Region::Dendy,
        _ => return Err(StateError::CorruptData),
    };
    let exp_flags = ExpansionFlags::from_bits(r.u8());
    let clock_hz = r.u32();
    if clock_hz == 0 {
        return Err(StateError::CorruptData);
    }
    let resample_mode = match r.u8() {
        0 => ResampleMode::BandLimited,
        1 => ResampleMode::Average,
        2 => ResampleMode::Nearest,
        _ => return Err(StateError::CorruptData),
    };
    let filter_disc = r.u8();
    let filter_hz = r.f32()?;
    let filter_mode = match filter_disc {
        0 => OutputFilter::None,
        1 => OutputFilter::DcBlock,
        2 => OutputFilter::NesAnalog,
        3 if filter_hz > 0.0 => OutputFilter::LowPass(filter_hz),
        _ => return Err(StateError::CorruptData),
    };

    let mut next = Rp2a03::new(region)
        .with_expansions(exp_flags)
        .with_clock_hz(clock_hz)
        .with_resample_mode(resample_mode)
        .with_output_filter(filter_mode);

    let a: &mut Apu = &mut next.apu;
    for p in [&mut a.pulse1, &mut a.pulse2] {
        p.enabled = r.bool()?;
        p.duty = r.u8() & 3;
        p.duty_pos = r.u8() & 7;
        p.length_halt = r.bool()?;
        p.length_counter = r.u8();
        p.envelope.start = r.bool()?;
        p.envelope.loop_flag = r.bool()?;
        p.envelope.constant_volume = r.bool()?;
        p.envelope.volume_or_period = r.u8() & 0x0F;
        p.envelope.divider = r.u8() & 0x0F;
        p.envelope.decay_level = r.u8() & 0x0F;
        p.sweep_enabled = r.bool()?;
        p.sweep_period = r.u8() & 0x07;
        p.sweep_negate = r.bool()?;
        p.sweep_shift = r.u8() & 0x07;
        p.sweep_reload = r.bool()?;
        p.sweep_divider = r.u8() & 0x07;
        p.timer_period = r.u16() & 0x07FF;
        p.timer_counter = r.u16().clamp(1, 4096);
    }

    a.triangle.enabled = r.bool()?;
    a.triangle.control_flag = r.bool()?;
    a.triangle.linear_reload_value = r.u8() & 0x7F;
    a.triangle.linear_reload_flag = r.bool()?;
    a.triangle.linear_counter = r.u8() & 0x7F;
    a.triangle.length_counter = r.u8();
    a.triangle.timer_period = r.u16() & 0x07FF;
    a.triangle.timer_counter = r.u16().clamp(1, 2048);
    a.triangle.step_pos = r.u8() & 31;

    a.noise.enabled = r.bool()?;
    a.noise.length_halt = r.bool()?;
    a.noise.length_counter = r.u8();
    a.noise.envelope.start = r.bool()?;
    a.noise.envelope.loop_flag = r.bool()?;
    a.noise.envelope.constant_volume = r.bool()?;
    a.noise.envelope.volume_or_period = r.u8() & 0x0F;
    a.noise.envelope.divider = r.u8() & 0x0F;
    a.noise.envelope.decay_level = r.u8() & 0x0F;
    a.noise.mode = r.bool()?;
    a.noise.period_index = r.u8() & 0x0F;
    a.noise.timer_counter = r.u16().clamp(1, 4068);
    a.noise.lfsr = (r.u16() & 0x7FFF).max(1);

    a.dmc.irq_enabled = r.bool()?;
    a.dmc.irq_flag = r.bool()?;
    a.dmc.loop_flag = r.bool()?;
    a.dmc.rate_index = r.u8() & 0x0F;
    a.dmc.output_level = r.u8() & 0x7F;
    a.dmc.sample_addr_reg = r.u8();
    a.dmc.sample_len_reg = r.u8();
    a.dmc.current_addr = r.u16();
    a.dmc.bytes_remaining = r.u16();
    let has_buf = r.bool()?;
    let buf_val = r.u8();
    a.dmc.sample_buffer = if has_buf { Some(buf_val) } else { None };
    a.dmc.shift_register = r.u8();
    a.dmc.bits_remaining = r.u8().clamp(1, 8);
    a.dmc.silence = r.bool()?;
    a.dmc.timer_counter = r.u16().clamp(1, 428);
    a.dmc.pending_dma_stalls = r.u32();

    a.cpu_cycle = r.u64();
    a.frame_cycle = r.u32();
    a.frame_mode_5step = r.bool()?;
    a.irq_inhibit = r.bool()?;
    a.frame_irq = r.bool()?;
    a.frame_reset_delay = r.u8().min(4);
    a.mute_mask = r.u8() & 0x1F;
    a.recompute_mix();

    next.resampler.phase = r.i64();
    next.resampler.integrator = r.f64()?;
    for slot in &mut next.resampler.last_apu {
        *slot = r.f32()?;
    }
    for slot in &mut next.resampler.last_exp {
        *slot = r.f32()?;
    }
    for slot in &mut next.resampler.tail {
        *slot = r.f32()?;
    }
    next.resampler.last_level = r.f32()?;
    next.resampler.box_accum = r.f32()?;
    next.resampler.box_cycles = r.u32();
    let mut ff = [0.0_f32; 8];
    for slot in &mut ff {
        *slot = r.f32()?;
    }
    next.filter.restore_fields(ff);

    *chip = next;
    Ok(())
}
