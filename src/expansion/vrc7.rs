//! Clean-room Konami VRC7 (Yamaha OPLL / YM2413-derived) 6-channel 2-operator
//! FM synthesizer (`$9010` address select, `$9030` data write).
//!
//! Clocks at `CPU / 36` (~49,716 Hz on NTSC), implements the 15 public
//! hardware-dumped VRC7 ROM instrument patches plus 1 custom user patch
//! (`$00..=$07`), AM/PM LFO, KSL/KSR, half-sine & full-sine waveforms,
//! modulator feedback, ADSR + sustain-release envelopes, and 2-operator FM.

use crate::resample_blep::BlipBlock;

const SAMPLE_DIVIDER: u32 = 36;

/// Public hardware-dumped VRC7 built-in instrument patches (`1..=15`, 8 bytes
/// each matching `$00..=$07` register layout; documented on nesdev.org).
#[rustfmt::skip]
const VRC7_PATCHES: [[u8; 8]; 16] = [
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // 0: custom ($00..=$07)
    [0x03, 0x21, 0x05, 0x06, 0xE8, 0x81, 0x42, 0x27], // 1: Buzzy Bell
    [0x13, 0x41, 0x14, 0x0D, 0xD8, 0xF6, 0x23, 0x12], // 2: Guitar
    [0x11, 0x11, 0x08, 0x08, 0xFA, 0xB2, 0x20, 0x12], // 3: Wurly
    [0x31, 0x61, 0x0C, 0x07, 0xA8, 0x64, 0x61, 0x27], // 4: Flute
    [0x32, 0x21, 0x1E, 0x06, 0xE1, 0x76, 0x01, 0x28], // 5: Clarinet
    [0x02, 0x01, 0x06, 0x00, 0xA3, 0xE2, 0xF4, 0xF4], // 6: Synth
    [0x21, 0x61, 0x1D, 0x07, 0x82, 0x81, 0x11, 0x07], // 7: Trumpet
    [0x23, 0x21, 0x22, 0x17, 0xA2, 0x72, 0x01, 0x17], // 8: Organ
    [0x35, 0x11, 0x25, 0x00, 0x40, 0x73, 0x72, 0x01], // 9: Bells
    [0xB5, 0x01, 0x0F, 0x0F, 0xA8, 0xA5, 0x51, 0x02], // 10: Vibes
    [0x17, 0xC1, 0x24, 0x07, 0xF8, 0xF8, 0x22, 0x12], // 11: Vibraphone
    [0x71, 0x23, 0x11, 0x06, 0x65, 0x74, 0x18, 0x16], // 12: Tutti
    [0x01, 0x02, 0xD3, 0x05, 0xC9, 0x95, 0x03, 0x02], // 13: Fretless
    [0x61, 0x63, 0x0C, 0x00, 0x94, 0xC0, 0x33, 0xF6], // 14: Synth Bass
    [0x21, 0x72, 0x0D, 0x00, 0xC1, 0xD5, 0x56, 0x06], // 15: Sweep
];

/// OPLL frequency multiplier table (in half-units, i.e. 2× actual multiplier).
const MULT_2X: [u32; 16] = [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 20, 24, 24, 30, 30];

/// OPLL KSL attenuation table by F-number top 4 bits (in 0.375 dB steps).
const KSL_TABLE: [u8; 16] = [
    0, 24, 32, 37, 40, 43, 45, 47, 48, 50, 51, 52, 53, 54, 55, 56,
];

/// Compile-time 1024-entry full sine wave in `[-1.0, 1.0]`.
const fn build_sine_table() -> [f32; 1024] {
    const PI: f64 = core::f64::consts::PI;
    let mut table = [0.0_f32; 1024];
    let mut i = 0usize;
    while i < 1024 {
        let mut x = (i as f64) * (2.0 * PI / 1024.0);
        // Range-reduce to [-pi/2, pi/2]
        if x > PI {
            x -= 2.0 * PI;
        }
        if x > PI * 0.5 {
            x = PI - x;
        } else if x < -PI * 0.5 {
            x = -PI - x;
        }
        let x2 = x * x;
        let s = x
            * (1.0
                - x2 * (1.0 / 6.0
                    - x2 * (1.0 / 120.0
                        - x2 * (1.0 / 5040.0 - x2 * (1.0 / 362_880.0 - x2 / 39_916_800.0)))));
        table[i] = s as f32;
        i += 1;
    }
    table
}

/// 128-entry OPLL envelope attenuation table (`0` = 0 dB = 1.0, `127` = silence,
/// 0.375 dB per step = `10^(-0.375/20)` per step).
const fn build_eg_gain_table() -> [f32; 128] {
    // 10^(-0.375 / 20) = 0.9577456835664943
    const STEP: f64 = 0.957_745_683_566_494_3;
    let mut table = [0.0_f32; 128];
    let mut amp = 1.0_f64;
    let mut i = 0usize;
    while i < 127 {
        table[i] = amp as f32;
        amp *= STEP;
        i += 1;
    }
    table[127] = 0.0;
    table
}

/// Compile-time 1024-entry full sine wave in `[-2048, +2048]`.
const fn build_sine_i16() -> [i16; 1024] {
    const PI: f64 = core::f64::consts::PI;
    let mut table = [0i16; 1024];
    let mut i = 0usize;
    while i < 1024 {
        let mut x = (i as f64) * (2.0 * PI / 1024.0);
        if x > PI {
            x -= 2.0 * PI;
        }
        if x > PI * 0.5 {
            x = PI - x;
        } else if x < -PI * 0.5 {
            x = -PI - x;
        }
        let x2 = x * x;
        let s = x
            * (1.0
                - x2 * (1.0 / 6.0
                    - x2 * (1.0 / 120.0
                        - x2 * (1.0 / 5040.0 - x2 * (1.0 / 362_880.0 - x2 / 39_916_800.0)))));
        let scaled = s * 2048.0;
        table[i] = if scaled >= 0.0 {
            (scaled + 0.5) as i16
        } else {
            (scaled - 0.5) as i16
        };
        i += 1;
    }
    table
}

/// Compile-time 1024-entry half-sine wave (`max(0, sin)` in `[0, +2048]`).
const fn build_half_sine_i16(full: &[i16; 1024]) -> [i16; 1024] {
    let mut table = [0i16; 1024];
    let mut i = 0usize;
    while i < 1024 {
        table[i] = if full[i] > 0 { full[i] } else { 0 };
        i += 1;
    }
    table
}

/// 128-entry OPLL envelope gain table in Q12 (`0` = 4096, `127` = 0,
/// 0.375 dB/step), padded to 256 entries with zeroes so `atten` needs no clamp!
const fn build_eg_gain_u16() -> [u16; 256] {
    const STEP: f64 = 0.957_745_683_566_494_3;
    let mut table = [0u16; 256];
    let mut amp = 1.0_f64;
    let mut i = 0usize;
    while i < 127 {
        table[i] = (amp * 4096.0 + 0.5) as u16;
        amp *= STEP;
        i += 1;
    }
    table
}

static SINE_TABLE: [f32; 1024] = build_sine_table();
static EG_GAIN: [f32; 128] = build_eg_gain_table();
static SINE_I16: [i16; 1024] = build_sine_i16();
static HALF_SINE_I16: [i16; 1024] = build_half_sine_i16(&SINE_I16);
static EG_GAIN_U16: [u16; 256] = build_eg_gain_u16();

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
enum EgStage {
    #[default]
    Off,
    Attack,
    Decay,
    Sustain,
    Release,
}

#[derive(Debug, Clone, Copy, Default)]
struct FmOp {
    phase: u32,    // 19-bit phase (top 10 bits index SINE_TABLE)
    eg_level: u32, // 7.16 fixed-point attenuation (0..=127<<16)
    eg_stage: EgStage,
    prev_out: f32,
    prev_out2: f32,
}

impl FmOp {
    #[inline]
    fn key_on(&mut self) {
        self.phase = 0;
        self.eg_stage = EgStage::Attack;
        self.eg_level = 127 << 16;
    }

    #[inline]
    fn key_off(&mut self) {
        if self.eg_stage != EgStage::Off {
            self.eg_stage = EgStage::Release;
        }
    }

    #[inline]
    fn step_eg(
        &mut self,
        ar_dr: u8,
        sl_rr: u8,
        eg_sustained: bool,
        sustain_flag: bool,
        ksr_offset: u8,
    ) {
        let ar = ar_dr >> 4;
        let dr = ar_dr & 0x0F;
        let sl = sl_rr >> 4;
        let rr = sl_rr & 0x0F;
        let rate_step = |rate: u8| -> u32 {
            if rate == 0 {
                return 0;
            }
            let r = (u32::from(rate) * 4 + u32::from(ksr_offset)).min(63);
            let shift = r >> 2;
            let base = 4 + (r & 3);
            (base << shift).min(127 << 16)
        };

        let sl_target = if sl == 15 {
            127 << 16
        } else {
            (u32::from(sl) * 8) << 16
        };
        match self.eg_stage {
            EgStage::Off => self.eg_level = 127 << 16,
            EgStage::Attack => {
                if ar == 0x0F {
                    self.eg_level = 0;
                    self.eg_stage = EgStage::Decay;
                } else {
                    let step = rate_step(ar) << 2;
                    let dec = ((self.eg_level >> 16) * step) >> 3;
                    let dec = dec.max(step >> 1);
                    if self.eg_level <= dec {
                        self.eg_level = 0;
                        self.eg_stage = EgStage::Decay;
                    } else {
                        self.eg_level -= dec;
                    }
                }
            }
            EgStage::Decay => {
                let inc = rate_step(dr);
                self.eg_level = (self.eg_level + inc).min(127 << 16);
                if self.eg_level >= sl_target {
                    self.eg_level = sl_target;
                    self.eg_stage = EgStage::Sustain;
                }
            }
            EgStage::Sustain => {
                if !eg_sustained {
                    let inc = rate_step(rr);
                    self.eg_level = (self.eg_level + inc).min(127 << 16);
                    if self.eg_level >= (127 << 16) {
                        self.eg_stage = EgStage::Off;
                    }
                }
            }
            EgStage::Release => {
                let rel_rate = if sustain_flag {
                    5
                } else if eg_sustained {
                    rr
                } else {
                    7
                };
                let inc = rate_step(rel_rate);
                self.eg_level = (self.eg_level + inc).min(127 << 16);
                if self.eg_level >= (127 << 16) {
                    self.eg_stage = EgStage::Off;
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct Vrc7Channel {
    fnum: u16, // 9-bit
    block: u8, // 3-bit octave
    key_on: bool,
    sustain: bool,
    inst: u8,
    vol: u8,
    mod_op: FmOp,
    car_op: FmOp,
}

/// Konami VRC7 6-channel 2-operator OPLL FM synthesizer.
#[derive(Debug, Clone)]
pub struct Vrc7Audio {
    addr: u8,
    custom_patch: [u8; 8],
    channels: [Vrc7Channel; 6],
    div_rem: u32,
    lfo_phase: u32,
    last_out: f32,
    mute_mask: u8,
}

impl Default for Vrc7Audio {
    fn default() -> Self {
        Self::new()
    }
}

impl Vrc7Audio {
    pub fn new() -> Self {
        Self {
            addr: 0,
            custom_patch: [0; 8],
            channels: [Vrc7Channel::default(); 6],
            div_rem: SAMPLE_DIVIDER,
            lfo_phase: 0,
            last_out: 0.0,
            mute_mask: 0,
        }
    }

    pub fn reset(&mut self) {
        let mute = self.mute_mask;
        *self = Self::new();
        self.mute_mask = mute;
    }

    /// Sets host mute mask (`bits 0..=5`: FM channels 0..=5).
    pub fn set_mute_mask(&mut self, mask: u8) {
        self.mute_mask = mask & 0x3F;
    }

    pub fn write_register(&mut self, addr: u16, val: u8) -> bool {
        match addr {
            0x9010 => {
                self.addr = val;
                true
            }
            0x9028 | 0x9030 => {
                let r = self.addr;
                match r {
                    0x00..=0x07 => self.custom_patch[usize::from(r)] = val,
                    0x10..=0x15 => {
                        let ch = usize::from(r - 0x10);
                        self.channels[ch].fnum = (self.channels[ch].fnum & 0x0100) | u16::from(val);
                    }
                    0x20..=0x25 => {
                        let ch = usize::from(r - 0x20);
                        let c = &mut self.channels[ch];
                        c.fnum = (c.fnum & 0x00FF) | (u16::from(val & 0x01) << 8);
                        c.block = (val >> 1) & 0x07;
                        let next_key = (val & 0x10) != 0;
                        c.sustain = (val & 0x20) != 0;
                        if next_key && !c.key_on {
                            c.mod_op.key_on();
                            c.car_op.key_on();
                        } else if !next_key && c.key_on {
                            c.car_op.key_off();
                        }
                        c.key_on = next_key;
                    }
                    0x30..=0x35 => {
                        let ch = usize::from(r - 0x30);
                        self.channels[ch].inst = (val >> 4) & 0x0F;
                        self.channels[ch].vol = val & 0x0F;
                    }
                    _ => {}
                }
                true
            }
            _ => false,
        }
    }

    #[inline]
    fn has_active_voice(&self) -> bool {
        self.channels
            .iter()
            .any(|c| c.key_on || c.car_op.eg_stage != EgStage::Off)
    }

    #[inline]
    fn step_sample(&mut self) {
        self.lfo_phase = self.lfo_phase.wrapping_add(1);
        let am_lfo = {
            // ~3.7 Hz triangle AM (up to ~4.8 dB = ~12 EG steps)
            let p = ((self.lfo_phase >> 7) & 0xFF) as i32;
            let tri = if p < 128 { p } else { 255 - p };
            ((tri * 12) >> 7) as u32
        };
        let pm_lfo = SINE_TABLE[((self.lfo_phase >> 5) & 1023) as usize];

        let mut mix = 0.0_f32;
        for ch_idx in 0..6 {
            let c = &mut self.channels[ch_idx];
            if !c.key_on && c.car_op.eg_stage == EgStage::Off {
                continue;
            }
            let patch = if c.inst == 0 {
                self.custom_patch
            } else {
                VRC7_PATCHES[usize::from(c.inst & 0x0F)]
            };

            let mod_am = (patch[0] & 0x80) != 0;
            let mod_pm = (patch[0] & 0x40) != 0;
            let mod_eg_sus = (patch[0] & 0x20) != 0;
            let mod_ksr = (patch[0] & 0x10) != 0;
            let mod_mult = MULT_2X[usize::from(patch[0] & 0x0F)];

            let car_am = (patch[1] & 0x80) != 0;
            let car_pm = (patch[1] & 0x40) != 0;
            let car_eg_sus = (patch[1] & 0x20) != 0;
            let car_ksr = (patch[1] & 0x10) != 0;
            let car_mult = MULT_2X[usize::from(patch[1] & 0x0F)];

            let mod_ksl_shift = (patch[2] >> 6) & 3;
            let mod_tl = u32::from(patch[2] & 0x3F) * 2; // 0.75 dB -> 0.375 dB units

            let car_ksl_shift = (patch[3] >> 6) & 3;
            let car_half_sine = (patch[3] & 0x10) != 0;
            let mod_half_sine = (patch[3] & 0x08) != 0;
            let fb_level = patch[3] & 0x07;

            let key_code = (c.block << 1) | ((c.fnum >> 8) as u8 & 1);
            let mod_ksr_off = if mod_ksr { key_code } else { key_code >> 2 };
            let car_ksr_off = if car_ksr { key_code } else { key_code >> 2 };

            let ksl_base = i32::from(KSL_TABLE[usize::from((c.fnum >> 5) & 0x0F)])
                - 16 * (7 - i32::from(c.block));
            let ksl_atten = |shift: u8| -> u32 {
                if shift == 0 || ksl_base <= 0 {
                    0
                } else {
                    (ksl_base as u32) >> (3 - shift)
                }
            };

            let base_inc = u32::from(c.fnum) << c.block;
            let pm_delta = ((base_inc as f32) * 0.008 * pm_lfo) as i32;
            let mod_inc = (((base_inc as i32 + if mod_pm { pm_delta } else { 0 }).max(0) as u32)
                * mod_mult)
                >> 1;
            let car_inc = (((base_inc as i32 + if car_pm { pm_delta } else { 0 }).max(0) as u32)
                * car_mult)
                >> 1;

            // Step envelopes
            c.mod_op
                .step_eg(patch[4], patch[6], mod_eg_sus, c.sustain, mod_ksr_off);
            c.car_op
                .step_eg(patch[5], patch[7], car_eg_sus, c.sustain, car_ksr_off);

            // Modulator phase + feedback
            c.mod_op.phase = c.mod_op.phase.wrapping_add(mod_inc) & 0x7_FFFF;
            let fb = if fb_level == 0 {
                0.0
            } else {
                let avg = (c.mod_op.prev_out + c.mod_op.prev_out2) * 0.5;
                avg * ((1u32 << fb_level) as f32) * (1.0 / 32.0) * 1024.0
            };
            let mod_idx = (((c.mod_op.phase >> 9) as i32) + (fb as i32)) & 1023;
            let mut mod_wave = SINE_TABLE[mod_idx as usize];
            if mod_half_sine && mod_wave < 0.0 {
                mod_wave = 0.0;
            }
            let mod_atten = ((c.mod_op.eg_level >> 16)
                + mod_tl
                + ksl_atten(mod_ksl_shift)
                + if mod_am { am_lfo } else { 0 })
            .min(127) as usize;
            let mod_out = mod_wave * EG_GAIN[mod_atten];
            c.mod_op.prev_out2 = c.mod_op.prev_out;
            c.mod_op.prev_out = mod_out;

            // Carrier phase + FM modulation
            c.car_op.phase = c.car_op.phase.wrapping_add(car_inc) & 0x7_FFFF;
            let car_idx = (((c.car_op.phase >> 9) as i32) + ((mod_out * 512.0) as i32)) & 1023;
            let mut car_wave = SINE_TABLE[car_idx as usize];
            if car_half_sine && car_wave < 0.0 {
                car_wave = 0.0;
            }
            let car_vol = u32::from(c.vol) * 8; // 3.0 dB/step -> 0.375 dB units
            let car_atten = ((c.car_op.eg_level >> 16)
                + car_vol
                + ksl_atten(car_ksl_shift)
                + if car_am { am_lfo } else { 0 })
            .min(127) as usize;
            let car_out = car_wave * EG_GAIN[car_atten];

            if (self.mute_mask & (1u8 << ch_idx)) == 0 {
                mix += car_out;
            }
        }
        self.last_out = mix * 0.14;
    }

    #[inline]
    pub fn cycles_until_next_event(&self) -> u32 {
        if self.has_active_voice() {
            self.div_rem.max(1)
        } else {
            u32::MAX
        }
    }

    #[inline]
    pub fn step_cycles(&mut self, mut cycles: u32) {
        if !self.has_active_voice() {
            self.last_out = 0.0;
            return;
        }
        while cycles >= self.div_rem {
            cycles -= self.div_rem;
            self.div_rem = SAMPLE_DIVIDER;
            self.step_sample();
        }
        self.div_rem -= cycles;
    }

    #[inline]
    pub fn output(&self) -> f32 {
        self.last_out
    }

    /// Channel-outer, integer-arithmetic block-batched VRC7 renderer:
    /// precomputes per-voice EG increments once per block, keeps each voice's
    /// 2-operator FM state in CPU registers across all samples in the block,
    /// eliminates waveform branches via `SINE_I16`/`HALF_SINE_I16`, and skips
    /// inactive voices completely.
    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        last_lvl: &mut f32,
        blip: &mut BlipBlock,
    ) {
        if !self.has_active_voice() {
            self.last_out = 0.0;
            if *last_lvl != 0.0 {
                blip.add_delta_at_cycle(cyc_off, -*last_lvl);
                *last_lvl = 0.0;
            }
            return;
        }
        let mut cur_lvl = self.last_out;
        if cur_lvl != *last_lvl {
            blip.add_delta_at_cycle(cyc_off, cur_lvl - *last_lvl);
            *last_lvl = cur_lvl;
        }
        if cycles < self.div_rem {
            self.div_rem -= cycles;
            return;
        }

        let first_t = self.div_rem;
        let total_samples = (1 + (cycles - first_t) / SAMPLE_DIVIDER) as usize;
        let end_div_rem = first_t + (total_samples as u32) * SAMPLE_DIVIDER - cycles;

        // Process in sub-chunks of up to 256 VRC7 samples (~9,216 CPU cycles)
        // on the stack so channel-outer loops stay 100% L1-cache-resident.
        const VRC7_CHUNK: usize = 256;
        let mut mix_buf = [0i32; VRC7_CHUNK];
        let mut am_buf = [0u32; VRC7_CHUNK];
        let mut pm_buf = [0i32; VRC7_CHUNK];

        #[inline(always)]
        fn calc_rate_step(rate: u8, ksr_offset: u8) -> u32 {
            if rate == 0 {
                return 0;
            }
            let r = (u32::from(rate) * 4 + u32::from(ksr_offset)).min(63);
            let shift = r >> 2;
            let base = 4 + (r & 3);
            (base << shift).min(127 << 16)
        }

        let step_q32 = u64::from(SAMPLE_DIVIDER).wrapping_mul(blip.step_q32);
        let mut t = first_t;
        let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
        let mut done = 0usize;

        while done < total_samples {
            let n = (total_samples - done).min(VRC7_CHUNK);
            mix_buf[..n].fill(0);

            // Advance shared AM/PM LFO once for all 6 voices.
            let mut lfo = self.lfo_phase;
            for i in 0..n {
                lfo = lfo.wrapping_add(1);
                let p = ((lfo >> 7) & 0xFF) as i32;
                let tri = if p < 128 { p } else { 255 - p };
                am_buf[i] = ((tri * 12) >> 7) as u32;
                // pm_buf in Q15 (~0.008 * 32768 = 262.144 -> sin_i16 * 262 >> 11)
                pm_buf[i] = (i32::from(SINE_I16[((lfo >> 5) & 1023) as usize]) * 262) >> 11;
            }
            self.lfo_phase = lfo;

            for ch_idx in 0..6usize {
                let c = &mut self.channels[ch_idx];
                if !c.key_on && c.car_op.eg_stage == EgStage::Off {
                    continue;
                }
                let patch = if c.inst == 0 {
                    self.custom_patch
                } else {
                    VRC7_PATCHES[usize::from(c.inst & 0x0F)]
                };

                let mod_am = (patch[0] & 0x80) != 0;
                let mod_pm = (patch[0] & 0x40) != 0;
                let mod_eg_sus = (patch[0] & 0x20) != 0;
                let mod_mult = MULT_2X[usize::from(patch[0] & 0x0F)];

                let car_am = (patch[1] & 0x80) != 0;
                let car_pm = (patch[1] & 0x40) != 0;
                let car_eg_sus = (patch[1] & 0x20) != 0;
                let car_mult = MULT_2X[usize::from(patch[1] & 0x0F)];

                let mod_ksl_shift = (patch[2] >> 6) & 3;
                let mod_tl = u32::from(patch[2] & 0x3F) * 2;
                let car_ksl_shift = (patch[3] >> 6) & 3;
                let fb_level = patch[3] & 0x07;

                let key_code = (c.block << 1) | ((c.fnum >> 8) as u8 & 1);
                let mod_ksr_off = if (patch[0] & 0x10) != 0 {
                    key_code
                } else {
                    key_code >> 2
                };
                let car_ksr_off = if (patch[1] & 0x10) != 0 {
                    key_code
                } else {
                    key_code >> 2
                };
                let ksl_base = i32::from(KSL_TABLE[usize::from((c.fnum >> 5) & 0x0F)])
                    - 16 * (7 - i32::from(c.block));
                let ksl_atten = |shift: u8| -> u32 {
                    if shift == 0 || ksl_base <= 0 {
                        0
                    } else {
                        (ksl_base as u32) >> (3 - shift)
                    }
                };
                let mod_base_atten = mod_tl + ksl_atten(mod_ksl_shift);
                let car_base_atten = u32::from(c.vol) * 8 + ksl_atten(car_ksl_shift);

                let base_inc = u32::from(c.fnum) << c.block;
                let mod_inc_static = (base_inc * mod_mult) >> 1;
                let car_inc_static = (base_inc * car_mult) >> 1;

                // Precompute operator EG rates once for the entire chunk!
                let mod_ar = patch[4] >> 4;
                let mod_atk_step = calc_rate_step(mod_ar, mod_ksr_off) << 2;
                let mod_dec_inc = calc_rate_step(patch[4] & 0x0F, mod_ksr_off);
                let mod_sl = patch[6] >> 4;
                let mod_sl_target = if mod_sl == 15 {
                    127 << 16
                } else {
                    (u32::from(mod_sl) * 8) << 16
                };
                let mod_rr = patch[6] & 0x0F;
                let mod_sus_inc = if mod_eg_sus {
                    0
                } else {
                    calc_rate_step(mod_rr, mod_ksr_off)
                };
                let mod_rel_rate = if c.sustain {
                    5
                } else if mod_eg_sus {
                    mod_rr
                } else {
                    7
                };
                let mod_rel_inc = calc_rate_step(mod_rel_rate, mod_ksr_off);

                let car_ar = patch[5] >> 4;
                let car_atk_step = calc_rate_step(car_ar, car_ksr_off) << 2;
                let car_dec_inc = calc_rate_step(patch[5] & 0x0F, car_ksr_off);
                let car_sl = patch[7] >> 4;
                let car_sl_target = if car_sl == 15 {
                    127 << 16
                } else {
                    (u32::from(car_sl) * 8) << 16
                };
                let car_rr = patch[7] & 0x0F;
                let car_sus_inc = if car_eg_sus {
                    0
                } else {
                    calc_rate_step(car_rr, car_ksr_off)
                };
                let car_rel_rate = if c.sustain {
                    5
                } else if car_eg_sus {
                    car_rr
                } else {
                    7
                };
                let car_rel_inc = calc_rate_step(car_rel_rate, car_ksr_off);

                let mod_sine: &[i16; 1024] = if (patch[3] & 0x08) != 0 {
                    &HALF_SINE_I16
                } else {
                    &SINE_I16
                };
                let car_sine: &[i16; 1024] = if (patch[3] & 0x10) != 0 {
                    &HALF_SINE_I16
                } else {
                    &SINE_I16
                };
                let muted = (self.mute_mask & (1u8 << ch_idx)) != 0;
                let use_pm = mod_pm || car_pm;

                // Hoist voice state into CPU registers for all `n` samples!
                let mut m_phase = c.mod_op.phase;
                let mut m_eg = c.mod_op.eg_level;
                let mut m_stage = c.mod_op.eg_stage;
                let mut m_prev1 = (c.mod_op.prev_out * 1024.0) as i32;
                let mut m_prev2 = (c.mod_op.prev_out2 * 1024.0) as i32;

                let mut c_phase = c.car_op.phase;
                let mut c_eg = c.car_op.eg_level;
                let mut c_stage = c.car_op.eg_stage;

                for i in 0..n {
                    // Modulator EG step
                    match m_stage {
                        EgStage::Off => {}
                        EgStage::Sustain => {
                            if mod_sus_inc != 0 {
                                let next = m_eg + mod_sus_inc;
                                if next >= (127 << 16) {
                                    m_eg = 127 << 16;
                                    m_stage = EgStage::Off;
                                } else {
                                    m_eg = next;
                                }
                            }
                        }
                        EgStage::Decay => {
                            let next = m_eg + mod_dec_inc;
                            if next >= mod_sl_target {
                                m_eg = mod_sl_target;
                                m_stage = EgStage::Sustain;
                            } else {
                                m_eg = next;
                            }
                        }
                        EgStage::Attack => {
                            if mod_ar == 0x0F {
                                m_eg = 0;
                                m_stage = EgStage::Decay;
                            } else {
                                let dec =
                                    (((m_eg >> 16) * mod_atk_step) >> 3).max(mod_atk_step >> 1);
                                if m_eg <= dec {
                                    m_eg = 0;
                                    m_stage = EgStage::Decay;
                                } else {
                                    m_eg -= dec;
                                }
                            }
                        }
                        EgStage::Release => {
                            let next = m_eg + mod_rel_inc;
                            if next >= (127 << 16) {
                                m_eg = 127 << 16;
                                m_stage = EgStage::Off;
                            } else {
                                m_eg = next;
                            }
                        }
                    }

                    // Carrier EG step
                    match c_stage {
                        EgStage::Off => {}
                        EgStage::Sustain => {
                            if car_sus_inc != 0 {
                                let next = c_eg + car_sus_inc;
                                if next >= (127 << 16) {
                                    c_eg = 127 << 16;
                                    c_stage = EgStage::Off;
                                } else {
                                    c_eg = next;
                                }
                            }
                        }
                        EgStage::Decay => {
                            let next = c_eg + car_dec_inc;
                            if next >= car_sl_target {
                                c_eg = car_sl_target;
                                c_stage = EgStage::Sustain;
                            } else {
                                c_eg = next;
                            }
                        }
                        EgStage::Attack => {
                            if car_ar == 0x0F {
                                c_eg = 0;
                                c_stage = EgStage::Decay;
                            } else {
                                let dec =
                                    (((c_eg >> 16) * car_atk_step) >> 3).max(car_atk_step >> 1);
                                if c_eg <= dec {
                                    c_eg = 0;
                                    c_stage = EgStage::Decay;
                                } else {
                                    c_eg -= dec;
                                }
                            }
                        }
                        EgStage::Release => {
                            let next = c_eg + car_rel_inc;
                            if next >= (127 << 16) {
                                c_eg = 127 << 16;
                                c_stage = EgStage::Off;
                            } else {
                                c_eg = next;
                            }
                        }
                    }

                    let (mi, ci) = if use_pm {
                        let pm_delta = ((base_inc as i32) * pm_buf[i]) >> 15;
                        let m_inc = if mod_pm {
                            (((base_inc as i32 + pm_delta).max(0) as u32) * mod_mult) >> 1
                        } else {
                            mod_inc_static
                        };
                        let c_inc = if car_pm {
                            (((base_inc as i32 + pm_delta).max(0) as u32) * car_mult) >> 1
                        } else {
                            car_inc_static
                        };
                        (m_inc, c_inc)
                    } else {
                        (mod_inc_static, car_inc_static)
                    };

                    // Modulator phase + integer feedback
                    m_phase = m_phase.wrapping_add(mi) & 0x7_FFFF;
                    let fb = if fb_level == 0 {
                        0
                    } else {
                        (m_prev1 + m_prev2) >> (7 - fb_level)
                    };
                    let mod_idx = (((m_phase >> 9) as i32) + fb) & 1023;
                    let mod_wave = i32::from(mod_sine[mod_idx as usize]);
                    let mod_atten =
                        ((m_eg >> 16) + mod_base_atten + if mod_am { am_buf[i] } else { 0 })
                            .min(255) as usize;
                    // mod_out in [-1024..=+1024] (Q10)
                    let mod_out = (mod_wave * i32::from(EG_GAIN_U16[mod_atten])) >> 13;
                    m_prev2 = m_prev1;
                    m_prev1 = mod_out;

                    // Carrier phase + integer FM
                    c_phase = c_phase.wrapping_add(ci) & 0x7_FFFF;
                    let car_idx = (((c_phase >> 9) as i32) + (mod_out >> 1)) & 1023;
                    let car_wave = i32::from(car_sine[car_idx as usize]);
                    let car_atten =
                        ((c_eg >> 16) + car_base_atten + if car_am { am_buf[i] } else { 0 })
                            .min(255) as usize;
                    if !muted {
                        // car_out in [-2048..=+2048] (Q11)
                        mix_buf[i] += (car_wave * i32::from(EG_GAIN_U16[car_atten])) >> 12;
                    }
                }

                c.mod_op.phase = m_phase;
                c.mod_op.eg_level = m_eg;
                c.mod_op.eg_stage = m_stage;
                c.mod_op.prev_out = (m_prev1 as f32) * (1.0 / 1024.0);
                c.mod_op.prev_out2 = (m_prev2 as f32) * (1.0 / 1024.0);
                c.car_op.phase = c_phase;
                c.car_op.eg_level = c_eg;
                c.car_op.eg_stage = c_stage;
            }

            // Emit summed chunk into BlipBlock!
            const VRC7_MIX_SCALE: f32 = 0.14 / 2048.0;
            for &m in &mix_buf[..n] {
                let new_lvl = (m as f32) * VRC7_MIX_SCALE;
                if new_lvl != cur_lvl {
                    blip.add_delta_q32(pos_q32, new_lvl - cur_lvl);
                    cur_lvl = new_lvl;
                }
                t += SAMPLE_DIVIDER;
                pos_q32 = pos_q32.wrapping_add(step_q32);
            }
            done += n;
        }
        let _ = t;
        self.div_rem = end_div_rem;
        self.last_out = cur_lvl;
        *last_lvl = cur_lvl;
    }
}
