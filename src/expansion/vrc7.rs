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

static SINE_TABLE: [f32; 1024] = build_sine_table();
static EG_GAIN: [f32; 128] = build_eg_gain_table();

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

        let sl_target = (u32::from(sl) * 8).min(127) << 16;
        match self.eg_stage {
            EgStage::Off => self.eg_level = 127 << 16,
            EgStage::Attack => {
                if ar == 0x0F {
                    self.eg_level = 0;
                    self.eg_stage = EgStage::Decay;
                } else {
                    let step = rate_step(ar) << 2;
                    let dec = ((self.eg_level >> 16) * step) >> 6;
                    let dec = dec.max(step >> 2);
                    if self.eg_level <= dec {
                        self.eg_level = 0;
                        self.eg_stage = EgStage::Decay;
                    } else {
                        self.eg_level -= dec;
                    }
                }
            }
            EgStage::Decay => {
                let inc = rate_step(dr) >> 2;
                self.eg_level = (self.eg_level + inc).min(127 << 16);
                if self.eg_level >= sl_target {
                    self.eg_level = sl_target;
                    self.eg_stage = EgStage::Sustain;
                }
            }
            EgStage::Sustain => {
                if !eg_sustained {
                    let inc = rate_step(rr) >> 2;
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
                let inc = rate_step(rel_rate) >> 2;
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

    /// Block-batched VRC7 renderer: pre-unpacks patch and channel parameters
    /// once per block and skips inactive voices completely.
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

        #[derive(Clone, Copy, Default)]
        struct PreCh {
            ch_idx: u8,
            muted: bool,
            sustain: bool,
            mod_am: bool,
            mod_pm: bool,
            mod_eg_sus: bool,
            mod_half_sine: bool,
            car_am: bool,
            car_pm: bool,
            car_eg_sus: bool,
            car_half_sine: bool,
            mod_mult: u32,
            car_mult: u32,
            base_inc: u32,
            mod_inc_static: u32,
            car_inc_static: u32,
            mod_base_atten: u32,
            car_base_atten: u32,
            mod_ksr_off: u8,
            car_ksr_off: u8,
            ar_dr_mod: u8,
            sl_rr_mod: u8,
            ar_dr_car: u8,
            sl_rr_car: u8,
            fb_scale: f32,
        }

        let mut active = [PreCh::default(); 6];
        let mut active_len = 0usize;
        let mut any_pm = false;

        for ch_idx in 0..6usize {
            let c = &self.channels[ch_idx];
            if !c.key_on && c.car_op.eg_stage == EgStage::Off {
                continue;
            }
            let patch = if c.inst == 0 {
                self.custom_patch
            } else {
                VRC7_PATCHES[usize::from(c.inst & 0x0F)]
            };
            let mod_pm = (patch[0] & 0x40) != 0;
            let car_pm = (patch[1] & 0x40) != 0;
            any_pm |= mod_pm || car_pm;

            let mod_mult = MULT_2X[usize::from(patch[0] & 0x0F)];
            let car_mult = MULT_2X[usize::from(patch[1] & 0x0F)];
            let mod_ksl_shift = (patch[2] >> 6) & 3;
            let mod_tl = u32::from(patch[2] & 0x3F) * 2;
            let car_ksl_shift = (patch[3] >> 6) & 3;
            let fb_level = patch[3] & 0x07;
            let key_code = (c.block << 1) | ((c.fnum >> 8) as u8 & 1);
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

            active[active_len] = PreCh {
                ch_idx: ch_idx as u8,
                muted: (self.mute_mask & (1u8 << ch_idx)) != 0,
                sustain: c.sustain,
                mod_am: (patch[0] & 0x80) != 0,
                mod_pm,
                mod_eg_sus: (patch[0] & 0x20) != 0,
                mod_half_sine: (patch[3] & 0x08) != 0,
                car_am: (patch[1] & 0x80) != 0,
                car_pm,
                car_eg_sus: (patch[1] & 0x20) != 0,
                car_half_sine: (patch[3] & 0x10) != 0,
                mod_mult,
                car_mult,
                base_inc,
                mod_inc_static: (base_inc * mod_mult) >> 1,
                car_inc_static: (base_inc * car_mult) >> 1,
                mod_base_atten: mod_tl + ksl_atten(mod_ksl_shift),
                car_base_atten: u32::from(c.vol) * 8 + ksl_atten(car_ksl_shift),
                mod_ksr_off: if (patch[0] & 0x10) != 0 {
                    key_code
                } else {
                    key_code >> 2
                },
                car_ksr_off: if (patch[1] & 0x10) != 0 {
                    key_code
                } else {
                    key_code >> 2
                },
                ar_dr_mod: patch[4],
                sl_rr_mod: patch[6],
                ar_dr_car: patch[5],
                sl_rr_car: patch[7],
                fb_scale: if fb_level == 0 {
                    0.0
                } else {
                    0.5 * ((1u32 << fb_level) as f32) * (1024.0 / 32.0)
                },
            };
            active_len += 1;
        }

        let step_q32 = u64::from(SAMPLE_DIVIDER).wrapping_mul(blip.step_q32);
        let mut t = self.div_rem;
        let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);

        while t <= cycles {
            self.lfo_phase = self.lfo_phase.wrapping_add(1);
            let p = ((self.lfo_phase >> 7) & 0xFF) as i32;
            let tri = if p < 128 { p } else { 255 - p };
            let am_lfo = ((tri * 12) >> 7) as u32;
            let pm_lfo = if any_pm {
                SINE_TABLE[((self.lfo_phase >> 5) & 1023) as usize] * 0.008
            } else {
                0.0
            };

            let mut mix = 0.0_f32;
            for pre in &active[..active_len] {
                let c = &mut self.channels[usize::from(pre.ch_idx)];
                let (mod_inc, car_inc) = if pre.mod_pm || pre.car_pm {
                    let pm_delta = ((pre.base_inc as f32) * pm_lfo) as i32;
                    let mi = if pre.mod_pm {
                        (((pre.base_inc as i32 + pm_delta).max(0) as u32) * pre.mod_mult) >> 1
                    } else {
                        pre.mod_inc_static
                    };
                    let ci = if pre.car_pm {
                        (((pre.base_inc as i32 + pm_delta).max(0) as u32) * pre.car_mult) >> 1
                    } else {
                        pre.car_inc_static
                    };
                    (mi, ci)
                } else {
                    (pre.mod_inc_static, pre.car_inc_static)
                };

                if !(c.mod_op.eg_stage == EgStage::Off
                    || (c.mod_op.eg_stage == EgStage::Sustain && pre.mod_eg_sus))
                {
                    c.mod_op.step_eg(
                        pre.ar_dr_mod,
                        pre.sl_rr_mod,
                        pre.mod_eg_sus,
                        pre.sustain,
                        pre.mod_ksr_off,
                    );
                }
                if !(c.car_op.eg_stage == EgStage::Off
                    || (c.car_op.eg_stage == EgStage::Sustain && pre.car_eg_sus))
                {
                    c.car_op.step_eg(
                        pre.ar_dr_car,
                        pre.sl_rr_car,
                        pre.car_eg_sus,
                        pre.sustain,
                        pre.car_ksr_off,
                    );
                }

                c.mod_op.phase = c.mod_op.phase.wrapping_add(mod_inc) & 0x7_FFFF;
                let fb = if pre.fb_scale == 0.0 {
                    0
                } else {
                    ((c.mod_op.prev_out + c.mod_op.prev_out2) * pre.fb_scale) as i32
                };
                let mod_idx = (((c.mod_op.phase >> 9) as i32) + fb) & 1023;
                let mut mod_wave = SINE_TABLE[mod_idx as usize];
                if pre.mod_half_sine && mod_wave < 0.0 {
                    mod_wave = 0.0;
                }
                let mod_atten = ((c.mod_op.eg_level >> 16)
                    + pre.mod_base_atten
                    + if pre.mod_am { am_lfo } else { 0 })
                .min(127) as usize;
                let mod_out = mod_wave * EG_GAIN[mod_atten];
                c.mod_op.prev_out2 = c.mod_op.prev_out;
                c.mod_op.prev_out = mod_out;

                c.car_op.phase = c.car_op.phase.wrapping_add(car_inc) & 0x7_FFFF;
                let car_idx = (((c.car_op.phase >> 9) as i32) + ((mod_out * 512.0) as i32)) & 1023;
                let mut car_wave = SINE_TABLE[car_idx as usize];
                if pre.car_half_sine && car_wave < 0.0 {
                    car_wave = 0.0;
                }
                let car_atten = ((c.car_op.eg_level >> 16)
                    + pre.car_base_atten
                    + if pre.car_am { am_lfo } else { 0 })
                .min(127) as usize;
                if !pre.muted {
                    mix += car_wave * EG_GAIN[car_atten];
                }
            }

            let new_lvl = mix * 0.14;
            if new_lvl != cur_lvl {
                blip.add_delta_q32(pos_q32, new_lvl - cur_lvl);
                cur_lvl = new_lvl;
            }

            t += SAMPLE_DIVIDER;
            pos_q32 = pos_q32.wrapping_add(step_q32);
        }

        self.div_rem = t - cycles;
        self.last_out = cur_lvl;
        *last_lvl = cur_lvl;
    }
}
