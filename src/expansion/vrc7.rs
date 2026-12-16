//! Clean-room Konami VRC7 (Yamaha OPLL / YM2413-derived) 6-channel 2-operator
//! FM synthesizer (`$9010` address select, `$9030` data write).
//!
//! Clocks at `CPU / 36` (~49,716 Hz on NTSC), implements the 15 public
//! hardware-dumped VRC7 ROM instrument patches plus 1 custom user patch
//! (`$00..=$07`), exact YM2413 3.7 Hz AM (0..4.875 dB) and 6.07 Hz PM
//! (±13.5 cents) LFOs, KSL/KSR, half-sine & full-sine waveforms, Table III-6
//! modulator feedback (`0, π/16..4π`), `DAMP` re-key stage, exact Table III-7
//! 7-bit ADSR + sustain-release envelopes, and 2-operator FM.

use crate::resample_blep::BlipBlock;

const SAMPLE_DIVIDER: u32 = 36;

/// AM LFO period in OPLL samples: `210 * 64 = 13,440` (`49,715.9 / 13,440 = 3.70 Hz`).
const AM_PERIOD: u32 = 210 * 64;

/// PM LFO 8-step triangle table (applied to `(fnum >> 6) >> 2` -> `±13.5 cents` peak).
const PM_TABLE: [i32; 8] = [0, 1, 2, 1, 0, -1, -2, -1];

/// Packs an 8-slot EG increment pattern into 8 nibbles (`slot * 4` shift) for
/// zero-memory register-resident lookup in the VRC7 inner loop.
const fn pack_pat(p: [u8; 8]) -> u32 {
    (p[0] as u32)
        | ((p[1] as u32) << 4)
        | ((p[2] as u32) << 8)
        | ((p[3] as u32) << 12)
        | ((p[4] as u32) << 16)
        | ((p[5] as u32) << 20)
        | ((p[6] as u32) << 24)
        | ((p[7] as u32) << 28)
}

/// OPLL 8-slot EG increment patterns for `rm = 1..=13` (and Attack `rm = 1..=11`).
const EG_PAT_LOW: [u32; 4] = [
    pack_pat([0, 1, 0, 1, 0, 1, 0, 1]),
    pack_pat([0, 1, 0, 1, 1, 1, 0, 1]),
    pack_pat([0, 1, 1, 1, 0, 1, 1, 1]),
    pack_pat([0, 1, 1, 1, 1, 1, 1, 1]),
];

/// OPLL 8-slot EG increment patterns for `rm = 14` (and Attack `rm = 12`).
const EG_PAT_14: [u32; 4] = [
    pack_pat([1, 1, 1, 1, 1, 1, 1, 1]),
    pack_pat([1, 1, 1, 2, 1, 1, 1, 2]),
    pack_pat([1, 2, 1, 2, 1, 2, 1, 2]),
    pack_pat([1, 2, 2, 2, 1, 2, 2, 2]),
];

/// OPLL 8-slot Attack EG increment patterns for `rm = 13` (2× `EG_PAT_14`).
const EG_PAT_ATK13: [u32; 4] = [
    pack_pat([2, 2, 2, 2, 2, 2, 2, 2]),
    pack_pat([2, 2, 2, 4, 2, 2, 2, 4]),
    pack_pat([2, 4, 2, 4, 2, 4, 2, 4]),
    pack_pat([2, 4, 4, 4, 2, 4, 4, 4]),
];

/// OPLL 8-slot Attack EG increment patterns for `rm = 14` (4× `EG_PAT_14`).
const EG_PAT_ATK14: [u32; 4] = [
    pack_pat([4, 4, 4, 4, 4, 4, 4, 4]),
    pack_pat([4, 4, 4, 8, 4, 4, 4, 8]),
    pack_pat([4, 8, 4, 8, 4, 8, 4, 8]),
    pack_pat([4, 8, 8, 8, 4, 8, 8, 8]),
];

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

static SINE_I16: [i16; 1024] = build_sine_i16();
static HALF_SINE_I16: [i16; 1024] = build_half_sine_i16(&SINE_I16);
static EG_GAIN_U16: [u16; 256] = build_eg_gain_u16();

/// Precomputed YM2413 EG rate descriptor for register-resident inner-loop stepping.
#[derive(Debug, Clone, Copy)]
struct EgRate {
    mask: u32,
    shift: u32,
    pat: u32,
}

impl EgRate {
    const ZERO: Self = Self {
        mask: u32::MAX,
        shift: 0,
        pat: 0,
    };

    /// Hardcoded YM2413 `DAMP` rate (`1` step per sample = `2.55 ms` full 0→127).
    const DAMP: Self = Self {
        mask: 0,
        shift: 0,
        pat: 0x1111_1111,
    };

    #[inline(always)]
    fn decay(rate: u8, ksr_offset: u8) -> Self {
        if rate == 0 {
            return Self::ZERO;
        }
        let r = (u32::from(rate) * 4 + u32::from(ksr_offset)).min(63);
        let rm = r >> 2;
        let rl = (r & 3) as usize;
        if rm >= 15 {
            Self {
                mask: 0,
                shift: 0,
                pat: 0x2222_2222,
            }
        } else if rm == 14 {
            Self {
                mask: 0,
                shift: 0,
                pat: EG_PAT_14[rl],
            }
        } else {
            let shift = 13 - rm;
            Self {
                mask: (1u32 << shift) - 1,
                shift,
                pat: EG_PAT_LOW[rl],
            }
        }
    }

    #[inline(always)]
    fn attack(rate: u8, ksr_offset: u8) -> Self {
        if rate == 0 {
            return Self::ZERO;
        }
        let r = (u32::from(rate) * 4 + u32::from(ksr_offset)).min(63);
        let rm = r >> 2;
        let rl = (r & 3) as usize;
        if rm >= 14 {
            Self {
                mask: 0,
                shift: 0,
                pat: EG_PAT_ATK14[rl],
            }
        } else if rm == 13 {
            Self {
                mask: 0,
                shift: 0,
                pat: EG_PAT_ATK13[rl],
            }
        } else if rm == 12 {
            Self {
                mask: 0,
                shift: 0,
                pat: EG_PAT_14[rl],
            }
        } else {
            let shift = 11 - rm;
            Self {
                mask: (1u32 << shift) - 1,
                shift,
                pat: EG_PAT_LOW[rl],
            }
        }
    }

    #[inline(always)]
    fn inc_at(&self, eg_cnt: u32) -> u32 {
        if (eg_cnt & self.mask) == 0 {
            (self.pat >> (((eg_cnt >> self.shift) & 7) << 2)) & 0xF
        } else {
            0
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
enum EgStage {
    #[default]
    Off,
    Damp,
    Attack,
    Decay,
    Sustain,
    Release,
}

#[derive(Debug, Clone, Copy)]
struct FmOp {
    phase: u32,    // 19-bit phase (top 10 bits index SINE_I16)
    eg_level: u32, // 7-bit integer attenuation (0 = 0 dB, 127 = silence)
    eg_stage: EgStage,
    prev_out: i32,  // Q10 signed output (-1024..=+1024)
    prev_out2: i32, // Q10 signed previous output
}

impl Default for FmOp {
    fn default() -> Self {
        Self {
            phase: 0,
            eg_level: 127,
            eg_stage: EgStage::Off,
            prev_out: 0,
            prev_out2: 0,
        }
    }
}

impl FmOp {
    #[inline(always)]
    fn start_attack(&mut self) {
        self.phase = 0;
        self.eg_level = 127;
        self.eg_stage = EgStage::Attack;
        self.prev_out = 0;
        self.prev_out2 = 0;
    }

    #[inline(always)]
    fn key_off(&mut self) {
        if self.eg_stage != EgStage::Off {
            self.eg_stage = EgStage::Release;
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
    eg_counter: u32,
    am_counter: u32,
    pm_counter: u32,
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
            eg_counter: 0,
            am_counter: AM_PERIOD / 4,
            pm_counter: 0,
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
                            if c.car_op.eg_stage != EgStage::Off && c.car_op.eg_level < 124 {
                                // Hardware OPLL DAMP: ramp carrier to silence at
                                // rate 12 before resetting phase and attacking.
                                c.car_op.eg_stage = EgStage::Damp;
                            } else {
                                c.mod_op.start_attack();
                                c.car_op.start_attack();
                            }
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

    #[inline(always)]
    fn advance_lfo(am_cnt: &mut u32, pm_cnt: &mut u32) -> (u32, i32) {
        *am_cnt += 1;
        if *am_cnt >= AM_PERIOD {
            *am_cnt = 0;
        }
        let step = *am_cnt >> 6; // 0..209
        let tri = if step < 105 { step } else { 209 - step };
        let am = tri >> 3; // 0..=13 (0..4.875 dB in 0.375 dB steps)

        *pm_cnt = (*pm_cnt + 1) & 8_191;
        let pm = PM_TABLE[(*pm_cnt >> 10) as usize];
        (am, pm)
    }

    #[inline]
    fn step_sample(&mut self) {
        self.eg_counter = self.eg_counter.wrapping_add(1);
        let eg_cnt = self.eg_counter;
        let (am_lfo, pm_lfo) = Self::advance_lfo(&mut self.am_counter, &mut self.pm_counter);

        let mut mix = 0i32;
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

            let mod_ar = patch[4] >> 4;
            let mod_ar_inst = mod_ar == 0x0F
                || (mod_ar > 0 && u32::from(mod_ar) * 4 + u32::from(mod_ksr_off) >= 60);
            let mod_sl = patch[6] >> 4;
            let mod_sl_target = if mod_sl == 15 {
                127
            } else {
                u32::from(mod_sl) * 8
            };
            let mod_rr = patch[6] & 0x0F;

            let car_ar = patch[5] >> 4;
            let car_ar_inst = car_ar == 0x0F
                || (car_ar > 0 && u32::from(car_ar) * 4 + u32::from(car_ksr_off) >= 60);
            let car_sl = patch[7] >> 4;
            let car_sl_target = if car_sl == 15 {
                127
            } else {
                u32::from(car_sl) * 8
            };
            let car_rr = patch[7] & 0x0F;

            // Step carrier EG first so DAMP->Attack transition synchronizes modulator.
            match c.car_op.eg_stage {
                EgStage::Off => c.car_op.eg_level = 127,
                EgStage::Damp => {
                    c.car_op.eg_level += EgRate::DAMP.inc_at(eg_cnt);
                    if c.car_op.eg_level >= 124 {
                        c.car_op.start_attack();
                        c.mod_op.start_attack();
                    }
                }
                EgStage::Attack => {
                    if car_ar_inst {
                        c.car_op.eg_level = 0;
                        c.car_op.eg_stage = EgStage::Decay;
                    } else {
                        let inc = EgRate::attack(car_ar, car_ksr_off).inc_at(eg_cnt);
                        if inc > 0 {
                            let dec = ((c.car_op.eg_level * inc) >> 4) + 1;
                            if c.car_op.eg_level <= dec {
                                c.car_op.eg_level = 0;
                                c.car_op.eg_stage = EgStage::Decay;
                            } else {
                                c.car_op.eg_level -= dec;
                            }
                        }
                    }
                }
                EgStage::Decay => {
                    let inc = EgRate::decay(patch[5] & 0x0F, car_ksr_off).inc_at(eg_cnt);
                    let next = (c.car_op.eg_level + inc).min(127);
                    if next >= car_sl_target {
                        c.car_op.eg_level = car_sl_target;
                        c.car_op.eg_stage = EgStage::Sustain;
                    } else {
                        c.car_op.eg_level = next;
                    }
                }
                EgStage::Sustain => {
                    if !car_eg_sus {
                        let inc = EgRate::decay(car_rr, car_ksr_off).inc_at(eg_cnt);
                        let next = c.car_op.eg_level + inc;
                        if next >= 127 {
                            c.car_op.eg_level = 127;
                            c.car_op.eg_stage = EgStage::Off;
                        } else {
                            c.car_op.eg_level = next;
                        }
                    }
                }
                EgStage::Release => {
                    let rel_rate = if c.sustain {
                        5
                    } else if car_eg_sus {
                        car_rr
                    } else {
                        7
                    };
                    let inc = EgRate::decay(rel_rate, car_ksr_off).inc_at(eg_cnt);
                    let next = c.car_op.eg_level + inc;
                    if next >= 127 {
                        c.car_op.eg_level = 127;
                        c.car_op.eg_stage = EgStage::Off;
                    } else {
                        c.car_op.eg_level = next;
                    }
                }
            }

            // Step modulator EG
            match c.mod_op.eg_stage {
                EgStage::Off => c.mod_op.eg_level = 127,
                EgStage::Damp => {
                    c.mod_op.eg_level += EgRate::DAMP.inc_at(eg_cnt);
                    if c.mod_op.eg_level >= 124 {
                        c.mod_op.start_attack();
                    }
                }
                EgStage::Attack => {
                    if mod_ar_inst {
                        c.mod_op.eg_level = 0;
                        c.mod_op.eg_stage = EgStage::Decay;
                    } else {
                        let inc = EgRate::attack(mod_ar, mod_ksr_off).inc_at(eg_cnt);
                        if inc > 0 {
                            let dec = ((c.mod_op.eg_level * inc) >> 4) + 1;
                            if c.mod_op.eg_level <= dec {
                                c.mod_op.eg_level = 0;
                                c.mod_op.eg_stage = EgStage::Decay;
                            } else {
                                c.mod_op.eg_level -= dec;
                            }
                        }
                    }
                }
                EgStage::Decay => {
                    let inc = EgRate::decay(patch[4] & 0x0F, mod_ksr_off).inc_at(eg_cnt);
                    let next = (c.mod_op.eg_level + inc).min(127);
                    if next >= mod_sl_target {
                        c.mod_op.eg_level = mod_sl_target;
                        c.mod_op.eg_stage = EgStage::Sustain;
                    } else {
                        c.mod_op.eg_level = next;
                    }
                }
                EgStage::Sustain => {
                    if !mod_eg_sus {
                        let inc = EgRate::decay(mod_rr, mod_ksr_off).inc_at(eg_cnt);
                        let next = c.mod_op.eg_level + inc;
                        if next >= 127 {
                            c.mod_op.eg_level = 127;
                            c.mod_op.eg_stage = EgStage::Off;
                        } else {
                            c.mod_op.eg_level = next;
                        }
                    }
                }
                EgStage::Release => {
                    let rel_rate = if c.sustain {
                        5
                    } else if mod_eg_sus {
                        mod_rr
                    } else {
                        7
                    };
                    let inc = EgRate::decay(rel_rate, mod_ksr_off).inc_at(eg_cnt);
                    let next = c.mod_op.eg_level + inc;
                    if next >= 127 {
                        c.mod_op.eg_level = 127;
                        c.mod_op.eg_stage = EgStage::Off;
                    } else {
                        c.mod_op.eg_level = next;
                    }
                }
            }

            let base_inc = u32::from(c.fnum) << c.block;
            let pm_base = (((i32::from(c.fnum) + ((i32::from(c.fnum >> 6) * pm_lfo) >> 2)).max(0))
                as u32)
                << c.block;
            let mod_inc = ((if mod_pm { pm_base } else { base_inc }) * mod_mult) >> 1;
            let car_inc = ((if car_pm { pm_base } else { base_inc }) * car_mult) >> 1;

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

            // Modulator phase + exact Table III-6 feedback (0, π/16..4π)
            c.mod_op.phase = c.mod_op.phase.wrapping_add(mod_inc) & 0x7_FFFF;
            let fb = if fb_level == 0 {
                0
            } else {
                (c.mod_op.prev_out + c.mod_op.prev_out2) >> (7 - fb_level)
            };
            let mod_idx = (((c.mod_op.phase >> 9) as i32) + fb) & 1023;
            let mod_wave = i32::from(mod_sine[mod_idx as usize]);
            let mod_atten = (c.mod_op.eg_level + mod_base_atten + if mod_am { am_lfo } else { 0 })
                .min(255) as usize;
            let mod_out = (mod_wave * i32::from(EG_GAIN_U16[mod_atten])) >> 13;
            c.mod_op.prev_out2 = c.mod_op.prev_out;
            c.mod_op.prev_out = mod_out;

            // Carrier phase + exact Yamaha OPLL FM modulation (±8π full-scale: mod_out << 2)
            c.car_op.phase = c.car_op.phase.wrapping_add(car_inc) & 0x7_FFFF;
            let car_idx = (((c.car_op.phase >> 9) as i32) + (mod_out << 2)) & 1023;
            let car_wave = i32::from(car_sine[car_idx as usize]);
            let car_atten = (c.car_op.eg_level + car_base_atten + if car_am { am_lfo } else { 0 })
                .min(255) as usize;
            if (self.mute_mask & (1u8 << ch_idx)) == 0 {
                mix += (car_wave * i32::from(EG_GAIN_U16[car_atten])) >> 12;
            }
        }
        const VRC7_MIX_SCALE: f32 = 0.14 / 2048.0;
        self.last_out = (mix as f32) * VRC7_MIX_SCALE;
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
    fn advance_idle_counters(&mut self, cycles: u32) {
        if cycles < self.div_rem {
            self.div_rem -= cycles;
            return;
        }
        let samples = 1 + (cycles - self.div_rem) / SAMPLE_DIVIDER;
        self.div_rem = self.div_rem + samples * SAMPLE_DIVIDER - cycles;
        self.eg_counter = self.eg_counter.wrapping_add(samples);
        self.am_counter = (self.am_counter + samples) % AM_PERIOD;
        self.pm_counter = self.pm_counter.wrapping_add(samples) & 8_191;
    }

    #[inline]
    pub fn step_cycles(&mut self, mut cycles: u32) {
        if !self.has_active_voice() {
            self.advance_idle_counters(cycles);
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

    /// Channel-outer, pure-integer block-batched VRC7 renderer:
    /// precomputes per-voice YM2413 EG descriptors once per chunk, keeps each
    /// voice's 2-operator FM state in CPU registers across all samples in the
    /// chunk, and skips inactive voices completely.
    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        last_lvl: &mut f32,
        blip: &mut BlipBlock,
    ) {
        if !self.has_active_voice() {
            self.advance_idle_counters(cycles);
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

        const VRC7_CHUNK: usize = 256;
        let mut mix_buf = [0i32; VRC7_CHUNK];
        let mut am_buf = [0u32; VRC7_CHUNK];
        let mut pm_buf = [0i32; VRC7_CHUNK];

        let step_q32 = u64::from(SAMPLE_DIVIDER).wrapping_mul(blip.step_q32);
        let mut pos_q32 = blip.cycle_to_q32(cyc_off + first_t);
        let mut done = 0usize;

        while done < total_samples {
            let n = (total_samples - done).min(VRC7_CHUNK);
            mix_buf[..n].fill(0);

            // Advance shared 3.7 Hz AM and 6.07 Hz PM LFOs once for all 6 voices.
            let mut am_cnt = self.am_counter;
            let mut pm_cnt = self.pm_counter;
            for i in 0..n {
                let (am, pm) = Self::advance_lfo(&mut am_cnt, &mut pm_cnt);
                am_buf[i] = am;
                pm_buf[i] = pm;
            }
            self.am_counter = am_cnt;
            self.pm_counter = pm_cnt;

            let eg_start = self.eg_counter;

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

                let fnum = c.fnum;
                let block = c.block;
                let fnum_top = i32::from(fnum >> 6);
                let base_inc = u32::from(fnum) << block;
                let mod_inc_static = (base_inc * mod_mult) >> 1;
                let car_inc_static = (base_inc * car_mult) >> 1;

                // Precompute YM2413 EG descriptors once for the entire chunk!
                let mod_ar = patch[4] >> 4;
                let mod_ar_inst = mod_ar == 0x0F
                    || (mod_ar > 0 && u32::from(mod_ar) * 4 + u32::from(mod_ksr_off) >= 60);
                let mod_atk_rate = EgRate::attack(mod_ar, mod_ksr_off);
                let mod_dec_rate = EgRate::decay(patch[4] & 0x0F, mod_ksr_off);
                let mod_sl = patch[6] >> 4;
                let mod_sl_target = if mod_sl == 15 {
                    127
                } else {
                    u32::from(mod_sl) * 8
                };
                let mod_rr = patch[6] & 0x0F;
                let mod_sus_rate = if mod_eg_sus {
                    EgRate::ZERO
                } else {
                    EgRate::decay(mod_rr, mod_ksr_off)
                };
                let mod_rel_rate = EgRate::decay(
                    if c.sustain {
                        5
                    } else if mod_eg_sus {
                        mod_rr
                    } else {
                        7
                    },
                    mod_ksr_off,
                );

                let car_ar = patch[5] >> 4;
                let car_ar_inst = car_ar == 0x0F
                    || (car_ar > 0 && u32::from(car_ar) * 4 + u32::from(car_ksr_off) >= 60);
                let car_atk_rate = EgRate::attack(car_ar, car_ksr_off);
                let car_dec_rate = EgRate::decay(patch[5] & 0x0F, car_ksr_off);
                let car_sl = patch[7] >> 4;
                let car_sl_target = if car_sl == 15 {
                    127
                } else {
                    u32::from(car_sl) * 8
                };
                let car_rr = patch[7] & 0x0F;
                let car_sus_rate = if car_eg_sus {
                    EgRate::ZERO
                } else {
                    EgRate::decay(car_rr, car_ksr_off)
                };
                let car_rel_rate = EgRate::decay(
                    if c.sustain {
                        5
                    } else if car_eg_sus {
                        car_rr
                    } else {
                        7
                    },
                    car_ksr_off,
                );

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
                let mut m_prev1 = c.mod_op.prev_out;
                let mut m_prev2 = c.mod_op.prev_out2;

                let mut c_phase = c.car_op.phase;
                let mut c_eg = c.car_op.eg_level;
                let mut c_stage = c.car_op.eg_stage;
                let mut eg_cnt = eg_start;

                for i in 0..n {
                    eg_cnt = eg_cnt.wrapping_add(1);

                    // Carrier EG step first (DAMP completion resets both ops)
                    match c_stage {
                        EgStage::Off => {}
                        EgStage::Damp => {
                            c_eg += EgRate::DAMP.inc_at(eg_cnt);
                            if c_eg >= 124 {
                                c_eg = 127;
                                c_stage = EgStage::Attack;
                                c_phase = 0;
                                m_eg = 127;
                                m_stage = EgStage::Attack;
                                m_phase = 0;
                                m_prev1 = 0;
                                m_prev2 = 0;
                            }
                        }
                        EgStage::Sustain => {
                            if !car_eg_sus {
                                let inc = car_sus_rate.inc_at(eg_cnt);
                                let next = c_eg + inc;
                                if next >= 127 {
                                    c_eg = 127;
                                    c_stage = EgStage::Off;
                                } else {
                                    c_eg = next;
                                }
                            }
                        }
                        EgStage::Decay => {
                            let inc = car_dec_rate.inc_at(eg_cnt);
                            let next = c_eg + inc;
                            if next >= car_sl_target {
                                c_eg = car_sl_target;
                                c_stage = EgStage::Sustain;
                            } else {
                                c_eg = next;
                            }
                        }
                        EgStage::Attack => {
                            if car_ar_inst {
                                c_eg = 0;
                                c_stage = EgStage::Decay;
                            } else {
                                let inc = car_atk_rate.inc_at(eg_cnt);
                                if inc > 0 {
                                    let dec = ((c_eg * inc) >> 4) + 1;
                                    if c_eg <= dec {
                                        c_eg = 0;
                                        c_stage = EgStage::Decay;
                                    } else {
                                        c_eg -= dec;
                                    }
                                }
                            }
                        }
                        EgStage::Release => {
                            let inc = car_rel_rate.inc_at(eg_cnt);
                            let next = c_eg + inc;
                            if next >= 127 {
                                c_eg = 127;
                                c_stage = EgStage::Off;
                            } else {
                                c_eg = next;
                            }
                        }
                    }

                    // Modulator EG step
                    match m_stage {
                        EgStage::Off => {}
                        EgStage::Damp => {
                            m_eg += EgRate::DAMP.inc_at(eg_cnt);
                            if m_eg >= 124 {
                                m_eg = 127;
                                m_stage = EgStage::Attack;
                                m_phase = 0;
                                m_prev1 = 0;
                                m_prev2 = 0;
                            }
                        }
                        EgStage::Sustain => {
                            if !mod_eg_sus {
                                let inc = mod_sus_rate.inc_at(eg_cnt);
                                let next = m_eg + inc;
                                if next >= 127 {
                                    m_eg = 127;
                                    m_stage = EgStage::Off;
                                } else {
                                    m_eg = next;
                                }
                            }
                        }
                        EgStage::Decay => {
                            let inc = mod_dec_rate.inc_at(eg_cnt);
                            let next = m_eg + inc;
                            if next >= mod_sl_target {
                                m_eg = mod_sl_target;
                                m_stage = EgStage::Sustain;
                            } else {
                                m_eg = next;
                            }
                        }
                        EgStage::Attack => {
                            if mod_ar_inst {
                                m_eg = 0;
                                m_stage = EgStage::Decay;
                            } else {
                                let inc = mod_atk_rate.inc_at(eg_cnt);
                                if inc > 0 {
                                    let dec = ((m_eg * inc) >> 4) + 1;
                                    if m_eg <= dec {
                                        m_eg = 0;
                                        m_stage = EgStage::Decay;
                                    } else {
                                        m_eg -= dec;
                                    }
                                }
                            }
                        }
                        EgStage::Release => {
                            let inc = mod_rel_rate.inc_at(eg_cnt);
                            let next = m_eg + inc;
                            if next >= 127 {
                                m_eg = 127;
                                m_stage = EgStage::Off;
                            } else {
                                m_eg = next;
                            }
                        }
                    }

                    let (mi, ci) = if use_pm {
                        let fnum_pm =
                            (i32::from(fnum) + ((fnum_top * pm_buf[i]) >> 2)).max(0) as u32;
                        let pm_base = fnum_pm << block;
                        let m_inc = if mod_pm {
                            (pm_base * mod_mult) >> 1
                        } else {
                            mod_inc_static
                        };
                        let c_inc = if car_pm {
                            (pm_base * car_mult) >> 1
                        } else {
                            car_inc_static
                        };
                        (m_inc, c_inc)
                    } else {
                        (mod_inc_static, car_inc_static)
                    };

                    // Modulator phase + exact Table III-6 feedback (0, π/16..4π)
                    m_phase = m_phase.wrapping_add(mi) & 0x7_FFFF;
                    let fb = if fb_level == 0 {
                        0
                    } else {
                        (m_prev1 + m_prev2) >> (7 - fb_level)
                    };
                    let mod_idx = (((m_phase >> 9) as i32) + fb) & 1023;
                    let mod_wave = i32::from(mod_sine[mod_idx as usize]);
                    let mod_atten = (m_eg + mod_base_atten + if mod_am { am_buf[i] } else { 0 })
                        .min(255) as usize;
                    // mod_out in [-1024..=+1024] (Q10)
                    let mod_out = (mod_wave * i32::from(EG_GAIN_U16[mod_atten])) >> 13;
                    m_prev2 = m_prev1;
                    m_prev1 = mod_out;

                    // Carrier phase + exact Yamaha OPLL FM (±8π full-scale: mod_out << 2)
                    c_phase = c_phase.wrapping_add(ci) & 0x7_FFFF;
                    let car_idx = (((c_phase >> 9) as i32) + (mod_out << 2)) & 1023;
                    let car_wave = i32::from(car_sine[car_idx as usize]);
                    let car_atten = (c_eg + car_base_atten + if car_am { am_buf[i] } else { 0 })
                        .min(255) as usize;
                    if !muted {
                        // car_out in [-2048..=+2048] (Q11)
                        mix_buf[i] += (car_wave * i32::from(EG_GAIN_U16[car_atten])) >> 12;
                    }
                }

                c.mod_op.phase = m_phase;
                c.mod_op.eg_level = m_eg;
                c.mod_op.eg_stage = m_stage;
                c.mod_op.prev_out = m_prev1;
                c.mod_op.prev_out2 = m_prev2;
                c.car_op.phase = c_phase;
                c.car_op.eg_level = c_eg;
                c.car_op.eg_stage = c_stage;
            }

            self.eg_counter = eg_start.wrapping_add(n as u32);

            // Emit summed chunk into BlipBlock!
            const VRC7_MIX_SCALE: f32 = 0.14 / 2048.0;
            for &m in &mix_buf[..n] {
                let new_lvl = (m as f32) * VRC7_MIX_SCALE;
                if new_lvl != cur_lvl {
                    blip.add_delta_q32(pos_q32, new_lvl - cur_lvl);
                    cur_lvl = new_lvl;
                }
                pos_q32 = pos_q32.wrapping_add(step_q32);
            }
            done += n;
        }
        self.div_rem = end_div_rem;
        self.last_out = cur_lvl;
        *last_lvl = cur_lvl;
    }
}
