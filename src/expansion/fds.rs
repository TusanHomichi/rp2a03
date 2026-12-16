//! Clean-room Nintendo Famicom Disk System (FDS / RP2C33) wavetable synthesizer
//! (`$4040..=$4092`).
//!
//! Models the 64×6-bit wavetable RAM, volume and modulation envelopes, 32×3-bit
//! FM modulation table with 7-bit signed counter and hardware pitch-modulation
//! shift, and 4 master volume attenuation levels.

use crate::resample_blep::BlipBlock;

const MOD_DELTA: [i8; 8] = [0, 1, 2, 4, 0, -4, -2, -1];
const MASTER_VOL_SCALE: [f32; 4] = [1.0, 2.0 / 3.0, 0.5, 0.4];

/// Nintendo FDS single-channel wavetable + FM modulation synthesizer.
#[derive(Debug, Clone)]
pub struct FdsAudio {
    wave_ram: [u8; 64],
    mod_table: [u8; 32],
    wave_write_enable: bool,
    master_volume: u8,
    env_master_speed: u8,
    envelopes_disabled: bool,
    wave_halted: bool,

    // Volume envelope ($4080)
    vol_env_disabled: bool,
    vol_env_increase: bool,
    vol_env_speed: u8,
    vol_env_timer: u32,
    vol_gain: u8,

    // Modulation envelope ($4084)
    mod_env_disabled: bool,
    mod_env_increase: bool,
    mod_env_speed: u8,
    mod_env_timer: u32,
    mod_gain: u8,

    // Wave oscillator ($4082..=$4083)
    wave_freq: u16,
    wave_accum: u32,
    wave_out_latch: u8,

    // Modulation unit ($4085..=$4088)
    mod_counter: i8, // signed 7-bit (-64..=+63)
    mod_freq: u16,
    mod_halted: bool,
    mod_accum: u32,
    mod_pos: u8,

    muted: bool,
}

impl Default for FdsAudio {
    fn default() -> Self {
        Self::new()
    }
}

impl FdsAudio {
    pub fn new() -> Self {
        Self {
            wave_ram: [0; 64],
            mod_table: [0; 32],
            wave_write_enable: false,
            master_volume: 0,
            env_master_speed: 0xE8,
            envelopes_disabled: true,
            wave_halted: true,
            vol_env_disabled: true,
            vol_env_increase: false,
            vol_env_speed: 0,
            vol_env_timer: 1,
            vol_gain: 0,
            mod_env_disabled: true,
            mod_env_increase: false,
            mod_env_speed: 0,
            mod_env_timer: 1,
            mod_gain: 0,
            wave_freq: 0,
            wave_accum: 0,
            wave_out_latch: 0,
            mod_counter: 0,
            mod_freq: 0,
            mod_halted: true,
            mod_accum: 0,
            mod_pos: 0,
            muted: false,
        }
    }

    pub fn reset(&mut self) {
        let muted = self.muted;
        *self = Self::new();
        self.muted = muted;
    }

    pub fn set_muted(&mut self, muted: bool) {
        self.muted = muted;
    }

    #[inline(always)]
    fn env_period(&self, speed: u8) -> u32 {
        8 * (u32::from(speed) + 1) * (u32::from(self.env_master_speed) + 1)
    }

    pub fn write_register(&mut self, addr: u16, val: u8) -> bool {
        match addr {
            0x4040..=0x407F => {
                if self.wave_write_enable {
                    self.wave_ram[usize::from(addr - 0x4040)] = val & 0x3F;
                }
                true
            }
            0x4080 => {
                self.vol_env_disabled = (val & 0x80) != 0;
                self.vol_env_increase = (val & 0x40) != 0;
                self.vol_env_speed = val & 0x3F;
                if self.vol_env_disabled {
                    self.vol_gain = val & 0x3F;
                } else {
                    self.vol_env_timer = self.env_period(self.vol_env_speed);
                }
                true
            }
            0x4082 => {
                self.wave_freq = (self.wave_freq & 0x0F00) | u16::from(val);
                true
            }
            0x4083 => {
                self.wave_freq = (self.wave_freq & 0x00FF) | (u16::from(val & 0x0F) << 8);
                self.wave_halted = (val & 0x80) != 0;
                self.envelopes_disabled = (val & 0x40) != 0;
                if self.wave_halted {
                    self.wave_accum = 0;
                }
                true
            }
            0x4084 => {
                self.mod_env_disabled = (val & 0x80) != 0;
                self.mod_env_increase = (val & 0x40) != 0;
                self.mod_env_speed = val & 0x3F;
                if self.mod_env_disabled {
                    self.mod_gain = val & 0x3F;
                } else {
                    self.mod_env_timer = self.env_period(self.mod_env_speed);
                }
                true
            }
            0x4085 => {
                // Sign-extend 7-bit counter to i8 (-64..=+63).
                self.mod_counter = ((val << 1) as i8) >> 1;
                true
            }
            0x4086 => {
                self.mod_freq = (self.mod_freq & 0x0F00) | u16::from(val);
                true
            }
            0x4087 => {
                self.mod_freq = (self.mod_freq & 0x00FF) | (u16::from(val & 0x0F) << 8);
                self.mod_halted = (val & 0x80) != 0;
                if self.mod_halted {
                    self.mod_accum = 0;
                }
                true
            }
            0x4088 => {
                if self.mod_halted {
                    let entry = val & 0x07;
                    let idx = usize::from(self.mod_pos & 31);
                    self.mod_table[idx] = entry;
                    self.mod_pos = (self.mod_pos + 1) & 31;
                }
                true
            }
            0x4089 => {
                self.wave_write_enable = (val & 0x80) != 0;
                self.master_volume = val & 0x03;
                true
            }
            0x408A => {
                self.env_master_speed = val;
                true
            }
            _ => false,
        }
    }

    pub fn read_register(&self, addr: u16) -> Option<u8> {
        match addr {
            0x4040..=0x407F => Some(0x40 | self.wave_ram[usize::from(addr - 0x4040)]),
            0x4090 => Some(0x40 | (self.vol_gain & 0x3F)),
            0x4092 => Some(0x40 | (self.mod_gain & 0x3F)),
            _ => None,
        }
    }

    /// Computes hardware FM pitch offset applied to `wave_freq`.
    #[inline]
    fn mod_pitch_delta(&self) -> i32 {
        if self.mod_gain == 0 || self.wave_freq == 0 {
            return 0;
        }
        let mut temp = i32::from(self.mod_counter) * i32::from(self.mod_gain);
        let mut rem = temp & 0x0F;
        temp >>= 4;
        if rem > 0 && (temp & 0x80) == 0 {
            if self.mod_counter < 0 {
                temp -= 1;
            } else {
                temp += 2;
            }
        }
        let _ = &mut rem;
        // Wrap to signed 8-bit (-64..=+191 per hardware 8-bit adder behavior).
        let signed = if temp >= 192 {
            temp - 256
        } else if temp < -64 {
            temp + 256
        } else {
            temp
        };
        let mut out = i32::from(self.wave_freq) * signed;
        if out > 0 && (out & 0x3F) != 0 {
            out += 0x40;
        }
        out >> 6
    }

    #[inline]
    pub fn cycles_until_next_event(&self) -> u32 {
        if self.wave_halted || self.wave_freq == 0 {
            return u32::MAX;
        }
        let eff_freq = (i32::from(self.wave_freq) + self.mod_pitch_delta()).max(0) as u32;
        if eff_freq == 0 {
            return 64;
        }
        let to_next_step = (0x1_0000 - (self.wave_accum & 0xFFFF)).div_ceil(eff_freq);
        to_next_step.clamp(1, 64)
    }

    #[inline]
    pub fn step_cycles(&mut self, cycles: u32) {
        // 1. Envelopes
        if !self.wave_halted && !self.envelopes_disabled && self.env_master_speed != 0 {
            if !self.vol_env_disabled {
                let mut rem = cycles;
                let period = self.env_period(self.vol_env_speed);
                while rem >= self.vol_env_timer {
                    rem -= self.vol_env_timer;
                    self.vol_env_timer = period;
                    if self.vol_env_increase {
                        if self.vol_gain < 32 {
                            self.vol_gain += 1;
                        }
                    } else if self.vol_gain > 0 {
                        self.vol_gain -= 1;
                    }
                }
                self.vol_env_timer -= rem;
            }
            if !self.mod_env_disabled {
                let mut rem = cycles;
                let period = self.env_period(self.mod_env_speed);
                while rem >= self.mod_env_timer {
                    rem -= self.mod_env_timer;
                    self.mod_env_timer = period;
                    if self.mod_env_increase {
                        if self.mod_gain < 32 {
                            self.mod_gain += 1;
                        }
                    } else if self.mod_gain > 0 {
                        self.mod_gain -= 1;
                    }
                }
                self.mod_env_timer -= rem;
            }
        }

        // 2. Modulation unit
        if !self.mod_halted && self.mod_freq != 0 {
            let prev = self.mod_accum >> 16;
            self.mod_accum = self
                .mod_accum
                .wrapping_add(u32::from(self.mod_freq) * cycles);
            let ticks = (self.mod_accum >> 16).wrapping_sub(prev);
            for _ in 0..ticks.min(32) {
                let entry = self.mod_table[usize::from(self.mod_pos & 31)];
                self.mod_pos = (self.mod_pos + 1) & 31;
                if entry == 4 {
                    self.mod_counter = 0;
                } else {
                    let next = self.mod_counter.wrapping_add(MOD_DELTA[usize::from(entry)]);
                    self.mod_counter = (next << 1) >> 1;
                }
            }
        }

        // 3. Wave oscillator
        if !self.wave_halted && self.wave_freq != 0 && !self.wave_write_enable {
            let eff_freq = (i32::from(self.wave_freq) + self.mod_pitch_delta()).max(0) as u32;
            self.wave_accum = self.wave_accum.wrapping_add(eff_freq * cycles);
            let idx = ((self.wave_accum >> 16) & 63) as usize;
            self.wave_out_latch = self.wave_ram[idx];
        }
    }

    /// Hardware-calibrated FDS output (`0.0..~0.45`).
    #[inline]
    pub fn output(&self) -> f32 {
        if self.muted {
            return 0.0;
        }
        let gain = self.vol_gain.min(32);
        let raw = u32::from(self.wave_out_latch) * u32::from(gain);
        let scale = MASTER_VOL_SCALE[usize::from(self.master_volume & 3)];
        (raw as f32) * (0.45 / (63.0 * 32.0)) * scale
    }

    #[inline(always)]
    fn render_wave_span(
        &mut self,
        span_cycles: u32,
        cyc_off: u32,
        eff_freq: u32,
        step_scale: f32,
        cur: &mut f32,
        blip: &mut BlipBlock,
    ) {
        if eff_freq == 0 || span_cycles == 0 {
            return;
        }
        let mut accum = self.wave_accum;
        let first = (0x1_0000 - (accum & 0xFFFF)).div_ceil(eff_freq).max(1);
        if first > span_cycles {
            self.wave_accum = accum.wrapping_add(eff_freq.wrapping_mul(span_cycles));
            return;
        }
        let step_lo = (0x1_0000 / eff_freq).max(1);
        let step_hi = step_lo + 1;
        let lo_delta = eff_freq.wrapping_mul(step_lo);
        let hi_delta = eff_freq.wrapping_mul(step_hi);
        let thresh = 0x1_0000u32.saturating_sub(lo_delta);
        let q32_lo = u64::from(step_lo).wrapping_mul(blip.step_q32);
        let q32_hi = u64::from(step_hi).wrapping_mul(blip.step_q32);

        let mut t = first;
        accum = accum.wrapping_add(eff_freq.wrapping_mul(first));
        let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
        let mut latch = self.wave_out_latch;
        let mut lvl = *cur;
        loop {
            let sample = self.wave_ram[((accum >> 16) & 63) as usize];
            if sample != latch {
                latch = sample;
                let new_lvl = f32::from(sample) * step_scale;
                blip.add_delta_q32_nonzero(pos_q32, new_lvl - lvl);
                lvl = new_lvl;
            }
            let rem = accum & 0xFFFF;
            let (dt, da, dq) = if rem >= thresh {
                (step_lo, lo_delta, q32_lo)
            } else {
                (step_hi, hi_delta, q32_hi)
            };
            if t + dt > span_cycles {
                accum = accum.wrapping_add(eff_freq.wrapping_mul(span_cycles - t));
                break;
            }
            t += dt;
            accum = accum.wrapping_add(da);
            pos_q32 = pos_q32.wrapping_add(dq);
        }
        self.wave_accum = accum;
        self.wave_out_latch = latch;
        *cur = lvl;
    }

    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        mut cycles: u32,
        mut cyc_off: u32,
        last_lvl: &mut f32,
        blip: &mut BlipBlock,
    ) {
        let mut cur = self.output();
        if cur != *last_lvl {
            blip.add_delta_at_cycle(cyc_off, cur - *last_lvl);
            *last_lvl = cur;
        }
        if cycles == 0 {
            return;
        }
        if self.wave_halted || self.wave_freq == 0 || self.wave_write_enable || self.muted {
            self.step_cycles(cycles);
            let new_lvl = self.output();
            if new_lvl != cur {
                blip.add_delta_at_cycle(cyc_off + cycles, new_lvl - cur);
                *last_lvl = new_lvl;
            }
            return;
        }

        let env_active = !self.envelopes_disabled && self.env_master_speed != 0;
        let vol_env_on = env_active && !self.vol_env_disabled;
        let mod_env_on = env_active && !self.mod_env_disabled;
        let mod_on = !self.mod_halted && self.mod_freq != 0;

        let master_scale =
            (0.45 / (63.0 * 32.0)) * MASTER_VOL_SCALE[usize::from(self.master_volume & 3)];

        // Fast division-free path: static envelopes & no active modulation -> constant eff_freq!
        if !vol_env_on && !mod_env_on && !mod_on {
            let eff_freq = (i32::from(self.wave_freq) + self.mod_pitch_delta()).max(0) as u32;
            let step_scale = f32::from(self.vol_gain.min(32)) * master_scale;
            self.render_wave_span(cycles, cyc_off, eff_freq, step_scale, &mut cur, blip);
            *last_lvl = cur;
            return;
        }

        // General path: jump directly between slow events (modulation table ticks
        // and volume/mod envelope ticks) while running the division-free Bresenham
        // wavetable renderer across each constant-frequency, constant-gain span!
        let vol_period = if vol_env_on {
            self.env_period(self.vol_env_speed)
        } else {
            0
        };
        let mod_env_period = if mod_env_on {
            self.env_period(self.mod_env_speed)
        } else {
            0
        };
        let mod_freq_u32 = u32::from(self.mod_freq);

        while cycles > 0 {
            let mut span = cycles;
            let to_mod = if mod_on {
                let tm = (0x1_0000 - (self.mod_accum & 0xFFFF))
                    .div_ceil(mod_freq_u32)
                    .max(1);
                span = span.min(tm);
                tm
            } else {
                u32::MAX
            };
            if vol_env_on {
                span = span.min(self.vol_env_timer.max(1));
            }
            if mod_env_on {
                span = span.min(self.mod_env_timer.max(1));
            }
            span = span.max(1);

            let eff_freq = (i32::from(self.wave_freq) + self.mod_pitch_delta()).max(0) as u32;
            let step_scale = f32::from(self.vol_gain.min(32)) * master_scale;
            self.render_wave_span(span, cyc_off, eff_freq, step_scale, &mut cur, blip);

            cyc_off += span;
            cycles -= span;

            // Advance slow events that occurred across `span`.
            if vol_env_on {
                if span >= self.vol_env_timer {
                    self.vol_env_timer = vol_period;
                    let old_gain = self.vol_gain;
                    if self.vol_env_increase {
                        if self.vol_gain < 32 {
                            self.vol_gain += 1;
                        }
                    } else if self.vol_gain > 0 {
                        self.vol_gain -= 1;
                    }
                    if self.vol_gain != old_gain {
                        let new_lvl = f32::from(self.wave_out_latch)
                            * f32::from(self.vol_gain.min(32))
                            * master_scale;
                        if new_lvl != cur {
                            blip.add_delta_at_cycle(cyc_off, new_lvl - cur);
                            cur = new_lvl;
                        }
                    }
                } else {
                    self.vol_env_timer -= span;
                }
            }
            if mod_env_on {
                if span >= self.mod_env_timer {
                    self.mod_env_timer = mod_env_period;
                    if self.mod_env_increase {
                        if self.mod_gain < 32 {
                            self.mod_gain += 1;
                        }
                    } else if self.mod_gain > 0 {
                        self.mod_gain -= 1;
                    }
                } else {
                    self.mod_env_timer -= span;
                }
            }
            if mod_on {
                let prev = self.mod_accum >> 16;
                self.mod_accum = self.mod_accum.wrapping_add(mod_freq_u32.wrapping_mul(span));
                if span == to_mod {
                    let ticks = (self.mod_accum >> 16).wrapping_sub(prev);
                    for _ in 0..ticks.min(32) {
                        let entry = self.mod_table[usize::from(self.mod_pos & 31)];
                        self.mod_pos = (self.mod_pos + 1) & 31;
                        if entry == 4 {
                            self.mod_counter = 0;
                        } else {
                            let next = self.mod_counter.wrapping_add(MOD_DELTA[usize::from(entry)]);
                            self.mod_counter = (next << 1) >> 1;
                        }
                    }
                }
            }
        }
        *last_lvl = cur;
    }
}
