//! Clean-room Sunsoft 5B (Yamaha YM2149 / AY-3-8910) expansion audio chip
//! (`$C000` register select, `$E000` data write).
//!
//! Models 3 square-wave tone channels, 17-bit LFSR noise, all 16 hardware
//! 32-step envelope shapes, and the YM2149 1.5 dB/step logarithmic DAC.

use crate::resample_blep::BlipBlock;

/// 32-step YM2149 logarithmic DAC table (1.5 dB/step, 0 = silence, 31 = 1.0).
const fn build_dac_table() -> [f32; 32] {
    // 10^(-1.5 / 20) = 0.841395141645195
    const STEP: f64 = 0.841_395_141_645_195;
    let mut table = [0.0_f32; 32];
    let mut amp = 1.0_f64;
    let mut i = 31usize;
    while i >= 1 {
        table[i] = amp as f32;
        amp *= STEP;
        i -= 1;
    }
    table
}

/// Hardware-calibrated YM2149 DAC table (`* 0.22` relative to 2A03).
const fn build_dac_scaled() -> [f32; 32] {
    const STEP: f64 = 0.841_395_141_645_195;
    let mut table = [0.0_f32; 32];
    let mut amp = 1.0_f64;
    let mut i = 31usize;
    while i >= 1 {
        table[i] = (amp * 0.22) as f32;
        amp *= STEP;
        i -= 1;
    }
    table
}

static YM2149_DAC: [f32; 32] = build_dac_table();
static YM2149_DAC_SCALED: [f32; 32] = build_dac_scaled();

/// Sunsoft 5B (YM2149 / AY-3-8910) 3-channel PSG expansion synthesizer.
#[derive(Debug, Clone)]
pub struct Sunsoft5bAudio {
    addr: u8,
    regs: [u8; 16],
    prescaler: u8, // divides CPU clock by 16 for tone/noise/envelope ticks
    tone_counter: [u16; 3],
    tone_out: [bool; 3],
    noise_counter: u8,
    noise_lfsr: u32,
    env_counter: u16,
    env_step: u8,
    env_level: u8,
    env_holding: bool,
    env_attack: bool,
    mute_mask: u8,
}

impl Default for Sunsoft5bAudio {
    fn default() -> Self {
        Self::new()
    }
}

impl Sunsoft5bAudio {
    pub fn new() -> Self {
        Self {
            addr: 0,
            regs: [0; 16],
            prescaler: 16,
            tone_counter: [1; 3],
            tone_out: [false; 3],
            noise_counter: 1,
            noise_lfsr: 1,
            env_counter: 1,
            env_step: 0,
            env_level: 0,
            env_holding: true,
            env_attack: false,
            mute_mask: 0,
        }
    }

    pub fn reset(&mut self) {
        let mute = self.mute_mask;
        *self = Self::new();
        self.mute_mask = mute;
    }

    /// Sets host mute mask (`bits 0..=2`: channels A, B, C).
    pub fn set_mute_mask(&mut self, mask: u8) {
        self.mute_mask = mask & 0x07;
    }

    pub fn write_register(&mut self, addr: u16, val: u8) -> bool {
        match addr {
            0xC000..=0xDFFF => {
                self.addr = val & 0x0F;
                true
            }
            0xE000..=0xFFFF => {
                let r = usize::from(self.addr & 0x0F);
                self.regs[r] = val;
                if r == 0x0D {
                    self.env_step = 0;
                    self.env_holding = false;
                    self.env_attack = (val & 0x04) != 0;
                    self.env_level = if self.env_attack { 0 } else { 31 };
                }
                true
            }
            _ => false,
        }
    }

    #[inline(always)]
    fn tone_period(&self, ch: usize) -> u16 {
        let lo = u16::from(self.regs[ch * 2]);
        let hi = u16::from(self.regs[ch * 2 + 1] & 0x0F);
        (lo | (hi << 8)).max(1)
    }

    #[inline(always)]
    fn noise_period(&self) -> u8 {
        (self.regs[6] & 0x1F).max(1)
    }

    #[inline(always)]
    fn env_period(&self) -> u16 {
        u16::from_le_bytes([self.regs[11], self.regs[12]]).max(1)
    }

    #[inline]
    fn tick_16(&mut self) {
        // 3 tone channels
        for ch in 0..3 {
            if self.tone_counter[ch] <= 1 {
                self.tone_counter[ch] = self.tone_period(ch);
                self.tone_out[ch] = !self.tone_out[ch];
            } else {
                self.tone_counter[ch] -= 1;
            }
        }
        // Noise (runs at half tone clock = every 2 ticks -> double period)
        if self.noise_counter <= 1 {
            self.noise_counter = self.noise_period().saturating_mul(2);
            let fb = ((self.noise_lfsr) ^ (self.noise_lfsr >> 3)) & 1;
            self.noise_lfsr = (self.noise_lfsr >> 1) | (fb << 16);
        } else {
            self.noise_counter -= 1;
        }
        // Hardware envelope
        if !self.env_holding {
            if self.env_counter <= 1 {
                self.env_counter = self.env_period();
                if self.env_step < 31 {
                    self.env_step += 1;
                    self.env_level = if self.env_attack {
                        self.env_step
                    } else {
                        31 - self.env_step
                    };
                } else {
                    let shape = self.regs[13] & 0x0F;
                    let cont = (shape & 0x08) != 0;
                    let alt = (shape & 0x02) != 0;
                    let hold = (shape & 0x01) != 0;
                    if !cont {
                        self.env_holding = true;
                        self.env_level = 0;
                    } else if hold {
                        self.env_holding = true;
                        self.env_level = if self.env_attack ^ alt { 31 } else { 0 };
                    } else {
                        if alt {
                            self.env_attack = !self.env_attack;
                        }
                        self.env_step = 0;
                        self.env_level = if self.env_attack { 0 } else { 31 };
                    }
                }
            } else {
                self.env_counter -= 1;
            }
        }
    }

    #[inline]
    pub fn cycles_until_next_event(&self) -> u32 {
        let mut min_ticks = u32::MAX;
        for ch in 0..3 {
            let vol = self.regs[8 + ch];
            if (vol & 0x1F) != 0 {
                min_ticks = min_ticks.min(u32::from(self.tone_counter[ch]));
            }
        }
        if (self.regs[7] & 0x38) != 0x38 {
            min_ticks = min_ticks.min(u32::from(self.noise_counter));
        }
        if !self.env_holding {
            min_ticks = min_ticks.min(u32::from(self.env_counter));
        }
        if min_ticks == u32::MAX {
            u32::MAX
        } else {
            u32::from(self.prescaler) + (min_ticks - 1) * 16
        }
    }

    #[inline]
    pub fn step_cycles(&mut self, mut cycles: u32) {
        while cycles >= u32::from(self.prescaler) {
            cycles -= u32::from(self.prescaler);
            self.prescaler = 16;
            self.tick_16();
        }
        self.prescaler -= cycles as u8;
    }

    #[inline]
    pub fn output(&self) -> f32 {
        let mixer = self.regs[7];
        let noise_high = (self.noise_lfsr & 1) != 0;
        let mut sum = 0.0_f32;
        for ch in 0..3 {
            if (self.mute_mask & (1u8 << ch)) != 0 {
                continue;
            }
            let tone_off = (mixer & (1u8 << ch)) != 0;
            let noise_off = (mixer & (8u8 << ch)) != 0;
            let high = (tone_off || self.tone_out[ch]) && (noise_off || noise_high);
            if high {
                let reg = self.regs[8 + ch];
                let idx = if (reg & 0x10) != 0 {
                    usize::from(self.env_level & 31)
                } else {
                    let v = reg & 0x0F;
                    if v == 0 { 0 } else { usize::from(v * 2 + 1) }
                };
                sum += YM2149_DAC[idx];
            }
        }
        // Calibrated to hardware Sunsoft 5B output balance relative to 2A03.
        sum * 0.22
    }

    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        cycles: u32,
        cyc_off: u32,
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

        let pre = u32::from(self.prescaler);
        if cycles < pre {
            self.prescaler = (pre - cycles) as u8;
            return;
        }
        let after_first = cycles - pre;
        let total_ticks = 1 + after_first / 16;
        let rem_cycles = after_first % 16;
        self.prescaler = (16 - rem_cycles) as u8;

        let mixer = self.regs[7];
        let any_noise = (mixer & 0x38) != 0x38;
        let any_env =
            !self.env_holding && ((self.regs[8] | self.regs[9] | self.regs[10]) & 0x10) != 0;

        if !any_noise && !any_env {
            let mut total = cur;
            for ch in 0..3 {
                let period = u32::from(self.tone_period(ch));
                let muted = (self.mute_mask & (1u8 << ch)) != 0;
                let tone_off = (mixer & (1u8 << ch)) != 0;
                let reg = self.regs[8 + ch];
                let idx = if (reg & 0x10) != 0 {
                    usize::from(self.env_level & 31)
                } else {
                    let v = reg & 0x0F;
                    if v == 0 { 0 } else { usize::from(v * 2 + 1) }
                };
                let amp = YM2149_DAC_SCALED[idx];
                let tc = u32::from(self.tone_counter[ch]);

                if muted || tone_off || amp == 0.0 {
                    if total_ticks < tc {
                        self.tone_counter[ch] = (tc - total_ticks) as u16;
                    } else {
                        let a = total_ticks - tc;
                        let flips = 1 + a / period;
                        let r = a % period;
                        if (flips & 1) != 0 {
                            self.tone_out[ch] = !self.tone_out[ch];
                        }
                        self.tone_counter[ch] = (period - r) as u16;
                    }
                    continue;
                }

                let mut tick = tc;
                let mut high = self.tone_out[ch];
                let step_q32 = u64::from(period * 16).wrapping_mul(blip.step_q32);
                let mut pos_q32 = blip.cycle_to_q32(cyc_off + pre + (tick - 1) * 16);
                while tick <= total_ticks {
                    high = !high;
                    let d = if high { amp } else { -amp };
                    blip.add_delta_q32(pos_q32, d);
                    total += d;
                    tick += period;
                    pos_q32 = pos_q32.wrapping_add(step_q32);
                }
                self.tone_out[ch] = high;
                self.tone_counter[ch] = (tick - total_ticks) as u16;
            }
            let nc = u32::from(self.noise_counter);
            let np = u32::from(self.noise_period().saturating_mul(2));
            if total_ticks < nc {
                self.noise_counter = (nc - total_ticks) as u8;
            } else {
                let r = (total_ticks - nc) % np;
                self.noise_counter = (np - r) as u8;
            }
            *last_lvl = total;
            return;
        }

        let mut tick = 0u32;
        while tick < total_ticks {
            let mut jump = total_ticks - tick;
            for &tc in &self.tone_counter {
                jump = jump.min(u32::from(tc));
            }
            if any_noise {
                jump = jump.min(u32::from(self.noise_counter));
            }
            if !self.env_holding {
                jump = jump.min(u32::from(self.env_counter));
            }
            jump = jump.max(1);
            tick += jump;

            for ch in 0..3 {
                let tc = u32::from(self.tone_counter[ch]);
                if tc <= jump {
                    self.tone_counter[ch] = self.tone_period(ch);
                    self.tone_out[ch] = !self.tone_out[ch];
                } else {
                    self.tone_counter[ch] = (tc - jump) as u16;
                }
            }
            let nc = u32::from(self.noise_counter);
            if any_noise {
                if nc <= jump {
                    self.noise_counter = self.noise_period().saturating_mul(2);
                    let fb = (self.noise_lfsr ^ (self.noise_lfsr >> 3)) & 1;
                    self.noise_lfsr = (self.noise_lfsr >> 1) | (fb << 16);
                } else {
                    self.noise_counter = (nc - jump) as u8;
                }
            } else {
                let np = u32::from(self.noise_period().saturating_mul(2));
                if jump < nc {
                    self.noise_counter = (nc - jump) as u8;
                } else {
                    let r = (jump - nc) % np;
                    self.noise_counter = (np - r) as u8;
                }
            }
            if !self.env_holding {
                let ec = u32::from(self.env_counter);
                if ec <= jump {
                    self.env_counter = self.env_period();
                    if self.env_step < 31 {
                        self.env_step += 1;
                        self.env_level = if self.env_attack {
                            self.env_step
                        } else {
                            31 - self.env_step
                        };
                    } else {
                        let shape = self.regs[13] & 0x0F;
                        let cont = (shape & 0x08) != 0;
                        let alt = (shape & 0x02) != 0;
                        let hold = (shape & 0x01) != 0;
                        if !cont {
                            self.env_holding = true;
                            self.env_level = 0;
                        } else if hold {
                            self.env_holding = true;
                            self.env_level = if self.env_attack ^ alt { 31 } else { 0 };
                        } else {
                            if alt {
                                self.env_attack = !self.env_attack;
                            }
                            self.env_step = 0;
                            self.env_level = if self.env_attack { 0 } else { 31 };
                        }
                    }
                } else {
                    self.env_counter = (ec - jump) as u16;
                }
            }

            let new_lvl = self.output();
            if new_lvl != cur {
                blip.add_delta_at_cycle(cyc_off + pre + (tick - 1) * 16, new_lvl - cur);
                cur = new_lvl;
            }
        }
        *last_lvl = cur;
    }
}
