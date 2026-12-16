//! Clean-room Konami VRC6 expansion audio chip (`$9000..=$9003`, `$A000..=$A002`, `$B000..=$B002`).
//!
//! Features two 4-bit variable-duty pulse channels (8 duty ratios + ignore-duty
//! mode) and one 6-bit sawtooth channel with `$9003` frequency scaling / halt.

use crate::resample_blep::BlipBlock;

const VRC6_UNIT: f32 = 0.007_52;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Vrc6Pulse {
    enabled: bool,
    ignore_duty: bool,
    duty: u8,
    volume: u8,
    period: u16,
    timer: u16,
    step: u8,
}

impl Default for Vrc6Pulse {
    fn default() -> Self {
        Self {
            enabled: false,
            ignore_duty: false,
            duty: 0,
            volume: 0,
            period: 0,
            timer: 1,
            step: 15,
        }
    }
}

impl Vrc6Pulse {
    #[inline(always)]
    fn effective_period(&self, shift: u8) -> u16 {
        (self.period >> shift) + 1
    }

    #[inline(always)]
    fn output(&self) -> u8 {
        if !self.enabled {
            return 0;
        }
        if self.ignore_duty || self.step <= self.duty {
            self.volume
        } else {
            0
        }
    }

    #[inline]
    fn step_cycles(&mut self, mut cycles: u32, shift: u8) {
        if !self.enabled {
            return;
        }
        let reload = u32::from(self.effective_period(shift));
        let mut t = u32::from(self.timer);
        while cycles >= t {
            cycles -= t;
            self.step = if self.step == 0 { 15 } else { self.step - 1 };
            t = reload;
        }
        self.timer = (t - cycles) as u16;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Vrc6Saw {
    enabled: bool,
    rate: u8,
    period: u16,
    timer: u16,
    accum: u8,
    step: u8,
}

impl Default for Vrc6Saw {
    fn default() -> Self {
        Self {
            enabled: false,
            rate: 0,
            period: 0,
            timer: 1,
            accum: 0,
            step: 0,
        }
    }
}

impl Vrc6Saw {
    #[inline(always)]
    fn effective_period(&self, shift: u8) -> u16 {
        (self.period >> shift) + 1
    }

    #[inline(always)]
    fn output(&self) -> u8 {
        if self.enabled { self.accum >> 3 } else { 0 }
    }

    #[inline]
    fn step_cycles(&mut self, mut cycles: u32, shift: u8) {
        if !self.enabled {
            return;
        }
        let reload = u32::from(self.effective_period(shift));
        let mut t = u32::from(self.timer);
        while cycles >= t {
            cycles -= t;
            self.step += 1;
            if self.step >= 14 {
                self.step = 0;
                self.accum = 0;
            } else if (self.step & 1) == 0 {
                self.accum = self.accum.wrapping_add(self.rate);
            }
            t = reload;
        }
        self.timer = (t - cycles) as u16;
    }
}

/// Konami VRC6 3-channel expansion synthesizer (2 Pulse + 1 Sawtooth).
#[derive(Debug, Clone, Default)]
pub struct Vrc6Audio {
    pulse1: Vrc6Pulse,
    pulse2: Vrc6Pulse,
    saw: Vrc6Saw,
    halt: bool,
    freq_shift: u8,
    mute_mask: u8,
}

impl Vrc6Audio {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        let mute = self.mute_mask;
        *self = Self::default();
        self.mute_mask = mute;
    }

    /// Sets host mute mask (`bits 0..=2`: Pulse 1, Pulse 2, Sawtooth).
    pub fn set_mute_mask(&mut self, mask: u8) {
        self.mute_mask = mask & 0x07;
    }

    pub fn write_register(&mut self, addr: u16, val: u8) -> bool {
        match addr {
            0x9000 | 0xA000 => {
                let p = if addr == 0x9000 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.ignore_duty = (val & 0x80) != 0;
                p.duty = (val >> 4) & 0x07;
                p.volume = val & 0x0F;
                true
            }
            0x9001 | 0xA001 => {
                let p = if addr == 0x9001 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.period = (p.period & 0x0F00) | u16::from(val);
                true
            }
            0x9002 | 0xA002 => {
                let p = if addr == 0x9002 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.period = (p.period & 0x00FF) | (u16::from(val & 0x0F) << 8);
                let en = (val & 0x80) != 0;
                if !en {
                    p.step = 15;
                }
                p.enabled = en;
                true
            }
            0x9003 => {
                self.halt = (val & 0x01) != 0;
                self.freq_shift = if (val & 0x04) != 0 {
                    8
                } else if (val & 0x02) != 0 {
                    4
                } else {
                    0
                };
                true
            }
            0xB000 => {
                self.saw.rate = val & 0x3F;
                true
            }
            0xB001 => {
                self.saw.period = (self.saw.period & 0x0F00) | u16::from(val);
                true
            }
            0xB002 => {
                self.saw.period = (self.saw.period & 0x00FF) | (u16::from(val & 0x0F) << 8);
                let en = (val & 0x80) != 0;
                if !en {
                    self.saw.accum = 0;
                    self.saw.step = 0;
                }
                self.saw.enabled = en;
                true
            }
            _ => false,
        }
    }

    #[inline]
    pub fn cycles_until_next_event(&self) -> u32 {
        if self.halt {
            return u32::MAX;
        }
        let mut next = u32::MAX;
        if self.pulse1.enabled {
            next = next.min(u32::from(self.pulse1.timer));
        }
        if self.pulse2.enabled {
            next = next.min(u32::from(self.pulse2.timer));
        }
        if self.saw.enabled {
            next = next.min(u32::from(self.saw.timer));
        }
        next
    }

    #[inline]
    pub fn step_cycles(&mut self, cycles: u32) {
        if self.halt {
            return;
        }
        let shift = self.freq_shift;
        self.pulse1.step_cycles(cycles, shift);
        self.pulse2.step_cycles(cycles, shift);
        self.saw.step_cycles(cycles, shift);
    }

    /// Mixed VRC6 output scaled to hardware balance relative to 2A03 (`0.0..~0.42`).
    #[inline]
    pub fn output(&self) -> f32 {
        let p1 = if (self.mute_mask & 1) == 0 {
            self.pulse1.output()
        } else {
            0
        };
        let p2 = if (self.mute_mask & 2) == 0 {
            self.pulse2.output()
        } else {
            0
        };
        let s = if (self.mute_mask & 4) == 0 {
            self.saw.output()
        } else {
            0
        };
        // Hardware VRC6 DAC: 6-bit linear sum (0..=61), ~0.00752 per step matches
        // a 2A03 pulse channel at equal volume.
        f32::from(p1 + p2 + s) * 0.007_52
    }

    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        last_lvl: &mut f32,
        blip: &mut BlipBlock,
    ) {
        let cur = self.output();
        if cur != *last_lvl {
            blip.add_delta_at_cycle(cyc_off, cur - *last_lvl);
            *last_lvl = cur;
        }
        if self.halt || cycles == 0 {
            return;
        }
        let shift = self.freq_shift;
        let mut total = cur;

        for ch in 0..2usize {
            let muted = (self.mute_mask & (1u8 << ch)) != 0;
            let p = if ch == 0 {
                &mut self.pulse1
            } else {
                &mut self.pulse2
            };
            if !p.enabled {
                continue;
            }
            let reload = u32::from(p.effective_period(shift));
            if muted || p.volume == 0 || p.ignore_duty {
                let c = u32::from(p.timer);
                if cycles < c {
                    p.timer = (c - cycles) as u16;
                } else {
                    let after = cycles - c;
                    let ticks = 1 + after / reload;
                    let rem = after % reload;
                    p.step = p.step.wrapping_sub((ticks & 15) as u8) & 15;
                    p.timer = (reload - rem) as u16;
                }
                continue;
            }
            let hi = f32::from(p.volume) * VRC6_UNIT;
            let duty = p.duty;
            let mut step = p.step & 15;
            let mut ch_lvl = if step <= duty { hi } else { 0.0 };
            let mut t = u32::from(p.timer);
            let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
            let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
            while t <= cycles {
                step = step.wrapping_sub(1) & 15;
                let new_lvl = if step <= duty { hi } else { 0.0 };
                if new_lvl != ch_lvl {
                    let d = new_lvl - ch_lvl;
                    blip.add_delta_q32(pos_q32, d);
                    ch_lvl = new_lvl;
                    total += d;
                }
                t += reload;
                pos_q32 = pos_q32.wrapping_add(step_q32);
            }
            p.step = step;
            p.timer = (t - cycles) as u16;
        }

        if self.saw.enabled {
            let reload = u32::from(self.saw.effective_period(shift));
            let muted = (self.mute_mask & 4) != 0;
            if muted || self.saw.rate == 0 {
                self.saw.step_cycles(cycles, shift);
            } else {
                let mut ch_lvl = f32::from(self.saw.accum >> 3) * VRC6_UNIT;
                let rate = self.saw.rate;
                let mut accum = self.saw.accum;
                let mut step = self.saw.step;
                let mut t = u32::from(self.saw.timer);
                let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
                let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
                while t <= cycles {
                    step += 1;
                    if step >= 14 {
                        step = 0;
                        accum = 0;
                    } else if (step & 1) == 0 {
                        accum = accum.wrapping_add(rate);
                    }
                    let new_lvl = f32::from(accum >> 3) * VRC6_UNIT;
                    if new_lvl != ch_lvl {
                        let d = new_lvl - ch_lvl;
                        blip.add_delta_q32(pos_q32, d);
                        ch_lvl = new_lvl;
                        total += d;
                    }
                    t += reload;
                    pos_q32 = pos_q32.wrapping_add(step_q32);
                }
                self.saw.accum = accum;
                self.saw.step = step;
                self.saw.timer = (t - cycles) as u16;
            }
        }

        *last_lvl = total;
    }
}
