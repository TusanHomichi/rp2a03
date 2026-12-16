//! Clean-room Nintendo MMC5 expansion audio (`$5000..=$5007`, `$5010..=$5011`, `$5015`).
//!
//! Provides two 2A03-compatible pulse channels (without sweep units and without
//! low-period muting) clocked by a 240 Hz frame sequencer, plus an 8-bit direct
//! PCM output channel (`$5011`).

use crate::resample_blep::BlipBlock;

const LENGTH_TABLE: [u8; 32] = [
    10, 254, 20, 2, 40, 4, 80, 6, 160, 8, 60, 10, 14, 12, 26, 14, 12, 16, 24, 18, 48, 20, 96, 22,
    192, 24, 72, 26, 16, 28, 32, 30,
];

const DUTY_TABLE: [[u8; 8]; 4] = [
    [0, 1, 0, 0, 0, 0, 0, 0],
    [0, 1, 1, 0, 0, 0, 0, 0],
    [0, 1, 1, 1, 1, 0, 0, 0],
    [1, 0, 0, 1, 1, 1, 1, 1],
];

const DUTY_MASKS: [u8; 4] = [0b0000_0010, 0b0000_0110, 0b0001_1110, 0b1111_1001];

const fn build_pulse_f32() -> [f32; 31] {
    let mut table = [0.0_f32; 31];
    let mut i = 1usize;
    while i < 31 {
        table[i] = (95.88_f64 / (8128.0_f64 / (i as f64) + 100.0_f64)) as f32;
        i += 1;
    }
    table
}

static MMC5_PULSE_F32: [f32; 31] = build_pulse_f32();

const FRAME_PERIOD_CYCLES: u32 = 7_458;

#[derive(Debug, Clone, Copy, Default)]
struct Mmc5Pulse {
    enabled: bool,
    duty: u8,
    duty_pos: u8,
    length_halt: bool,
    length_counter: u8,
    constant_volume: bool,
    volume_or_period: u8,
    env_start: bool,
    env_divider: u8,
    env_decay: u8,
    timer_period: u16,
    timer_counter: u16,
}

impl Mmc5Pulse {
    fn new() -> Self {
        Self {
            timer_counter: 2,
            ..Self::default()
        }
    }

    fn clock_envelope(&mut self) {
        if self.env_start {
            self.env_start = false;
            self.env_decay = 15;
            self.env_divider = self.volume_or_period;
        } else if self.env_divider == 0 {
            self.env_divider = self.volume_or_period;
            if self.env_decay > 0 {
                self.env_decay -= 1;
            } else if self.length_halt {
                self.env_decay = 15;
            }
        } else {
            self.env_divider -= 1;
        }
    }

    fn clock_length(&mut self) {
        if !self.length_halt && self.length_counter > 0 {
            self.length_counter -= 1;
        }
    }

    #[inline(always)]
    fn output(&self) -> u8 {
        if self.length_counter == 0
            || DUTY_TABLE[usize::from(self.duty & 3)][usize::from(self.duty_pos & 7)] == 0
        {
            0
        } else if self.constant_volume {
            self.volume_or_period
        } else {
            self.env_decay
        }
    }

    #[inline]
    fn step_cycles(&mut self, cycles: u32) {
        let c = u32::from(self.timer_counter);
        if cycles < c {
            self.timer_counter = (c - cycles) as u16;
            return;
        }
        let reload = (u32::from(self.timer_period) + 1) * 2;
        let after = cycles - c;
        let ticks = 1 + after / reload;
        let rem = after % reload;
        self.duty_pos = (self.duty_pos.wrapping_add(ticks as u8)) & 7;
        self.timer_counter = (reload - rem) as u16;
    }
}

/// Nintendo MMC5 3-channel expansion audio (2 Pulse + 8-bit PCM).
#[derive(Debug, Clone)]
pub struct Mmc5Audio {
    pulse1: Mmc5Pulse,
    pulse2: Mmc5Pulse,
    pcm_read_mode: bool,
    pcm_level: u8,
    frame_counter: u32,
    mute_mask: u8,
}

impl Default for Mmc5Audio {
    fn default() -> Self {
        Self::new()
    }
}

impl Mmc5Audio {
    pub fn new() -> Self {
        Self {
            pulse1: Mmc5Pulse::new(),
            pulse2: Mmc5Pulse::new(),
            pcm_read_mode: false,
            pcm_level: 0,
            frame_counter: FRAME_PERIOD_CYCLES,
            mute_mask: 0,
        }
    }

    pub fn reset(&mut self) {
        let mute = self.mute_mask;
        *self = Self::new();
        self.mute_mask = mute;
    }

    /// Sets host mute mask (`bits 0..=2`: Pulse 1, Pulse 2, PCM).
    pub fn set_mute_mask(&mut self, mask: u8) {
        self.mute_mask = mask & 0x07;
    }

    pub fn write_register(&mut self, addr: u16, val: u8) -> bool {
        match addr {
            0x5000 | 0x5004 => {
                let p = if addr == 0x5000 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.duty = (val >> 6) & 3;
                p.length_halt = (val & 0x20) != 0;
                p.constant_volume = (val & 0x10) != 0;
                p.volume_or_period = val & 0x0F;
                true
            }
            0x5002 | 0x5006 => {
                let p = if addr == 0x5002 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.timer_period = (p.timer_period & 0x0700) | u16::from(val);
                true
            }
            0x5003 | 0x5007 => {
                let p = if addr == 0x5003 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.timer_period = (p.timer_period & 0x00FF) | (u16::from(val & 0x07) << 8);
                if p.enabled {
                    p.length_counter = LENGTH_TABLE[usize::from(val >> 3)];
                }
                p.duty_pos = 0;
                p.env_start = true;
                true
            }
            0x5010 => {
                self.pcm_read_mode = (val & 0x01) != 0;
                true
            }
            0x5011 => {
                if !self.pcm_read_mode && val != 0 {
                    self.pcm_level = val;
                }
                true
            }
            0x5015 => {
                self.pulse1.enabled = (val & 0x01) != 0;
                if !self.pulse1.enabled {
                    self.pulse1.length_counter = 0;
                }
                self.pulse2.enabled = (val & 0x02) != 0;
                if !self.pulse2.enabled {
                    self.pulse2.length_counter = 0;
                }
                true
            }
            _ => false,
        }
    }

    pub fn read_register(&self, addr: u16) -> Option<u8> {
        if addr == 0x5015 {
            let mut s = 0u8;
            if self.pulse1.length_counter > 0 {
                s |= 0x01;
            }
            if self.pulse2.length_counter > 0 {
                s |= 0x02;
            }
            Some(s)
        } else {
            None
        }
    }

    #[inline]
    pub fn cycles_until_next_event(&self) -> u32 {
        let mut next = self.frame_counter;
        if self.pulse1.length_counter > 0 {
            next = next.min(u32::from(self.pulse1.timer_counter));
        }
        if self.pulse2.length_counter > 0 {
            next = next.min(u32::from(self.pulse2.timer_counter));
        }
        next.max(1)
    }

    #[inline]
    pub fn step_cycles(&mut self, cycles: u32) {
        self.pulse1.step_cycles(cycles);
        self.pulse2.step_cycles(cycles);
        let mut rem = cycles;
        while rem >= self.frame_counter {
            rem -= self.frame_counter;
            self.frame_counter = FRAME_PERIOD_CYCLES;
            self.pulse1.clock_envelope();
            self.pulse2.clock_envelope();
            self.pulse1.clock_length();
            self.pulse2.clock_length();
        }
        self.frame_counter -= rem;
    }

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
        let pcm = if (self.mute_mask & 4) == 0 {
            self.pcm_level
        } else {
            0
        };
        let psum = p1 + p2;
        let pulse_out = if psum == 0 {
            0.0
        } else {
            95.88 / (8128.0 / f32::from(psum) + 100.0)
        };
        let pcm_out = f32::from(pcm) * (0.35 / 255.0);
        pulse_out + pcm_out
    }

    #[inline(always)]
    fn pcm_f32(&self) -> f32 {
        if (self.mute_mask & 4) == 0 {
            f32::from(self.pcm_level) * (0.35 / 255.0)
        } else {
            0.0
        }
    }

    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        mut cycles: u32,
        mut cyc_off: u32,
        last_lvl: &mut f32,
        blip: &mut BlipBlock,
    ) {
        let pcm_lvl = self.pcm_f32();
        while cycles > 0 {
            let chunk = cycles.min(self.frame_counter);
            let p1_vol = if (self.mute_mask & 1) == 0 && self.pulse1.length_counter > 0 {
                if self.pulse1.constant_volume {
                    self.pulse1.volume_or_period
                } else {
                    self.pulse1.env_decay
                }
            } else {
                0
            };
            let p2_vol = if (self.mute_mask & 2) == 0 && self.pulse2.length_counter > 0 {
                if self.pulse2.constant_volume {
                    self.pulse2.volume_or_period
                } else {
                    self.pulse2.env_decay
                }
            } else {
                0
            };
            let m1 = DUTY_MASKS[usize::from(self.pulse1.duty & 3)];
            let m2 = DUTY_MASKS[usize::from(self.pulse2.duty & 3)];
            let mut o1 = if p1_vol != 0 && ((m1 >> (self.pulse1.duty_pos & 7)) & 1) != 0 {
                p1_vol
            } else {
                0
            };
            let mut o2 = if p2_vol != 0 && ((m2 >> (self.pulse2.duty_pos & 7)) & 1) != 0 {
                p2_vol
            } else {
                0
            };
            let mut cur_lvl = MMC5_PULSE_F32[usize::from(o1 + o2)] + pcm_lvl;
            if cur_lvl != *last_lvl {
                blip.add_delta_at_cycle(cyc_off, cur_lvl - *last_lvl);
                *last_lvl = cur_lvl;
            }

            match (p1_vol != 0, p2_vol != 0) {
                (false, false) => {
                    self.pulse1.step_cycles(chunk);
                    self.pulse2.step_cycles(chunk);
                }
                (true, false) => {
                    self.pulse2.step_cycles(chunk);
                    let hi = MMC5_PULSE_F32[usize::from(p1_vol)] + pcm_lvl;
                    let reload = (u32::from(self.pulse1.timer_period) + 1) * 2;
                    let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
                    let mut t = u32::from(self.pulse1.timer_counter);
                    let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
                    let mut dp = self.pulse1.duty_pos & 7;
                    while t <= chunk {
                        dp = (dp + 1) & 7;
                        let new_lvl = if ((m1 >> dp) & 1) != 0 { hi } else { pcm_lvl };
                        if new_lvl != cur_lvl {
                            blip.add_delta_q32(pos_q32, new_lvl - cur_lvl);
                            cur_lvl = new_lvl;
                        }
                        t += reload;
                        pos_q32 = pos_q32.wrapping_add(step_q32);
                    }
                    self.pulse1.duty_pos = dp;
                    self.pulse1.timer_counter = (t - chunk) as u16;
                    *last_lvl = cur_lvl;
                }
                (false, true) => {
                    self.pulse1.step_cycles(chunk);
                    let hi = MMC5_PULSE_F32[usize::from(p2_vol)] + pcm_lvl;
                    let reload = (u32::from(self.pulse2.timer_period) + 1) * 2;
                    let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
                    let mut t = u32::from(self.pulse2.timer_counter);
                    let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
                    let mut dp = self.pulse2.duty_pos & 7;
                    while t <= chunk {
                        dp = (dp + 1) & 7;
                        let new_lvl = if ((m2 >> dp) & 1) != 0 { hi } else { pcm_lvl };
                        if new_lvl != cur_lvl {
                            blip.add_delta_q32(pos_q32, new_lvl - cur_lvl);
                            cur_lvl = new_lvl;
                        }
                        t += reload;
                        pos_q32 = pos_q32.wrapping_add(step_q32);
                    }
                    self.pulse2.duty_pos = dp;
                    self.pulse2.timer_counter = (t - chunk) as u16;
                    *last_lvl = cur_lvl;
                }
                (true, true) => {
                    let r1 = (u32::from(self.pulse1.timer_period) + 1) * 2;
                    let r2 = (u32::from(self.pulse2.timer_period) + 1) * 2;
                    let s1_q32 = u64::from(r1).wrapping_mul(blip.step_q32);
                    let s2_q32 = u64::from(r2).wrapping_mul(blip.step_q32);
                    let mut t1 = u32::from(self.pulse1.timer_counter);
                    let mut t2 = u32::from(self.pulse2.timer_counter);
                    let mut p1_q32 = blip.cycle_to_q32(cyc_off + t1);
                    let mut p2_q32 = blip.cycle_to_q32(cyc_off + t2);
                    let mut dp1 = self.pulse1.duty_pos & 7;
                    let mut dp2 = self.pulse2.duty_pos & 7;
                    loop {
                        if t1 <= t2 {
                            if t1 > chunk {
                                break;
                            }
                            dp1 = (dp1 + 1) & 7;
                            let new_o1 = if ((m1 >> dp1) & 1) != 0 { p1_vol } else { 0 };
                            if new_o1 != o1 {
                                o1 = new_o1;
                                let new_lvl = MMC5_PULSE_F32[usize::from(o1 + o2)] + pcm_lvl;
                                blip.add_delta_q32(p1_q32, new_lvl - cur_lvl);
                                cur_lvl = new_lvl;
                            }
                            t1 += r1;
                            p1_q32 = p1_q32.wrapping_add(s1_q32);
                        } else {
                            if t2 > chunk {
                                break;
                            }
                            dp2 = (dp2 + 1) & 7;
                            let new_o2 = if ((m2 >> dp2) & 1) != 0 { p2_vol } else { 0 };
                            if new_o2 != o2 {
                                o2 = new_o2;
                                let new_lvl = MMC5_PULSE_F32[usize::from(o1 + o2)] + pcm_lvl;
                                blip.add_delta_q32(p2_q32, new_lvl - cur_lvl);
                                cur_lvl = new_lvl;
                            }
                            t2 += r2;
                            p2_q32 = p2_q32.wrapping_add(s2_q32);
                        }
                    }
                    self.pulse1.duty_pos = dp1;
                    self.pulse1.timer_counter = (t1 - chunk) as u16;
                    self.pulse2.duty_pos = dp2;
                    self.pulse2.timer_counter = (t2 - chunk) as u16;
                    *last_lvl = cur_lvl;
                }
            }

            self.frame_counter -= chunk;
            if self.frame_counter == 0 {
                self.frame_counter = FRAME_PERIOD_CYCLES;
                self.pulse1.clock_envelope();
                self.pulse2.clock_envelope();
                self.pulse1.clock_length();
                self.pulse2.clock_length();
            }
            cyc_off += chunk;
            cycles -= chunk;
        }
    }
}
