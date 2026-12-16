//! Clean-room Namco 163 (N163) expansion wavetable synthesizer (`$4800`, `$F800`).
//!
//! Models the 128-byte shared internal RAM, 1–8 time-multiplexed channels
//! (`15` CPU cycles per active channel slot), 24-bit phase accumulators,
//! 18-bit frequency registers, variable waveform lengths (`4..=256` nibbles),
//! and 4-bit per-channel volume.

use crate::resample_blep::BlipBlock;

/// Namco 163 1–8 channel wavetable expansion synthesizer.
#[derive(Debug, Clone)]
pub struct N163Audio {
    ram: [u8; 128],
    addr: u8,
    auto_inc: bool,
    slot_cycles: u8,
    current_slot: u8,
    chan_out: [f32; 8],
    mute_mask: u8,
}

impl Default for N163Audio {
    fn default() -> Self {
        Self::new()
    }
}

impl N163Audio {
    pub fn new() -> Self {
        Self {
            ram: [0; 128],
            addr: 0,
            auto_inc: false,
            slot_cycles: 15,
            current_slot: 0,
            chan_out: [0.0; 8],
            mute_mask: 0,
        }
    }

    pub fn reset(&mut self) {
        let mute = self.mute_mask;
        *self = Self::new();
        self.mute_mask = mute;
    }

    pub fn set_mute_mask(&mut self, mask: u8) {
        self.mute_mask = mask;
    }

    #[inline(always)]
    fn num_channels(&self) -> u8 {
        ((self.ram[0x7F] >> 4) & 0x07) + 1
    }

    pub fn write_register(&mut self, addr: u16, val: u8) -> bool {
        match addr {
            0x4800..=0x4FFF => {
                self.ram[usize::from(self.addr & 0x7F)] = val;
                if self.auto_inc {
                    self.addr = (self.addr + 1) & 0x7F;
                }
                true
            }
            0xF800..=0xFFFF => {
                self.addr = val & 0x7F;
                self.auto_inc = (val & 0x80) != 0;
                true
            }
            _ => false,
        }
    }

    pub fn read_register(&mut self, addr: u16) -> Option<u8> {
        if (0x4800..=0x4FFF).contains(&addr) {
            let val = self.ram[usize::from(self.addr & 0x7F)];
            if self.auto_inc {
                self.addr = (self.addr + 1) & 0x7F;
            }
            Some(val)
        } else {
            None
        }
    }

    #[inline]
    fn update_channel(&mut self, ch_from_top: u8) {
        // Hardware channels are numbered from $78 downwards: slot 0 -> $78 (ch 7),
        // slot 1 -> $70 (ch 6), ..., slot (N-1) -> $78 - (N-1)*8.
        let ch = 7usize.saturating_sub(usize::from(ch_from_top));
        let base = 0x40 + ch * 8;

        let freq = u32::from(self.ram[base])
            | (u32::from(self.ram[base + 2]) << 8)
            | (u32::from(self.ram[base + 4] & 0x03) << 16);
        let mut phase = u32::from(self.ram[base + 1])
            | (u32::from(self.ram[base + 3]) << 8)
            | (u32::from(self.ram[base + 5]) << 16);
        let wave_len = (256u32 - u32::from(self.ram[base + 4] & 0xFC)) << 16;
        phase = phase.wrapping_add(freq);
        if wave_len > 0 {
            while phase >= wave_len {
                phase -= wave_len;
            }
        }
        self.ram[base + 1] = phase as u8;
        self.ram[base + 3] = (phase >> 8) as u8;
        self.ram[base + 5] = (phase >> 16) as u8;

        let sample_idx = ((phase >> 16) + u32::from(self.ram[base + 6])) & 0xFF;
        let byte = self.ram[(sample_idx >> 1) as usize];
        let nibble = if (sample_idx & 1) == 0 {
            byte & 0x0F
        } else {
            byte >> 4
        };
        let vol = self.ram[base + 7] & 0x0F;
        let centered = i32::from(nibble) - 8;
        self.chan_out[usize::from(ch_from_top)] = (centered * i32::from(vol)) as f32;
    }

    #[inline]
    pub fn cycles_until_next_event(&self) -> u32 {
        u32::from(self.slot_cycles).max(1)
    }

    #[inline]
    pub fn step_cycles(&mut self, mut cycles: u32) {
        let count = self.num_channels();
        while cycles >= u32::from(self.slot_cycles) {
            cycles -= u32::from(self.slot_cycles);
            self.slot_cycles = 15;
            if self.current_slot >= count {
                self.current_slot = 0;
            }
            let slot = self.current_slot;
            self.update_channel(slot);
            self.current_slot += 1;
            if self.current_slot >= count {
                self.current_slot = 0;
            }
        }
        self.slot_cycles -= cycles as u8;
    }

    /// Time-multiplexed N163 output averaged across active slots (matching the
    /// real cartridge low-pass behavior, scaled relative to 2A03).
    #[inline]
    pub fn output(&self) -> f32 {
        let count = usize::from(self.num_channels());
        let mut sum = 0.0_f32;
        for i in 0..count {
            if (self.mute_mask & (1u8 << i)) == 0 {
                sum += self.chan_out[i];
            }
        }
        // Each channel spans -120..=+105; average over active slots and scale.
        (sum / (count as f32)) * (0.45 / 120.0)
    }

    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        last_lvl: &mut f32,
        blip: &mut BlipBlock,
    ) {
        let count = self.num_channels();
        let scale = (0.45 / 120.0) / f32::from(count);

        let cur_total = self.output();
        if cur_total != *last_lvl {
            blip.add_delta_at_cycle(cyc_off, cur_total - *last_lvl);
            *last_lvl = cur_total;
        }
        if cycles == 0 {
            return;
        }

        let sc = u32::from(self.slot_cycles);
        if cycles < sc {
            self.slot_cycles = (sc - cycles) as u8;
            return;
        }

        let start_slot = if self.current_slot >= count {
            0
        } else {
            self.current_slot
        };
        let after_first = cycles - sc;
        let total_slot_ticks = 1 + after_first / 15;
        let rem_cycles = after_first % 15;
        self.slot_cycles = (15 - rem_cycles) as u8;
        self.current_slot = ((u32::from(start_slot) + total_slot_ticks) % u32::from(count)) as u8;

        let period = 15 * u32::from(count);
        let step_q32 = u64::from(period).wrapping_mul(blip.step_q32);
        let mut total = cur_total;

        for slot in 0..count {
            let slot_usize = usize::from(slot);
            let offset_slots = if slot >= start_slot {
                u32::from(slot - start_slot)
            } else {
                u32::from(count - start_slot + slot)
            };
            let first_t = sc + offset_slots * 15;
            if first_t > cycles {
                continue;
            }

            let ch = 7usize.saturating_sub(slot_usize);
            let base = 0x40 + ch * 8;
            let freq = u32::from(self.ram[base])
                | (u32::from(self.ram[base + 2]) << 8)
                | (u32::from(self.ram[base + 4] & 0x03) << 16);
            let mut phase = u32::from(self.ram[base + 1])
                | (u32::from(self.ram[base + 3]) << 8)
                | (u32::from(self.ram[base + 5]) << 16);
            let wave_len = (256u32 - u32::from(self.ram[base + 4] & 0xFC)) << 16;
            let wave_off = u32::from(self.ram[base + 6]);
            let vol = i32::from(self.ram[base + 7] & 0x0F);
            let muted = (self.mute_mask & (1u8 << slot)) != 0;

            if muted || vol == 0 || freq == 0 {
                let ticks = 1 + (cycles - first_t) / period;
                let adv = u64::from(phase) + u64::from(ticks) * u64::from(freq);
                phase = if wave_len > 0 {
                    (adv % u64::from(wave_len)) as u32
                } else {
                    (adv & 0x00FF_FFFF) as u32
                };
                self.ram[base + 1] = phase as u8;
                self.ram[base + 3] = (phase >> 8) as u8;
                self.ram[base + 5] = (phase >> 16) as u8;
                let sample_idx = ((phase >> 16) + wave_off) & 0xFF;
                let byte = self.ram[(sample_idx >> 1) as usize];
                let nibble = if (sample_idx & 1) == 0 {
                    byte & 0x0F
                } else {
                    byte >> 4
                };
                let new_raw = ((i32::from(nibble) - 8) * vol) as f32;
                let prev_lvl = if muted {
                    0.0
                } else {
                    self.chan_out[slot_usize] * scale
                };
                let new_lvl = if muted { 0.0 } else { new_raw * scale };
                if new_lvl != prev_lvl {
                    let d = new_lvl - prev_lvl;
                    blip.add_delta_at_cycle(cyc_off + first_t, d);
                    total += d;
                }
                self.chan_out[slot_usize] = new_raw;
                continue;
            }

            let vol_scale = (vol as f32) * scale;
            let mut last_raw = self.chan_out[slot_usize] as i32;
            let mut ch_lvl = (last_raw as f32) * scale;
            let mut t = first_t;

            // Precompute the 16 possible scaled sample levels so each transition
            // is a single array load (no int->float conversion or multiply!).
            let mut lvl_lut = [0.0_f32; 16];
            for (i, slot_lvl) in lvl_lut.iter_mut().enumerate() {
                *slot_lvl = ((i as i32 - 8) as f32) * vol_scale;
            }

            // Division-free phase-skipping loop when freq < 0x10000: jump
            // straight to the next wavetable sample boundary!
            if freq < 0x1_0000 {
                let first_ticks = (0x1_0000 - (phase & 0xFFFF)).div_ceil(freq).max(1);
                let first_edge_t = t + (first_ticks - 1) * period;
                if first_edge_t > cycles {
                    let rem_ticks = 1 + (cycles - t) / period;
                    phase = phase.wrapping_add(freq * rem_ticks);
                    if wave_len > 0 && phase >= wave_len {
                        phase %= wave_len;
                    }
                } else {
                    let step_lo = (0x1_0000 / freq).max(1);
                    let step_hi = step_lo + 1;
                    let lo_phase = freq.wrapping_mul(step_lo);
                    let hi_phase = freq.wrapping_mul(step_hi);
                    let thresh = 0x1_0000u32.saturating_sub(lo_phase);
                    let lo_cyc = step_lo * period;
                    let hi_cyc = step_hi * period;
                    let lo_q32 = u64::from(lo_cyc).wrapping_mul(blip.step_q32);
                    let hi_q32 = u64::from(hi_cyc).wrapping_mul(blip.step_q32);

                    t = first_edge_t;
                    let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
                    phase = phase.wrapping_add(freq * first_ticks);
                    if wave_len > 0 && phase >= wave_len {
                        phase -= wave_len;
                        if phase >= wave_len {
                            phase %= wave_len;
                        }
                    }
                    loop {
                        let sample_idx = ((phase >> 16) + wave_off) & 0xFF;
                        let nibble = usize::from(
                            (self.ram[(sample_idx >> 1) as usize] >> ((sample_idx & 1) << 2))
                                & 0x0F,
                        );
                        let new_lvl = lvl_lut[nibble];
                        if new_lvl != ch_lvl {
                            let d = new_lvl - ch_lvl;
                            blip.add_delta_q32_nonzero(pos_q32, d);
                            ch_lvl = new_lvl;
                            total += d;
                            last_raw = (nibble as i32 - 8) * vol;
                        }

                        let rem = phase & 0xFFFF;
                        let (dt, dp, dq) = if rem >= thresh {
                            (lo_cyc, lo_phase, lo_q32)
                        } else {
                            (hi_cyc, hi_phase, hi_q32)
                        };
                        if t + dt > cycles {
                            let rem_ticks = (cycles - t) / period;
                            phase = phase.wrapping_add(freq * rem_ticks);
                            if wave_len > 0 && phase >= wave_len {
                                phase %= wave_len;
                            }
                            break;
                        }
                        t += dt;
                        pos_q32 = pos_q32.wrapping_add(dq);
                        phase = phase.wrapping_add(dp);
                        if wave_len > 0 && phase >= wave_len {
                            phase -= wave_len;
                            if phase >= wave_len {
                                phase %= wave_len;
                            }
                        }
                    }
                }
            } else {
                let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
                while t <= cycles {
                    phase = phase.wrapping_add(freq);
                    if wave_len > 0 && phase >= wave_len {
                        phase -= wave_len;
                        if phase >= wave_len {
                            phase %= wave_len;
                        }
                    }
                    let sample_idx = ((phase >> 16) + wave_off) & 0xFF;
                    let nibble = usize::from(
                        (self.ram[(sample_idx >> 1) as usize] >> ((sample_idx & 1) << 2)) & 0x0F,
                    );
                    let new_lvl = lvl_lut[nibble];
                    if new_lvl != ch_lvl {
                        let d = new_lvl - ch_lvl;
                        blip.add_delta_q32_nonzero(pos_q32, d);
                        ch_lvl = new_lvl;
                        total += d;
                        last_raw = (nibble as i32 - 8) * vol;
                    }
                    t += period;
                    pos_q32 = pos_q32.wrapping_add(step_q32);
                }
            }

            self.ram[base + 1] = phase as u8;
            self.ram[base + 3] = (phase >> 8) as u8;
            self.ram[base + 5] = (phase >> 16) as u8;
            self.chan_out[slot_usize] = last_raw as f32;
        }

        *last_lvl = total;
    }
}
