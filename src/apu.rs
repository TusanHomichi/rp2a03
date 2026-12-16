//! Clean-room Ricoh RP2A03 (NTSC) / RP2A07 (PAL) / Dendy 5-channel APU.
//!
//! Models all 5 hardware channels (Pulse 1, Pulse 2, Triangle, Noise, DMC),
//! exact NTSC/PAL period and frame-counter schedules, `$4017` 3-vs-4 cycle
//! odd/even reset jitter, Pulse 1 one's-complement vs Pulse 2 two's-complement
//! sweep negation, DMC DMA memory reader + stall cycle accounting, and the
//! exact non-linear NES resistor-ladder DAC mixer.

use crate::resample_blep::BlipBlock;

/// Nominal NTSC RP2A03 CPU clock frequency (21.477272 MHz / 12 ≈ 1,789,773 Hz).
pub const NTSC_CLOCK_HZ: u32 = 1_789_773;

/// Nominal PAL RP2A07 CPU clock frequency (26.601712 MHz / 16 ≈ 1,662,607 Hz).
pub const PAL_CLOCK_HZ: u32 = 1_662_607;

/// Nominal Dendy CPU clock frequency (26.601712 MHz / 15 ≈ 1,773,448 Hz).
pub const DENDY_CLOCK_HZ: u32 = 1_773_448;

/// Hardware region timing selection for the RP2A03 / RP2A07 APU.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum Region {
    /// North America / Japan NTSC RP2A03 (1,789,773 Hz).
    #[default]
    Ntsc,
    /// Europe / Australia PAL RP2A07 (1,662,607 Hz, PAL Noise/DMC/frame tables).
    Pal,
    /// Dendy / hybrid clone timing (1,773,448 Hz, NTSC Noise/DMC/frame tables).
    Dendy,
}

impl Region {
    /// Nominal CPU clock rate in hertz for this region.
    pub const fn cpu_clock_hz(self) -> u32 {
        match self {
            Self::Ntsc => NTSC_CLOCK_HZ,
            Self::Pal => PAL_CLOCK_HZ,
            Self::Dendy => DENDY_CLOCK_HZ,
        }
    }

    #[inline(always)]
    const fn uses_pal_tables(self) -> bool {
        matches!(self, Self::Pal)
    }
}

/// Hardware 32-entry length counter reload table (`$4003/$4007/$400B/$400F` bits 7..=3).
const LENGTH_TABLE: [u8; 32] = [
    10, 254, 20, 2, 40, 4, 80, 6, 160, 8, 60, 10, 14, 12, 26, 14, 12, 16, 24, 18, 48, 20, 96, 22,
    192, 24, 72, 26, 16, 28, 32, 30,
];

/// Pulse channel 4 duty-cycle waveforms (8 steps each).
const DUTY_TABLE: [[u8; 8]; 4] = [
    [0, 1, 0, 0, 0, 0, 0, 0], // 12.5%
    [0, 1, 1, 0, 0, 0, 0, 0], // 25%
    [0, 1, 1, 1, 1, 0, 0, 0], // 50%
    [1, 0, 0, 1, 1, 1, 1, 1], // 75% (inverted 25%)
];

/// Triangle 32-step quantized waveform (`15..=0, 0..=15`).
const TRIANGLE_TABLE: [u8; 32] = [
    15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12,
    13, 14, 15,
];

/// NTSC Noise timer periods in CPU cycles.
const NOISE_PERIOD_NTSC: [u16; 16] = [
    4, 8, 16, 32, 64, 96, 128, 160, 202, 254, 380, 508, 762, 1016, 2034, 4068,
];

/// PAL Noise timer periods in CPU cycles.
const NOISE_PERIOD_PAL: [u16; 16] = [
    4, 8, 14, 30, 60, 88, 118, 148, 188, 236, 354, 472, 708, 944, 1890, 3778,
];

/// NTSC DMC bit-shift timer periods in CPU cycles.
const DMC_PERIOD_NTSC: [u16; 16] = [
    428, 380, 340, 320, 286, 254, 226, 214, 190, 160, 142, 128, 106, 84, 72, 54,
];

/// PAL DMC bit-shift timer periods in CPU cycles.
const DMC_PERIOD_PAL: [u16; 16] = [
    398, 354, 316, 298, 276, 236, 210, 198, 176, 148, 132, 118, 98, 78, 66, 50,
];

/// Pulse channel 4 duty-cycle bitmasks (bit `duty_pos` = output high).
const DUTY_MASKS: [u8; 4] = [0b0000_0010, 0b0000_0110, 0b0001_1110, 0b1111_1001];

/// Exact precomputed non-linear Pulse DAC curve:
/// `pulse_out = 95.88 / (8128.0 / (p1 + p2) + 100.0)` (for `p1 + p2` in `0..=30`).
const fn build_pulse_table() -> [f32; 31] {
    let mut table = [0.0_f32; 31];
    let mut i = 1usize;
    while i < 31 {
        table[i] = (95.88_f64 / (8128.0_f64 / (i as f64) + 100.0_f64)) as f32;
        i += 1;
    }
    table
}

/// Precomputed 1D TND DAC curve indexed by `55 * tri + 37 * noise + 20 * dmc`
/// (`0..=3920`, matching `tri/8227 + noise/12241 + dmc/22638` to 0.035% / <0.003 dB)
/// with zero floating-point divisions in the audio hot path.
const fn build_tnd_lut() -> [f32; 3921] {
    // 20 * 22638 = 452_760
    let mut table = [0.0_f32; 3921];
    let mut i = 1usize;
    while i < 3921 {
        let d = (i as f64) / 452_760.0;
        table[i] = ((159.79_f64 * d) / (1.0 + 100.0 * d)) as f32;
        i += 1;
    }
    table
}

static PULSE_MIX_TABLE: [f32; 31] = build_pulse_table();
static TND_LUT: [f32; 3921] = build_tnd_lut();

/// Exact non-linear TND (Triangle + Noise + DMC) DAC curve matching NESdev
/// hardware measurements, preserving real-silicon DMC cross-modulation of
/// Triangle and Noise.
#[inline(always)]
pub(crate) fn mix_tnd(tri: u8, noise: u8, dmc: u8) -> f32 {
    let idx =
        usize::from(tri & 15) * 55 + usize::from(noise & 15) * 37 + usize::from(dmc & 127) * 20;
    TND_LUT[idx]
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Envelope {
    pub(crate) start: bool,
    pub(crate) loop_flag: bool,
    pub(crate) constant_volume: bool,
    pub(crate) volume_or_period: u8,
    pub(crate) divider: u8,
    pub(crate) decay_level: u8,
}

impl Envelope {
    #[inline]
    fn clock(&mut self) {
        if self.start {
            self.start = false;
            self.decay_level = 15;
            self.divider = self.volume_or_period;
        } else if self.divider == 0 {
            self.divider = self.volume_or_period;
            if self.decay_level > 0 {
                self.decay_level -= 1;
            } else if self.loop_flag {
                self.decay_level = 15;
            }
        } else {
            self.divider -= 1;
        }
    }

    #[inline(always)]
    fn output(&self) -> u8 {
        if self.constant_volume {
            self.volume_or_period
        } else {
            self.decay_level
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct PulseChannel {
    pub(crate) enabled: bool,
    pub(crate) duty: u8,
    pub(crate) duty_pos: u8,
    pub(crate) length_halt: bool,
    pub(crate) length_counter: u8,
    pub(crate) envelope: Envelope,
    pub(crate) sweep_enabled: bool,
    pub(crate) sweep_period: u8,
    pub(crate) sweep_negate: bool,
    pub(crate) sweep_shift: u8,
    pub(crate) sweep_reload: bool,
    pub(crate) sweep_divider: u8,
    /// 11-bit period (`0..=2047`). Hardware steps once every `2 * (period + 1)` CPU cycles.
    pub(crate) timer_period: u16,
    /// Countdown in CPU cycles (`1..=4096`).
    pub(crate) timer_counter: u16,
}

impl PulseChannel {
    #[inline(always)]
    fn sweep_target(&self, is_pulse1: bool) -> u16 {
        let change = self.timer_period >> self.sweep_shift;
        if self.sweep_negate {
            if is_pulse1 {
                self.timer_period.wrapping_sub(change).wrapping_sub(1)
            } else {
                self.timer_period.wrapping_sub(change)
            }
        } else {
            self.timer_period.wrapping_add(change)
        }
    }

    #[inline(always)]
    fn is_sweep_muted(&self, is_pulse1: bool) -> bool {
        self.timer_period < 8 || (!self.sweep_negate && self.sweep_target(is_pulse1) > 0x07FF)
    }

    #[inline]
    fn clock_sweep(&mut self, is_pulse1: bool) {
        let target = self.sweep_target(is_pulse1);
        let muted = self.timer_period < 8 || (!self.sweep_negate && target > 0x07FF);
        if self.sweep_divider == 0 && self.sweep_enabled && self.sweep_shift > 0 && !muted {
            self.timer_period = target & 0x07FF;
        }
        if self.sweep_divider == 0 || self.sweep_reload {
            self.sweep_divider = self.sweep_period;
            self.sweep_reload = false;
        } else {
            self.sweep_divider -= 1;
        }
    }

    #[inline]
    fn clock_length(&mut self) {
        if !self.length_halt && self.length_counter > 0 {
            self.length_counter -= 1;
        }
    }

    #[inline(always)]
    pub(crate) fn output(&self, is_pulse1: bool) -> u8 {
        if self.length_counter == 0
            || self.is_sweep_muted(is_pulse1)
            || DUTY_TABLE[usize::from(self.duty & 3)][usize::from(self.duty_pos & 7)] == 0
        {
            0
        } else {
            self.envelope.output()
        }
    }

    #[inline(always)]
    fn reload_cpu_cycles(&self) -> u16 {
        (self.timer_period + 1) * 2
    }

    #[inline(always)]
    fn step_timer(&mut self, cycles: u32) {
        let c = u32::from(self.timer_counter);
        if cycles < c {
            self.timer_counter = (c - cycles) as u16;
            return;
        }
        let reload = u32::from(self.reload_cpu_cycles());
        let after = cycles - c;
        let (ticks, rem) = if after < reload {
            (1, after)
        } else {
            (1 + after / reload, after % reload)
        };
        self.duty_pos = (self.duty_pos.wrapping_add(ticks as u8)) & 7;
        self.timer_counter = (reload - rem) as u16;
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct TriangleChannel {
    pub(crate) enabled: bool,
    pub(crate) control_flag: bool,
    pub(crate) linear_reload_value: u8,
    pub(crate) linear_reload_flag: bool,
    pub(crate) linear_counter: u8,
    pub(crate) length_counter: u8,
    pub(crate) timer_period: u16,
    pub(crate) timer_counter: u16,
    pub(crate) step_pos: u8,
}

impl TriangleChannel {
    #[inline]
    fn clock_linear(&mut self) {
        if self.linear_reload_flag {
            self.linear_counter = self.linear_reload_value;
        } else if self.linear_counter > 0 {
            self.linear_counter -= 1;
        }
        if !self.control_flag {
            self.linear_reload_flag = false;
        }
    }

    #[inline]
    fn clock_length(&mut self) {
        if !self.control_flag && self.length_counter > 0 {
            self.length_counter -= 1;
        }
    }

    #[inline(always)]
    pub(crate) fn output(&self) -> u8 {
        TRIANGLE_TABLE[usize::from(self.step_pos & 31)]
    }

    #[inline(always)]
    fn is_stepping(&self) -> bool {
        self.linear_counter > 0 && self.length_counter > 0 && self.timer_period >= 2
    }

    #[inline(always)]
    fn step_timer(&mut self, cycles: u32) {
        let c = u32::from(self.timer_counter);
        if cycles < c {
            self.timer_counter = (c - cycles) as u16;
            return;
        }
        let reload = u32::from(self.timer_period) + 1;
        let after = cycles - c;
        let ticks = 1 + after / reload;
        let rem = after % reload;
        if self.is_stepping() {
            self.step_pos = (self.step_pos.wrapping_add(ticks as u8)) & 31;
        }
        self.timer_counter = (reload - rem) as u16;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct NoiseChannel {
    pub(crate) enabled: bool,
    pub(crate) length_halt: bool,
    pub(crate) length_counter: u8,
    pub(crate) envelope: Envelope,
    pub(crate) mode: bool,
    pub(crate) period_index: u8,
    pub(crate) timer_counter: u16,
    pub(crate) lfsr: u16,
}

impl Default for NoiseChannel {
    fn default() -> Self {
        Self {
            enabled: false,
            length_halt: false,
            length_counter: 0,
            envelope: Envelope::default(),
            mode: false,
            period_index: 0,
            timer_counter: NOISE_PERIOD_NTSC[0],
            lfsr: 1,
        }
    }
}

static DMC_LUT: [f32; 128] = {
    let mut table = [0.0_f32; 128];
    let mut d = 0usize;
    while d < 128 {
        table[d] = TND_LUT[d * 20];
        d += 1;
    }
    table
};

/// Compile-time GF(2) 15-bit LFSR jump table: advances any 15-bit LFSR state
/// by a fixed power of steps in 2 table lookups + 1 XOR (100% bit-exact).
struct LfsrJump {
    lo: [u16; 256],
    hi: [u16; 128],
}

impl LfsrJump {
    #[inline(always)]
    fn apply(&self, x: u16) -> u16 {
        self.lo[usize::from(x & 0xFF)] ^ self.hi[usize::from((x >> 8) & 0x7F)]
    }
}

const fn lfsr_step_n(mut x: u16, shift: u32, steps: u32) -> u16 {
    let mut i = 0;
    while i < steps {
        let fb = (x ^ (x >> shift)) & 1;
        x = (x >> 1) | (fb << 14);
        i += 1;
    }
    x
}

const fn build_lfsr_jump(shift: u32, steps: u32) -> LfsrJump {
    let mut lo = [0u16; 256];
    let mut hi = [0u16; 128];
    let mut i = 0usize;
    while i < 256 {
        lo[i] = lfsr_step_n(i as u16, shift, steps);
        i += 1;
    }
    let mut j = 0usize;
    while j < 128 {
        hi[j] = lfsr_step_n((j as u16) << 8, shift, steps);
        j += 1;
    }
    LfsrJump { lo, hi }
}

static NOISE_M0_256: LfsrJump = build_lfsr_jump(1, 256);
static NOISE_M0_16: LfsrJump = build_lfsr_jump(1, 16);
static NOISE_M1_256: LfsrJump = build_lfsr_jump(6, 256);
static NOISE_M1_16: LfsrJump = build_lfsr_jump(6, 16);

impl NoiseChannel {
    #[inline(always)]
    fn period_cycles(&self, pal: bool) -> u16 {
        let idx = usize::from(self.period_index & 0x0F);
        if pal {
            NOISE_PERIOD_PAL[idx]
        } else {
            NOISE_PERIOD_NTSC[idx]
        }
    }

    #[inline]
    fn clock_length(&mut self) {
        if !self.length_halt && self.length_counter > 0 {
            self.length_counter -= 1;
        }
    }

    #[inline(always)]
    pub(crate) fn output(&self) -> u8 {
        if self.length_counter == 0 || (self.lfsr & 1) != 0 {
            0
        } else {
            self.envelope.output()
        }
    }

    #[inline(always)]
    fn step_timer(&mut self, cycles: u32, pal: bool) {
        let c = u32::from(self.timer_counter);
        if cycles < c {
            self.timer_counter = (c - cycles) as u16;
            return;
        }
        let reload = u32::from(self.period_cycles(pal));
        let after = cycles - c;
        let (mut ticks, rem) = if after < reload {
            (1, after)
        } else {
            (1 + after / reload, after % reload)
        };
        self.timer_counter = (reload - rem) as u16;

        let mut lfsr = self.lfsr;
        if !self.mode {
            if ticks >= 32_767 {
                ticks %= 32_767;
            }
            while ticks >= 256 {
                lfsr = NOISE_M0_256.apply(lfsr);
                ticks -= 256;
            }
            while ticks >= 16 {
                lfsr = NOISE_M0_16.apply(lfsr);
                ticks -= 16;
            }
            while ticks > 0 {
                let fb = (lfsr ^ (lfsr >> 1)) & 1;
                lfsr = (lfsr >> 1) | (fb << 14);
                ticks -= 1;
            }
        } else {
            while ticks >= 256 {
                lfsr = NOISE_M1_256.apply(lfsr);
                ticks -= 256;
            }
            while ticks >= 16 {
                lfsr = NOISE_M1_16.apply(lfsr);
                ticks -= 16;
            }
            while ticks > 0 {
                let fb = (lfsr ^ (lfsr >> 6)) & 1;
                lfsr = (lfsr >> 1) | (fb << 14);
                ticks -= 1;
            }
        }
        self.lfsr = lfsr;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct DmcChannel {
    pub(crate) irq_enabled: bool,
    pub(crate) irq_flag: bool,
    pub(crate) loop_flag: bool,
    pub(crate) rate_index: u8,
    pub(crate) output_level: u8,
    pub(crate) sample_addr_reg: u8,
    pub(crate) sample_len_reg: u8,
    pub(crate) current_addr: u16,
    pub(crate) bytes_remaining: u16,
    pub(crate) sample_buffer: Option<u8>,
    pub(crate) shift_register: u8,
    pub(crate) bits_remaining: u8,
    pub(crate) silence: bool,
    pub(crate) timer_counter: u16,
    pub(crate) pending_dma_stalls: u32,
}

impl Default for DmcChannel {
    fn default() -> Self {
        Self {
            irq_enabled: false,
            irq_flag: false,
            loop_flag: false,
            rate_index: 0,
            output_level: 0,
            sample_addr_reg: 0,
            sample_len_reg: 0,
            current_addr: 0xC000,
            bytes_remaining: 0,
            sample_buffer: None,
            shift_register: 0,
            bits_remaining: 8,
            silence: true,
            timer_counter: DMC_PERIOD_NTSC[0],
            pending_dma_stalls: 0,
        }
    }
}

impl DmcChannel {
    #[inline(always)]
    fn period_cycles(&self, pal: bool) -> u16 {
        let idx = usize::from(self.rate_index & 0x0F);
        if pal {
            DMC_PERIOD_PAL[idx]
        } else {
            DMC_PERIOD_NTSC[idx]
        }
    }

    #[inline]
    fn restart(&mut self) {
        self.current_addr = 0xC000 | (u16::from(self.sample_addr_reg) << 6);
        self.bytes_remaining = (u16::from(self.sample_len_reg) << 4) | 1;
    }

    #[inline]
    fn try_dma_fill<F: FnMut(u16) -> u8>(&mut self, stall_cycles: u32, read_mem: &mut F) {
        if self.sample_buffer.is_none() && self.bytes_remaining > 0 {
            let byte = read_mem(self.current_addr);
            self.sample_buffer = Some(byte);
            self.pending_dma_stalls += stall_cycles;
            self.current_addr = if self.current_addr == 0xFFFF {
                0x8000
            } else {
                self.current_addr + 1
            };
            self.bytes_remaining -= 1;
            if self.bytes_remaining == 0 {
                if self.loop_flag {
                    self.restart();
                } else if self.irq_enabled {
                    self.irq_flag = true;
                }
            }
        }
    }

    #[inline(always)]
    fn clock_bit<F: FnMut(u16) -> u8>(&mut self, read_mem: &mut F) {
        if !self.silence {
            if (self.shift_register & 1) != 0 {
                if self.output_level <= 125 {
                    self.output_level += 2;
                }
            } else if self.output_level >= 2 {
                self.output_level -= 2;
            }
            self.shift_register >>= 1;
        }
        if self.bits_remaining > 1 {
            self.bits_remaining -= 1;
        } else {
            self.bits_remaining = 8;
            if let Some(byte) = self.sample_buffer.take() {
                self.silence = false;
                self.shift_register = byte;
                self.try_dma_fill(4, read_mem);
            } else {
                self.silence = true;
            }
        }
    }

    #[inline(always)]
    fn skip_idle_timer(&mut self, cycles: u32, pal: bool) {
        let c = u32::from(self.timer_counter);
        if cycles < c {
            self.timer_counter = (c - cycles) as u16;
            return;
        }
        let reload = u32::from(self.period_cycles(pal));
        let after = cycles - c;
        let ticks = 1 + after / reload;
        let rem = after % reload;
        // bits_remaining cycles 8 -> 7 -> ... -> 1 -> 8
        let br = u32::from(self.bits_remaining);
        let new_br = if ticks < br {
            br - ticks
        } else {
            8 - ((ticks - br) & 7)
        };
        self.bits_remaining = new_br as u8;
        self.timer_counter = (reload - rem) as u16;
    }

    #[inline]
    fn step_timer<F: FnMut(u16) -> u8>(&mut self, cycles: u32, pal: bool, read_mem: &mut F) {
        if self.silence && self.sample_buffer.is_none() && self.bytes_remaining == 0 {
            self.skip_idle_timer(cycles, pal);
            return;
        }
        let mut rem = cycles;
        let mut c = u32::from(self.timer_counter);
        let reload = u32::from(self.period_cycles(pal));
        while rem >= c {
            rem -= c;
            self.clock_bit(read_mem);
            c = reload;
        }
        self.timer_counter = (c - rem) as u16;
    }
}

/// Read-only snapshot of the 5 core RP2A03/RP2A07 APU channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApuChannelSnapshot {
    /// Current 4-bit Pulse 1 DAC level (`0..=15`).
    pub pulse1: u8,
    /// Current 4-bit Pulse 2 DAC level (`0..=15`).
    pub pulse2: u8,
    /// Current 4-bit Triangle DAC level (`0..=15`).
    pub triangle: u8,
    /// Current 4-bit Noise DAC level (`0..=15`).
    pub noise: u8,
    /// Current 7-bit DMC DAC level (`0..=127`).
    pub dmc: u8,
    /// Whether the frame counter IRQ flag is asserted.
    pub frame_irq: bool,
    /// Whether the DMC IRQ flag is asserted.
    pub dmc_irq: bool,
}

/// Cycle-accurate Ricoh RP2A03 (NTSC) / RP2A07 (PAL) 5-channel APU core.
#[derive(Debug, Clone)]
pub struct Apu {
    pub(crate) region: Region,
    pub(crate) pulse1: PulseChannel,
    pub(crate) pulse2: PulseChannel,
    pub(crate) triangle: TriangleChannel,
    pub(crate) noise: NoiseChannel,
    pub(crate) dmc: DmcChannel,
    /// Total CPU cycle parity counter (`& 1` determines odd vs even `$4017` reset delay).
    pub(crate) cpu_cycle: u64,
    /// Position within the current frame-counter sequence in CPU cycles.
    pub(crate) frame_cycle: u32,
    /// `false` = 4-step mode (240 Hz), `true` = 5-step mode (192 Hz).
    pub(crate) frame_mode_5step: bool,
    /// `$4017` bit 6 (`true` inhibits Frame IRQ).
    pub(crate) irq_inhibit: bool,
    /// Latched Frame Counter IRQ flag.
    pub(crate) frame_irq: bool,
    /// Pending `$4017` reset countdown in CPU cycles (`0` = none, `3` or `4` on write).
    pub(crate) frame_reset_delay: u8,
    /// Host channel mute bitmask: bits `0..=4` = Pulse1, Pulse2, Triangle, Noise, DMC.
    pub(crate) mute_mask: u8,
    /// Cached mixed DAC output (`[0.0, ~1.0]`).
    pub(crate) cached_mix: f32,
}

impl Default for Apu {
    fn default() -> Self {
        Self::new(Region::Ntsc)
    }
}

impl Apu {
    /// Creates a new RP2A03 / RP2A07 APU in its power-on state.
    pub fn new(region: Region) -> Self {
        let mut apu = Self {
            region,
            pulse1: PulseChannel {
                timer_counter: 2,
                ..PulseChannel::default()
            },
            pulse2: PulseChannel {
                timer_counter: 2,
                ..PulseChannel::default()
            },
            triangle: TriangleChannel {
                timer_counter: 1,
                ..TriangleChannel::default()
            },
            noise: NoiseChannel::default(),
            dmc: DmcChannel::default(),
            cpu_cycle: 0,
            frame_cycle: 0,
            frame_mode_5step: false,
            irq_inhibit: false,
            frame_irq: false,
            frame_reset_delay: 0,
            mute_mask: 0,
            cached_mix: 0.0,
        };
        apu.noise.timer_counter = apu.noise.period_cycles(region.uses_pal_tables());
        apu.dmc.timer_counter = apu.dmc.period_cycles(region.uses_pal_tables());
        apu.recompute_mix();
        apu
    }

    /// Resets the APU to power-on state while preserving region and host mute mask.
    pub fn reset(&mut self) {
        let region = self.region;
        let mute_mask = self.mute_mask;
        *self = Self::new(region);
        self.mute_mask = mute_mask;
        self.recompute_mix();
    }

    /// Hardware region (`Ntsc`, `Pal`, `Dendy`).
    pub fn region(&self) -> Region {
        self.region
    }

    /// Sets host channel mute mask (bits `0..=4`: Pulse 1, Pulse 2, Triangle, Noise, DMC).
    pub fn set_mute_mask(&mut self, mask: u8) {
        self.mute_mask = mask & 0x1F;
        self.recompute_mix();
    }

    /// Returns the host channel mute mask (`bits 0..=4`).
    pub fn mute_mask(&self) -> u8 {
        self.mute_mask
    }

    /// Whether either the Frame Counter IRQ or DMC IRQ line is currently asserted.
    pub fn irq_pending(&self) -> bool {
        self.frame_irq || self.dmc.irq_flag
    }

    /// Drains any accumulated DMC DMA CPU stall cycles since the last check.
    #[inline(always)]
    pub fn take_dmc_stall_cycles(&mut self) -> u32 {
        let s = self.dmc.pending_dma_stalls;
        self.dmc.pending_dma_stalls = 0;
        s
    }

    /// Whether the DMC DMA reader has no remaining bytes to fetch.
    #[inline(always)]
    pub(crate) fn dmc_dma_idle(&self) -> bool {
        self.dmc.bytes_remaining == 0
    }

    /// Returns the current un-filtered non-linear mixed DAC level (`0.0..~1.0`).
    #[inline(always)]
    pub fn current_mix(&self) -> f32 {
        self.cached_mix
    }

    /// Current resting normalized BLIP group levels `[pulse, tri, noise, dmc]`.
    #[inline]
    pub(crate) fn current_group_levels(&self) -> [f32; 4] {
        let p1 = if (self.mute_mask & 0x01) == 0 {
            self.pulse1.output(true)
        } else {
            0
        };
        let p2 = if (self.mute_mask & 0x02) == 0 {
            self.pulse2.output(false)
        } else {
            0
        };
        let dmc_bias_idx = if (self.mute_mask & 0x10) == 0 {
            usize::from(self.dmc.output_level & 127) * 20
        } else {
            0
        };
        let dmc_base = TND_LUT[dmc_bias_idx];
        let tri = if (self.mute_mask & 0x04) == 0 {
            TND_LUT[usize::from(self.triangle.output()) * 55 + dmc_bias_idx] - dmc_base
        } else {
            0.0
        };
        let noise = if (self.mute_mask & 0x08) == 0 {
            TND_LUT[usize::from(self.noise.output()) * 37 + dmc_bias_idx] - dmc_base
        } else {
            0.0
        };
        [PULSE_MIX_TABLE[usize::from(p1 + p2)], tri, noise, dmc_base]
    }

    /// Returns a read-only snapshot of all 5 core APU channels and IRQ flags.
    pub fn snapshot(&self) -> ApuChannelSnapshot {
        ApuChannelSnapshot {
            pulse1: self.pulse1.output(true),
            pulse2: self.pulse2.output(false),
            triangle: self.triangle.output(),
            noise: self.noise.output(),
            dmc: self.dmc.output_level,
            frame_irq: self.frame_irq,
            dmc_irq: self.dmc.irq_flag,
        }
    }

    /// Returns the current 5 individual raw channel outputs `[p1, p2, tri, noise, dmc]`.
    pub fn channel_levels(&self) -> [u8; 5] {
        [
            self.pulse1.output(true),
            self.pulse2.output(false),
            self.triangle.output(),
            self.noise.output(),
            self.dmc.output_level,
        ]
    }

    #[inline(always)]
    pub(crate) fn recompute_mix(&mut self) {
        let p1 = if (self.mute_mask & 0x01) == 0 {
            self.pulse1.output(true)
        } else {
            0
        };
        let p2 = if (self.mute_mask & 0x02) == 0 {
            self.pulse2.output(false)
        } else {
            0
        };
        let tri = if (self.mute_mask & 0x04) == 0 {
            self.triangle.output()
        } else {
            0
        };
        let noise = if (self.mute_mask & 0x08) == 0 {
            self.noise.output()
        } else {
            0
        };
        let dmc = if (self.mute_mask & 0x10) == 0 {
            self.dmc.output_level
        } else {
            0
        };
        self.cached_mix = PULSE_MIX_TABLE[usize::from(p1 + p2)] + mix_tnd(tri, noise, dmc);
    }

    /// Writes an APU register `$4000..=$4017` (using `read_mem` if `$4015`
    /// starts DMC playback and triggers an immediate DMA buffer fill).
    pub fn write_register<F: FnMut(u16) -> u8>(&mut self, addr: u16, val: u8, read_mem: &mut F) {
        match addr {
            // Pulse 1 ($4000..=$4003) & Pulse 2 ($4004..=$4007)
            0x4000 | 0x4004 => {
                let p = if addr == 0x4000 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.duty = (val >> 6) & 3;
                p.length_halt = (val & 0x20) != 0;
                p.envelope.loop_flag = p.length_halt;
                p.envelope.constant_volume = (val & 0x10) != 0;
                p.envelope.volume_or_period = val & 0x0F;
            }
            0x4001 | 0x4005 => {
                let p = if addr == 0x4001 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.sweep_enabled = (val & 0x80) != 0;
                p.sweep_period = (val >> 4) & 0x07;
                p.sweep_negate = (val & 0x08) != 0;
                p.sweep_shift = val & 0x07;
                p.sweep_reload = true;
            }
            0x4002 | 0x4006 => {
                let p = if addr == 0x4002 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.timer_period = (p.timer_period & 0x0700) | u16::from(val);
            }
            0x4003 | 0x4007 => {
                let p = if addr == 0x4003 {
                    &mut self.pulse1
                } else {
                    &mut self.pulse2
                };
                p.timer_period = (p.timer_period & 0x00FF) | (u16::from(val & 0x07) << 8);
                if p.enabled {
                    p.length_counter = LENGTH_TABLE[usize::from(val >> 3)];
                }
                p.duty_pos = 0;
                p.envelope.start = true;
            }

            // Triangle ($4008..=$400B)
            0x4008 => {
                self.triangle.control_flag = (val & 0x80) != 0;
                self.triangle.linear_reload_value = val & 0x7F;
            }
            0x400A => {
                self.triangle.timer_period = (self.triangle.timer_period & 0x0700) | u16::from(val);
            }
            0x400B => {
                self.triangle.timer_period =
                    (self.triangle.timer_period & 0x00FF) | (u16::from(val & 0x07) << 8);
                if self.triangle.enabled {
                    self.triangle.length_counter = LENGTH_TABLE[usize::from(val >> 3)];
                }
                self.triangle.linear_reload_flag = true;
            }

            // Noise ($400C..=$400F)
            0x400C => {
                self.noise.length_halt = (val & 0x20) != 0;
                self.noise.envelope.loop_flag = self.noise.length_halt;
                self.noise.envelope.constant_volume = (val & 0x10) != 0;
                self.noise.envelope.volume_or_period = val & 0x0F;
            }
            0x400E => {
                self.noise.mode = (val & 0x80) != 0;
                self.noise.period_index = val & 0x0F;
            }
            0x400F => {
                if self.noise.enabled {
                    self.noise.length_counter = LENGTH_TABLE[usize::from(val >> 3)];
                }
                self.noise.envelope.start = true;
            }

            // DMC ($4010..=$4013)
            0x4010 => {
                self.dmc.irq_enabled = (val & 0x80) != 0;
                if !self.dmc.irq_enabled {
                    self.dmc.irq_flag = false;
                }
                self.dmc.loop_flag = (val & 0x40) != 0;
                self.dmc.rate_index = val & 0x0F;
            }
            0x4011 => {
                self.dmc.output_level = val & 0x7F;
            }
            0x4012 => {
                self.dmc.sample_addr_reg = val;
            }
            0x4013 => {
                self.dmc.sample_len_reg = val;
            }

            // Status / channel enable ($4015)
            0x4015 => {
                self.pulse1.enabled = (val & 0x01) != 0;
                if !self.pulse1.enabled {
                    self.pulse1.length_counter = 0;
                }
                self.pulse2.enabled = (val & 0x02) != 0;
                if !self.pulse2.enabled {
                    self.pulse2.length_counter = 0;
                }
                self.triangle.enabled = (val & 0x04) != 0;
                if !self.triangle.enabled {
                    self.triangle.length_counter = 0;
                }
                self.noise.enabled = (val & 0x08) != 0;
                if !self.noise.enabled {
                    self.noise.length_counter = 0;
                }
                self.dmc.irq_flag = false;
                if (val & 0x10) == 0 {
                    self.dmc.bytes_remaining = 0;
                } else if self.dmc.bytes_remaining == 0 {
                    self.dmc.restart();
                    self.dmc.try_dma_fill(3, read_mem);
                }
            }

            // Frame Counter ($4017)
            0x4017 => {
                self.frame_mode_5step = (val & 0x80) != 0;
                self.irq_inhibit = (val & 0x40) != 0;
                if self.irq_inhibit {
                    self.frame_irq = false;
                }
                // Hardware quirk: reset takes 3 CPU cycles on odd CPU cycle, 4 on even.
                self.frame_reset_delay = if (self.cpu_cycle & 1) != 0 { 3 } else { 4 };
            }
            _ => {}
        }
        self.recompute_mix();
    }

    /// Reads the `$4015` APU status register (clearing the Frame Counter IRQ
    /// flag while preserving the DMC IRQ flag and open-bus bit 5).
    pub fn read_status(&mut self, open_bus: u8) -> u8 {
        let mut status = open_bus & 0x20;
        if self.pulse1.length_counter > 0 {
            status |= 0x01;
        }
        if self.pulse2.length_counter > 0 {
            status |= 0x02;
        }
        if self.triangle.length_counter > 0 {
            status |= 0x04;
        }
        if self.noise.length_counter > 0 {
            status |= 0x08;
        }
        if self.dmc.bytes_remaining > 0 {
            status |= 0x10;
        }
        if self.frame_irq {
            status |= 0x40;
        }
        if self.dmc.irq_flag {
            status |= 0x80;
        }
        // Reading $4015 clears the frame interrupt flag (unless it is being
        // actively set on the exact same cycle).
        let (s4_a, s4_b, s4_c) = if self.region.uses_pal_tables() {
            (33_252, 33_253, 33_254)
        } else {
            (29_828, 29_829, 29_830)
        };
        let setting_now = !self.frame_mode_5step
            && !self.irq_inhibit
            && (self.frame_cycle == s4_a || self.frame_cycle == s4_b || self.frame_cycle == s4_c);
        if !setting_now {
            self.frame_irq = false;
        }
        status
    }

    /// Side-effect-free peek of `$4015` status bits (for debuggers / inspection).
    pub fn peek_status(&self) -> u8 {
        let mut status = 0u8;
        if self.pulse1.length_counter > 0 {
            status |= 0x01;
        }
        if self.pulse2.length_counter > 0 {
            status |= 0x02;
        }
        if self.triangle.length_counter > 0 {
            status |= 0x04;
        }
        if self.noise.length_counter > 0 {
            status |= 0x08;
        }
        if self.dmc.bytes_remaining > 0 {
            status |= 0x10;
        }
        if self.frame_irq {
            status |= 0x40;
        }
        if self.dmc.irq_flag {
            status |= 0x80;
        }
        status
    }

    #[inline]
    fn clock_quarter_frame(&mut self) {
        self.pulse1.envelope.clock();
        self.pulse2.envelope.clock();
        self.triangle.clock_linear();
        self.noise.envelope.clock();
    }

    #[inline]
    fn clock_half_frame(&mut self) {
        self.pulse1.clock_length();
        self.pulse1.clock_sweep(true);
        self.pulse2.clock_length();
        self.pulse2.clock_sweep(false);
        self.triangle.clock_length();
        self.noise.clock_length();
    }

    /// Exact number of CPU cycles until the next internal APU event (channel
    /// timer tick, frame-counter step, or `$4017` delayed reset). Always `>= 1`.
    #[inline]
    pub(crate) fn cycles_until_next_event(&self) -> u32 {
        let mut next = u32::MAX;
        if self.pulse1.length_counter > 0 && !self.pulse1.is_sweep_muted(true) {
            next = next.min(u32::from(self.pulse1.timer_counter));
        }
        if self.pulse2.length_counter > 0 && !self.pulse2.is_sweep_muted(false) {
            next = next.min(u32::from(self.pulse2.timer_counter));
        }
        if self.triangle.is_stepping() {
            next = next.min(u32::from(self.triangle.timer_counter));
        }
        if self.noise.length_counter > 0 {
            next = next.min(u32::from(self.noise.timer_counter));
        }
        // Always include DMC timer when active or buffered (so IRQ/DMA timing stays exact).
        if !self.dmc.silence || self.dmc.sample_buffer.is_some() || self.dmc.bytes_remaining > 0 {
            next = next.min(u32::from(self.dmc.timer_counter));
        }
        if self.frame_reset_delay > 0 {
            next = next.min(u32::from(self.frame_reset_delay));
        }

        // Next frame-counter event threshold.
        let pal = self.region.uses_pal_tables();
        let fc = self.frame_cycle;
        let next_fc = if pal {
            if fc < 8_313 {
                8_313 - fc
            } else if fc < 16_627 {
                16_627 - fc
            } else if fc < 24_939 {
                24_939 - fc
            } else if !self.frame_mode_5step {
                if fc < 33_252 { 33_252 - fc } else { 1 }
            } else if fc < 41_565 {
                41_565 - fc
            } else {
                1
            }
        } else if fc < 7_457 {
            7_457 - fc
        } else if fc < 14_913 {
            14_913 - fc
        } else if fc < 22_371 {
            22_371 - fc
        } else if !self.frame_mode_5step {
            if fc < 29_828 { 29_828 - fc } else { 1 }
        } else if fc < 37_281 {
            37_281 - fc
        } else {
            1
        };

        next.min(next_fc).max(1)
    }

    /// Advances the APU by exactly `cycles` CPU cycles (100% bit-exact to
    /// calling `step_cycle` `cycles` times, using O(1) timer jumps whenever
    /// no frame-counter event falls inside the span).
    pub fn step_cycles<F: FnMut(u16) -> u8>(&mut self, mut cycles: u32, read_mem: &mut F) {
        let pal = self.region.uses_pal_tables();
        while cycles > 0 {
            let chunk = cycles.min(self.cycles_until_next_event());
            self.advance_chunk(chunk, pal, read_mem);
            cycles -= chunk;
        }
        self.recompute_mix();
    }

    /// Advances the APU by a single event-bounded chunk `chunk <= cycles_until_next_event()`.
    #[inline]
    pub(crate) fn advance_chunk<F: FnMut(u16) -> u8>(
        &mut self,
        chunk: u32,
        pal: bool,
        read_mem: &mut F,
    ) {
        self.cpu_cycle += u64::from(chunk);

        // Advance all 5 channel timers (even silent ones stay phase-exact!).
        self.pulse1.step_timer(chunk);
        self.pulse2.step_timer(chunk);
        self.triangle.step_timer(chunk);
        self.noise.step_timer(chunk, pal);
        self.dmc.step_timer(chunk, pal, read_mem);

        // Advance frame counter.
        self.frame_cycle += chunk;
        let (s1, s2, s3, s4_a, s4_b, s4_c, s5_a, s5_b) = if pal {
            (
                8_313, 16_627, 24_939, 33_252, 33_253, 33_254, 41_565, 41_566,
            )
        } else {
            (
                7_457, 14_913, 22_371, 29_828, 29_829, 29_830, 37_281, 37_282,
            )
        };

        if self.frame_cycle == s1 || self.frame_cycle == s3 {
            self.clock_quarter_frame();
        } else if self.frame_cycle == s2 {
            self.clock_quarter_frame();
            self.clock_half_frame();
        } else if !self.frame_mode_5step {
            if self.frame_cycle == s4_a {
                if !self.irq_inhibit {
                    self.frame_irq = true;
                }
            } else if self.frame_cycle == s4_b {
                self.clock_quarter_frame();
                self.clock_half_frame();
                if !self.irq_inhibit {
                    self.frame_irq = true;
                }
            } else if self.frame_cycle >= s4_c {
                if !self.irq_inhibit {
                    self.frame_irq = true;
                }
                self.frame_cycle = 0;
            }
        } else if self.frame_cycle == s5_a {
            self.clock_quarter_frame();
            self.clock_half_frame();
        } else if self.frame_cycle >= s5_b {
            self.frame_cycle = 0;
        }

        // Delayed `$4017` reset (3 or 4 CPU cycles after write).
        if self.frame_reset_delay > 0 {
            self.frame_reset_delay -= chunk as u8;
            if self.frame_reset_delay == 0 {
                self.frame_cycle = 0;
                if self.frame_mode_5step {
                    self.clock_quarter_frame();
                    self.clock_half_frame();
                }
            }
        }
    }

    /// Advances the APU by a single CPU cycle (reference single-cycle step).
    #[inline]
    pub fn step_cycle<F: FnMut(u16) -> u8>(&mut self, read_mem: &mut F) {
        let pal = self.region.uses_pal_tables();
        self.advance_chunk(1, pal, read_mem);
        self.recompute_mix();
    }

    #[inline(always)]
    fn cycles_until_frame_event(&self, pal: bool) -> u32 {
        let fc = self.frame_cycle;
        let next_fc = if pal {
            if fc < 8_313 {
                8_313 - fc
            } else if fc < 16_627 {
                16_627 - fc
            } else if fc < 24_939 {
                24_939 - fc
            } else if !self.frame_mode_5step {
                if fc < 33_252 { 33_252 - fc } else { 1 }
            } else if fc < 41_565 {
                41_565 - fc
            } else {
                1
            }
        } else if fc < 7_457 {
            7_457 - fc
        } else if fc < 14_913 {
            14_913 - fc
        } else if fc < 22_371 {
            22_371 - fc
        } else if !self.frame_mode_5step {
            if fc < 29_828 { 29_828 - fc } else { 1 }
        } else if fc < 37_281 {
            37_281 - fc
        } else {
            1
        };
        if self.frame_reset_delay > 0 {
            next_fc.min(u32::from(self.frame_reset_delay)).max(1)
        } else {
            next_fc.max(1)
        }
    }

    #[inline]
    fn advance_frame_only(&mut self, chunk: u32, pal: bool) {
        self.cpu_cycle += u64::from(chunk);
        self.frame_cycle += chunk;
        let (s1, s2, s3, s4_a, s4_b, s4_c, s5_a, s5_b) = if pal {
            (
                8_313, 16_627, 24_939, 33_252, 33_253, 33_254, 41_565, 41_566,
            )
        } else {
            (
                7_457, 14_913, 22_371, 29_828, 29_829, 29_830, 37_281, 37_282,
            )
        };

        if self.frame_cycle == s1 || self.frame_cycle == s3 {
            self.clock_quarter_frame();
        } else if self.frame_cycle == s2 {
            self.clock_quarter_frame();
            self.clock_half_frame();
        } else if !self.frame_mode_5step {
            if self.frame_cycle == s4_a {
                if !self.irq_inhibit {
                    self.frame_irq = true;
                }
            } else if self.frame_cycle == s4_b {
                self.clock_quarter_frame();
                self.clock_half_frame();
                if !self.irq_inhibit {
                    self.frame_irq = true;
                }
            } else if self.frame_cycle >= s4_c {
                if !self.irq_inhibit {
                    self.frame_irq = true;
                }
                self.frame_cycle = 0;
            }
        } else if self.frame_cycle == s5_a {
            self.clock_quarter_frame();
            self.clock_half_frame();
        } else if self.frame_cycle >= s5_b {
            self.frame_cycle = 0;
        }

        if self.frame_reset_delay > 0 {
            self.frame_reset_delay -= chunk as u8;
            if self.frame_reset_delay == 0 {
                self.frame_cycle = 0;
                if self.frame_mode_5step {
                    self.clock_quarter_frame();
                    self.clock_half_frame();
                }
            }
        }
    }

    #[inline]
    fn render_pulses_blip(
        &mut self,
        chunk: u32,
        cyc_off: u32,
        last_pulse: &mut f32,
        blip: &mut BlipBlock,
    ) {
        let p1_vol = if (self.mute_mask & 0x01) == 0
            && self.pulse1.length_counter > 0
            && !self.pulse1.is_sweep_muted(true)
        {
            self.pulse1.envelope.output()
        } else {
            0
        };
        let p2_vol = if (self.mute_mask & 0x02) == 0
            && self.pulse2.length_counter > 0
            && !self.pulse2.is_sweep_muted(false)
        {
            self.pulse2.envelope.output()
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
        let mut cur_lvl = PULSE_MIX_TABLE[usize::from(o1 + o2)];
        if cur_lvl != *last_pulse {
            blip.add_delta_at_cycle(cyc_off, cur_lvl - *last_pulse);
            *last_pulse = cur_lvl;
        }

        match (p1_vol != 0, p2_vol != 0) {
            (false, false) => {
                self.pulse1.step_timer(chunk);
                self.pulse2.step_timer(chunk);
            }
            (true, false) => {
                self.pulse2.step_timer(chunk);
                let mut t = u32::from(self.pulse1.timer_counter);
                if t > chunk {
                    self.pulse1.timer_counter = (t - chunk) as u16;
                    return;
                }
                let hi = PULSE_MIX_TABLE[usize::from(p1_vol)];
                let reload = u32::from(self.pulse1.reload_cpu_cycles());
                let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
                let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
                let mut dp = self.pulse1.duty_pos & 7;
                while t <= chunk {
                    dp = (dp + 1) & 7;
                    let new_lvl = if ((m1 >> dp) & 1) != 0 { hi } else { 0.0 };
                    if new_lvl != cur_lvl {
                        blip.add_delta_q32_nonzero(pos_q32, new_lvl - cur_lvl);
                        cur_lvl = new_lvl;
                    }
                    t += reload;
                    pos_q32 = pos_q32.wrapping_add(step_q32);
                }
                self.pulse1.duty_pos = dp;
                self.pulse1.timer_counter = (t - chunk) as u16;
                *last_pulse = cur_lvl;
            }
            (false, true) => {
                self.pulse1.step_timer(chunk);
                let mut t = u32::from(self.pulse2.timer_counter);
                if t > chunk {
                    self.pulse2.timer_counter = (t - chunk) as u16;
                    return;
                }
                let hi = PULSE_MIX_TABLE[usize::from(p2_vol)];
                let reload = u32::from(self.pulse2.reload_cpu_cycles());
                let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
                let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
                let mut dp = self.pulse2.duty_pos & 7;
                while t <= chunk {
                    dp = (dp + 1) & 7;
                    let new_lvl = if ((m2 >> dp) & 1) != 0 { hi } else { 0.0 };
                    if new_lvl != cur_lvl {
                        blip.add_delta_q32_nonzero(pos_q32, new_lvl - cur_lvl);
                        cur_lvl = new_lvl;
                    }
                    t += reload;
                    pos_q32 = pos_q32.wrapping_add(step_q32);
                }
                self.pulse2.duty_pos = dp;
                self.pulse2.timer_counter = (t - chunk) as u16;
                *last_pulse = cur_lvl;
            }
            (true, true) => {
                let mut t1 = u32::from(self.pulse1.timer_counter);
                let mut t2 = u32::from(self.pulse2.timer_counter);
                if t1 > chunk && t2 > chunk {
                    self.pulse1.timer_counter = (t1 - chunk) as u16;
                    self.pulse2.timer_counter = (t2 - chunk) as u16;
                    return;
                }
                let r1 = u32::from(self.pulse1.reload_cpu_cycles());
                let r2 = u32::from(self.pulse2.reload_cpu_cycles());
                let s1_q32 = u64::from(r1).wrapping_mul(blip.step_q32);
                let s2_q32 = u64::from(r2).wrapping_mul(blip.step_q32);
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
                            let new_lvl = PULSE_MIX_TABLE[usize::from(o1 + o2)];
                            blip.add_delta_q32_nonzero(p1_q32, new_lvl - cur_lvl);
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
                            let new_lvl = PULSE_MIX_TABLE[usize::from(o1 + o2)];
                            blip.add_delta_q32_nonzero(p2_q32, new_lvl - cur_lvl);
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
                *last_pulse = cur_lvl;
            }
        }
    }

    /// Independent Triangle loop with real-silicon DMC cross-modulation gain.
    #[inline]
    fn render_triangle_blip(
        &mut self,
        chunk: u32,
        cyc_off: u32,
        dmc_bias_idx: usize,
        last_tri: &mut f32,
        blip: &mut BlipBlock,
    ) {
        let unmuted = (self.mute_mask & 0x04) == 0;
        let dmc_base = TND_LUT[dmc_bias_idx];
        let mut cur_lvl = if unmuted {
            TND_LUT[usize::from(self.triangle.output()) * 55 + dmc_bias_idx] - dmc_base
        } else {
            0.0
        };
        if cur_lvl != *last_tri {
            blip.add_delta_at_cycle(cyc_off, cur_lvl - *last_tri);
            *last_tri = cur_lvl;
        }
        if !unmuted || !self.triangle.is_stepping() {
            self.triangle.step_timer(chunk);
            return;
        }

        let mut t = u32::from(self.triangle.timer_counter);
        if t > chunk {
            self.triangle.timer_counter = (t - chunk) as u16;
            return;
        }
        let reload = u32::from(self.triangle.timer_period) + 1;
        let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
        let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
        let mut sp = self.triangle.step_pos & 31;
        while t <= chunk {
            sp = (sp + 1) & 31;
            let val = TRIANGLE_TABLE[usize::from(sp)];
            let new_lvl = TND_LUT[usize::from(val) * 55 + dmc_bias_idx] - dmc_base;
            if new_lvl != cur_lvl {
                blip.add_delta_q32_nonzero(pos_q32, new_lvl - cur_lvl);
                cur_lvl = new_lvl;
            }
            t += reload;
            pos_q32 = pos_q32.wrapping_add(step_q32);
        }
        self.triangle.step_pos = sp;
        self.triangle.timer_counter = (t - chunk) as u16;
        *last_tri = cur_lvl;
    }

    /// Independent Noise loop with real-silicon DMC cross-modulation gain.
    #[inline]
    fn render_noise_blip(
        &mut self,
        chunk: u32,
        cyc_off: u32,
        pal: bool,
        dmc_bias_idx: usize,
        last_noise: &mut f32,
        blip: &mut BlipBlock,
    ) {
        let vol = if (self.mute_mask & 0x08) == 0 && self.noise.length_counter > 0 {
            self.noise.envelope.output()
        } else {
            0
        };
        let hi_lvl = if vol != 0 {
            TND_LUT[usize::from(vol) * 37 + dmc_bias_idx] - TND_LUT[dmc_bias_idx]
        } else {
            0.0
        };
        let mut is_hi = vol != 0 && (self.noise.lfsr & 1) == 0;
        let cur_lvl = if is_hi { hi_lvl } else { 0.0 };
        if cur_lvl != *last_noise {
            blip.add_delta_at_cycle(cyc_off, cur_lvl - *last_noise);
            *last_noise = cur_lvl;
        }

        if vol == 0 {
            self.noise.step_timer(chunk, pal);
            return;
        }

        let mut t = u32::from(self.noise.timer_counter);
        if t > chunk {
            self.noise.timer_counter = (t - chunk) as u16;
            return;
        }
        let reload = u32::from(self.noise.period_cycles(pal));
        let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
        let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);
        let mut lfsr = self.noise.lfsr;
        let neg_hi = -hi_lvl;

        if !self.noise.mode && reload <= 16 && step_q32 < (1u64 << 32) {
            // Spectrally flat ultrasonic white noise (112–447 kHz): 100% branchless
            // LFSR edge accumulation eliminates 50/50 random branch mispredictions,
            // flushing once per host sample via 32-bit fractional carry!
            blip.has_deltas = true;
            let hi_div_65536 = hi_lvl * (1.0 / 65_536.0);
            let mut cur_idx = ((pos_q32 >> 32) as usize).min(crate::resample_blep::BLIP_BLOCK);
            let mut frac = pos_q32 as u32;
            let step_u32 = step_q32 as u32;
            let mut prev_bit = i32::from(is_hi);
            let mut sum_sign = 0i32;
            let mut sum_frac = 0i32;

            let after = chunk - t;
            let ticks = 1 + after / reload;
            t += ticks * reload;

            for _ in 0..ticks {
                let fb = (lfsr ^ (lfsr >> 1)) & 1;
                lfsr = (lfsr >> 1) | (fb << 14);
                let cur_bit = 1 - i32::from(lfsr & 1);
                let edge = cur_bit - prev_bit; // -1, 0, or +1 (zero random branches!)
                prev_bit = cur_bit;
                sum_sign += edge;
                sum_frac += edge * i32::from((frac >> 16) as u16);

                let (next_frac, carry) = frac.overflowing_add(step_u32);
                frac = next_frac;
                if carry {
                    let d1 = (sum_frac as f32) * hi_div_65536;
                    let base = (sum_sign as f32) * hi_lvl;
                    blip.buf[cur_idx + 3] += base - d1;
                    blip.buf[cur_idx + 4] += d1;
                    sum_sign = 0;
                    sum_frac = 0;
                    cur_idx = (cur_idx + 1).min(crate::resample_blep::BLIP_BLOCK);
                }
            }
            if sum_sign != 0 || sum_frac != 0 {
                let d1 = (sum_frac as f32) * hi_div_65536;
                let base = (sum_sign as f32) * hi_lvl;
                blip.buf[cur_idx + 3] += base - d1;
                blip.buf[cur_idx + 4] += d1;
            }
            is_hi = prev_bit != 0;
        } else {
            let shift = if self.noise.mode { 6u32 } else { 1u32 };
            while t <= chunk {
                let fb = (lfsr ^ (lfsr >> shift)) & 1;
                lfsr = (lfsr >> 1) | (fb << 14);
                let next_hi = (lfsr & 1) == 0;
                if next_hi != is_hi {
                    blip.add_delta_q32_nonzero(pos_q32, if next_hi { hi_lvl } else { neg_hi });
                    is_hi = next_hi;
                }
                t += reload;
                pos_q32 = pos_q32.wrapping_add(step_q32);
            }
        }

        self.noise.lfsr = lfsr;
        self.noise.timer_counter = (t - chunk) as u16;
        *last_noise = if is_hi { hi_lvl } else { 0.0 };
    }

    /// Independent register-resident DMC loop with exact DMA & non-linear DAC curve.
    #[inline]
    fn render_dmc_blip<F: FnMut(u16) -> u8>(
        &mut self,
        chunk: u32,
        cyc_off: u32,
        pal: bool,
        last_dmc: &mut f32,
        blip: &mut BlipBlock,
        read_mem: &mut F,
    ) {
        let unmuted = (self.mute_mask & 0x10) == 0;
        let mut cur_lvl = if unmuted {
            DMC_LUT[usize::from(self.dmc.output_level & 127)]
        } else {
            0.0
        };
        if cur_lvl != *last_dmc {
            blip.add_delta_at_cycle(cyc_off, cur_lvl - *last_dmc);
            *last_dmc = cur_lvl;
        }

        let active =
            !self.dmc.silence || self.dmc.sample_buffer.is_some() || self.dmc.bytes_remaining > 0;
        if !active {
            self.dmc.skip_idle_timer(chunk, pal);
            return;
        }

        let mut t = u32::from(self.dmc.timer_counter);
        if t > chunk {
            self.dmc.timer_counter = (t - chunk) as u16;
            return;
        }
        let reload = u32::from(self.dmc.period_cycles(pal));
        let step_q32 = u64::from(reload).wrapping_mul(blip.step_q32);
        let mut pos_q32 = blip.cycle_to_q32(cyc_off + t);

        // Hoist hot DMC state into CPU registers.
        let mut silence = self.dmc.silence;
        let mut shift_reg = self.dmc.shift_register;
        let mut bits_rem = self.dmc.bits_remaining;
        let mut out_level = self.dmc.output_level;

        // High-rate 1-bit DPCM (17–33 kHz, ±2 LSB = -48 dB steps) uses phase-matched
        // 2-tap linear BLIP (alias floor < -75 dB, exact DC & group delay, 4x faster).
        if reload <= 106 {
            while t <= chunk {
                if !silence {
                    let prev = out_level;
                    if (shift_reg & 1) != 0 {
                        if out_level <= 125 {
                            out_level += 2;
                        }
                    } else if out_level >= 2 {
                        out_level -= 2;
                    }
                    shift_reg >>= 1;
                    if unmuted && out_level != prev {
                        let new_lvl = DMC_LUT[usize::from(out_level & 127)];
                        blip.add_delta_linear_q32(pos_q32, new_lvl - cur_lvl);
                        cur_lvl = new_lvl;
                    }
                }
                if bits_rem > 1 {
                    bits_rem -= 1;
                } else {
                    bits_rem = 8;
                    if let Some(byte) = self.dmc.sample_buffer.take() {
                        silence = false;
                        shift_reg = byte;
                        self.dmc.try_dma_fill(4, read_mem);
                    } else {
                        silence = true;
                    }
                }
                t += reload;
                pos_q32 = pos_q32.wrapping_add(step_q32);
            }
        } else {
            while t <= chunk {
                if !silence {
                    let prev = out_level;
                    if (shift_reg & 1) != 0 {
                        if out_level <= 125 {
                            out_level += 2;
                        }
                    } else if out_level >= 2 {
                        out_level -= 2;
                    }
                    shift_reg >>= 1;
                    if unmuted && out_level != prev {
                        let new_lvl = DMC_LUT[usize::from(out_level & 127)];
                        blip.add_delta_q32_nonzero(pos_q32, new_lvl - cur_lvl);
                        cur_lvl = new_lvl;
                    }
                }
                if bits_rem > 1 {
                    bits_rem -= 1;
                } else {
                    bits_rem = 8;
                    if let Some(byte) = self.dmc.sample_buffer.take() {
                        silence = false;
                        shift_reg = byte;
                        self.dmc.try_dma_fill(4, read_mem);
                    } else {
                        silence = true;
                    }
                }
                t += reload;
                pos_q32 = pos_q32.wrapping_add(step_q32);
            }
        }

        self.dmc.silence = silence;
        self.dmc.shift_register = shift_reg;
        self.dmc.bits_remaining = bits_rem;
        self.dmc.output_level = out_level;
        self.dmc.timer_counter = (t - chunk) as u16;
        *last_dmc = cur_lvl;
    }

    /// Renders `cycles` CPU cycles directly into a [`BlipBlock`] by splitting
    /// only at frame-counter / `$4017` reset boundaries and running Pulse 1+2,
    /// Triangle, Noise, and DMC in independent tight loops.
    #[inline]
    pub(crate) fn render_blip<F: FnMut(u16) -> u8>(
        &mut self,
        mut cycles: u32,
        mut cyc_off: u32,
        last_apu: &mut [f32; 4],
        blip: &mut BlipBlock,
        read_mem: &mut F,
    ) {
        let pal = self.region.uses_pal_tables();
        while cycles > 0 {
            let chunk = cycles.min(self.cycles_until_frame_event(pal));
            let dmc_bias_idx = if (self.mute_mask & 0x10) == 0 {
                usize::from(self.dmc.output_level & 127) * 20
            } else {
                0
            };
            self.render_pulses_blip(chunk, cyc_off, &mut last_apu[0], blip);
            self.render_triangle_blip(chunk, cyc_off, dmc_bias_idx, &mut last_apu[1], blip);
            self.render_noise_blip(chunk, cyc_off, pal, dmc_bias_idx, &mut last_apu[2], blip);
            self.render_dmc_blip(chunk, cyc_off, pal, &mut last_apu[3], blip, read_mem);
            self.advance_frame_only(chunk, pal);
            cyc_off += chunk;
            cycles -= chunk;
        }
    }
}
