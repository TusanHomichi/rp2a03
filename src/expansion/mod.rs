//! Clean-room Famicom cartridge expansion audio chips:
//! - Konami **VRC6** (2 variable-duty pulses + sawtooth)
//! - Konami **VRC7** (6-channel 2-operator OPLL FM synth)
//! - Nintendo **FDS** (64×6-bit wavetable + FM modulation)
//! - Nintendo **MMC5** (2 pulses + 8-bit PCM)
//! - Namco **163** (1–8 multiplexed wavetable channels)
//! - Sunsoft **5B** (YM2149 / AY-3-8910 3-channel PSG + envelope)

use crate::resample_blep::BlipBlock;

pub mod fds;
pub mod mmc5;
pub mod n163;
pub mod sunsoft5b;
pub mod vrc6;
pub mod vrc7;

pub use fds::FdsAudio;
pub use mmc5::Mmc5Audio;
pub use n163::N163Audio;
pub use sunsoft5b::Sunsoft5bAudio;
pub use vrc6::Vrc6Audio;
pub use vrc7::Vrc7Audio;

/// 6-bit Famicom expansion audio bitmask matching the `.nsf` header byte `$7B`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct ExpansionFlags(pub u8);

impl ExpansionFlags {
    /// No expansion chips enabled (standard NES / Famicom RP2A03/RP2A07 only).
    pub const NONE: Self = Self(0x00);
    /// Konami VRC6 (`$9000..=$B002`).
    pub const VRC6: Self = Self(0x01);
    /// Konami VRC7 (`$9010`, `$9030`).
    pub const VRC7: Self = Self(0x02);
    /// Nintendo Famicom Disk System (`$4040..=$4092`).
    pub const FDS: Self = Self(0x04);
    /// Nintendo MMC5 (`$5000..=$5015`).
    pub const MMC5: Self = Self(0x08);
    /// Namco 163 (`$4800`, `$F800`).
    pub const N163: Self = Self(0x10);
    /// Sunsoft 5B (`$C000`, `$E000`).
    pub const SUNSOFT_5B: Self = Self(0x20);

    /// Constructs flags from the raw 6-bit `.nsf` `$7B` byte.
    pub const fn from_bits(bits: u8) -> Self {
        Self(bits & 0x3F)
    }

    /// Raw 6-bit mask.
    pub const fn bits(self) -> u8 {
        self.0 & 0x3F
    }

    /// Whether no expansion chips are enabled.
    pub const fn is_empty(self) -> bool {
        (self.0 & 0x3F) == 0
    }

    /// Whether all bits in `other` are set.
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    /// Combines two flag sets.
    pub const fn union(self, other: Self) -> Self {
        Self((self.0 | other.0) & 0x3F)
    }
}

/// Container holding all 6 optional Famicom expansion audio synthesizers.
#[derive(Debug, Clone, Default)]
pub struct ExpansionSet {
    pub flags: ExpansionFlags,
    pub vrc6: Vrc6Audio,
    pub vrc7: Vrc7Audio,
    pub fds: FdsAudio,
    pub mmc5: Mmc5Audio,
    pub n163: N163Audio,
    pub sunsoft5b: Sunsoft5bAudio,
}

impl ExpansionSet {
    pub fn new(flags: ExpansionFlags) -> Self {
        Self {
            flags,
            ..Self::default()
        }
    }

    pub fn reset(&mut self) {
        self.vrc6.reset();
        self.vrc7.reset();
        self.fds.reset();
        self.mmc5.reset();
        self.n163.reset();
        self.sunsoft5b.reset();
    }

    /// Routes a CPU bus write to any enabled expansion chip claiming `addr`.
    /// Returns `true` if at least one expansion chip consumed the write.
    pub fn write_register(&mut self, addr: u16, val: u8) -> bool {
        let mut handled = false;
        let bits = self.flags.bits();
        if (bits & ExpansionFlags::VRC6.bits()) != 0 && self.vrc6.write_register(addr, val) {
            handled = true;
        }
        if (bits & ExpansionFlags::VRC7.bits()) != 0 && self.vrc7.write_register(addr, val) {
            handled = true;
        }
        if (bits & ExpansionFlags::FDS.bits()) != 0 && self.fds.write_register(addr, val) {
            handled = true;
        }
        if (bits & ExpansionFlags::MMC5.bits()) != 0 && self.mmc5.write_register(addr, val) {
            handled = true;
        }
        if (bits & ExpansionFlags::N163.bits()) != 0 && self.n163.write_register(addr, val) {
            handled = true;
        }
        if (bits & ExpansionFlags::SUNSOFT_5B.bits()) != 0
            && self.sunsoft5b.write_register(addr, val)
        {
            handled = true;
        }
        handled
    }

    /// Routes a CPU bus read to any enabled expansion chip owning `addr`
    /// (FDS `$4040..=$407F`/`$4090`/`$4092`, MMC5 `$5015`, N163 `$4800`).
    pub fn read_register(&mut self, addr: u16) -> Option<u8> {
        let bits = self.flags.bits();
        if (bits & ExpansionFlags::FDS.bits()) != 0
            && let Some(v) = self.fds.read_register(addr)
        {
            return Some(v);
        }
        if (bits & ExpansionFlags::MMC5.bits()) != 0
            && let Some(v) = self.mmc5.read_register(addr)
        {
            return Some(v);
        }
        if (bits & ExpansionFlags::N163.bits()) != 0
            && let Some(v) = self.n163.read_register(addr)
        {
            return Some(v);
        }
        None
    }

    /// Minimum CPU cycles until the next active expansion-chip transition.
    #[inline]
    pub fn cycles_until_next_event(&self) -> u32 {
        let bits = self.flags.bits();
        if bits == 0 {
            return u32::MAX;
        }
        let mut next = u32::MAX;
        if (bits & ExpansionFlags::VRC6.bits()) != 0 {
            next = next.min(self.vrc6.cycles_until_next_event());
        }
        if (bits & ExpansionFlags::VRC7.bits()) != 0 {
            next = next.min(self.vrc7.cycles_until_next_event());
        }
        if (bits & ExpansionFlags::FDS.bits()) != 0 {
            next = next.min(self.fds.cycles_until_next_event());
        }
        if (bits & ExpansionFlags::MMC5.bits()) != 0 {
            next = next.min(self.mmc5.cycles_until_next_event());
        }
        if (bits & ExpansionFlags::N163.bits()) != 0 {
            next = next.min(self.n163.cycles_until_next_event());
        }
        if (bits & ExpansionFlags::SUNSOFT_5B.bits()) != 0 {
            next = next.min(self.sunsoft5b.cycles_until_next_event());
        }
        next.max(1)
    }

    /// Advances all enabled expansion chips by `cycles` CPU cycles.
    #[inline]
    pub fn step_cycles(&mut self, cycles: u32) {
        let bits = self.flags.bits();
        if bits == 0 {
            return;
        }
        if (bits & ExpansionFlags::VRC6.bits()) != 0 {
            self.vrc6.step_cycles(cycles);
        }
        if (bits & ExpansionFlags::VRC7.bits()) != 0 {
            self.vrc7.step_cycles(cycles);
        }
        if (bits & ExpansionFlags::FDS.bits()) != 0 {
            self.fds.step_cycles(cycles);
        }
        if (bits & ExpansionFlags::MMC5.bits()) != 0 {
            self.mmc5.step_cycles(cycles);
        }
        if (bits & ExpansionFlags::N163.bits()) != 0 {
            self.n163.step_cycles(cycles);
        }
        if (bits & ExpansionFlags::SUNSOFT_5B.bits()) != 0 {
            self.sunsoft5b.step_cycles(cycles);
        }
    }

    /// Summed normalized output contribution from all enabled expansion chips.
    #[inline]
    pub fn output(&self) -> f32 {
        let bits = self.flags.bits();
        if bits == 0 {
            return 0.0;
        }
        let mut sum = 0.0_f32;
        if (bits & ExpansionFlags::VRC6.bits()) != 0 {
            sum += self.vrc6.output();
        }
        if (bits & ExpansionFlags::VRC7.bits()) != 0 {
            sum += self.vrc7.output();
        }
        if (bits & ExpansionFlags::FDS.bits()) != 0 {
            sum += self.fds.output();
        }
        if (bits & ExpansionFlags::MMC5.bits()) != 0 {
            sum += self.mmc5.output();
        }
        if (bits & ExpansionFlags::N163.bits()) != 0 {
            sum += self.n163.output();
        }
        if (bits & ExpansionFlags::SUNSOFT_5B.bits()) != 0 {
            sum += self.sunsoft5b.output();
        }
        sum
    }

    /// Renders all enabled expansion chips directly into a [`BlipBlock`] in
    /// independent per-chip loops (commutative additive mixing).
    #[inline]
    pub(crate) fn render_blip(
        &mut self,
        cycles: u32,
        cyc_off: u32,
        last_exp: &mut [f32; 6],
        blip: &mut BlipBlock,
    ) {
        let bits = self.flags.bits();
        if bits == 0 {
            return;
        }
        if (bits & ExpansionFlags::VRC6.bits()) != 0 {
            self.vrc6
                .render_blip(cycles, cyc_off, &mut last_exp[0], blip);
        }
        if (bits & ExpansionFlags::VRC7.bits()) != 0 {
            self.vrc7
                .render_blip(cycles, cyc_off, &mut last_exp[1], blip);
        }
        if (bits & ExpansionFlags::FDS.bits()) != 0 {
            self.fds
                .render_blip(cycles, cyc_off, &mut last_exp[2], blip);
        }
        if (bits & ExpansionFlags::MMC5.bits()) != 0 {
            self.mmc5
                .render_blip(cycles, cyc_off, &mut last_exp[3], blip);
        }
        if (bits & ExpansionFlags::N163.bits()) != 0 {
            self.n163
                .render_blip(cycles, cyc_off, &mut last_exp[4], blip);
        }
        if (bits & ExpansionFlags::SUNSOFT_5B.bits()) != 0 {
            self.sunsoft5b
                .render_blip(cycles, cyc_off, &mut last_exp[5], blip);
        }
    }
}
