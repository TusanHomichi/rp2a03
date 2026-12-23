//! Clean-room Ricoh RP2A03 / RP2A07 BCD-less MOS 6502 CPU core (`#![no_std]`).
//!
//! Implements all 151 official opcodes plus the common stable unofficial
//! opcodes used by commercial NES / Famicom `.nsf` drivers (`LAX`, `SAX`,
//! `DCP`, `ISB`, `SLO`, `RLA`, `SRE`, `RRA`, `ANC`, `ALR`, `ARR`, `AXS`,
//! `SBC #imm 0xEB`, and multi-byte `NOP`s), exact page-cross cycle penalties,
//! hardware `JMP ($xxFF)` page-wrap quirk, and disabled BCD decimal arithmetic
//! per real RP2A03 silicon.

/// Processor status flag bits (`NV-BDIZC`).
pub const FLAG_C: u8 = 0x01;
pub const FLAG_Z: u8 = 0x02;
pub const FLAG_I: u8 = 0x04;
pub const FLAG_D: u8 = 0x08;
pub const FLAG_B: u8 = 0x10;
pub const FLAG_U: u8 = 0x20;
pub const FLAG_V: u8 = 0x40;
pub const FLAG_N: u8 = 0x80;

/// Memory bus interface for [`Cpu6502`].
pub trait Bus6502 {
    fn read(&mut self, addr: u16) -> u8;
    fn write(&mut self, addr: u16, val: u8);

    /// Fast instruction/operand byte fetch from `pc` (defaults to [`Self::read`]).
    #[inline(always)]
    fn fetch_code(&mut self, pc: u16) -> u8 {
        self.read(pc)
    }

    /// Fast 16-bit little-endian operand fetch from `pc` (defaults to two
    /// [`Self::fetch_code`] calls).
    #[inline(always)]
    fn fetch_code_u16(&mut self, pc: u16) -> u16 {
        let lo = self.fetch_code(pc);
        let hi = self.fetch_code(pc.wrapping_add(1));
        u16::from_le_bytes([lo, hi])
    }

    /// Fast zero-page read from `$0000..=$00FF` (defaults to [`Self::read`]).
    #[inline(always)]
    fn read_zp(&mut self, zp: u8) -> u8 {
        self.read(u16::from(zp))
    }

    /// Fast zero-page write to `$0000..=$00FF` (defaults to [`Self::write`]).
    #[inline(always)]
    fn write_zp(&mut self, zp: u8, val: u8) {
        self.write(u16::from(zp), val);
    }

    /// Fast stack read from `$0100..=$01FF` (defaults to [`Self::read`]).
    #[inline(always)]
    fn read_stack(&mut self, sp: u8) -> u8 {
        self.read(0x0100 | u16::from(sp))
    }

    /// Fast stack write to `$0100..=$01FF` (defaults to [`Self::write`]).
    #[inline(always)]
    fn write_stack(&mut self, sp: u8, val: u8) {
        self.write(0x0100 | u16::from(sp), val);
    }

    /// Hook called after each instruction in [`Cpu6502::run_for_cycles`] with
    /// the instruction's base cycle count; returns total elapsed cycles
    /// (including any DMA stall cycles).
    #[inline(always)]
    fn on_cycles(&mut self, cycles: u32) -> u32 {
        cycles
    }
}

/// Clean-room RP2A03 BCD-less MOS 6502 CPU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cpu6502 {
    pub a: u8,
    pub x: u8,
    pub y: u8,
    pub sp: u8,
    pub pc: u16,
    pub p: u8,
    pub jammed: bool,
}

impl Default for Cpu6502 {
    fn default() -> Self {
        Self::new()
    }
}

impl Cpu6502 {
    pub const fn new() -> Self {
        Self {
            a: 0,
            x: 0,
            y: 0,
            sp: 0xFD,
            pc: 0x0000,
            p: FLAG_U | FLAG_I,
            jammed: false,
        }
    }

    pub fn reset<B: Bus6502>(&mut self, bus: &mut B) {
        self.a = 0;
        self.x = 0;
        self.y = 0;
        self.sp = 0xFD;
        self.p = FLAG_U | FLAG_I;
        self.jammed = false;
        let lo = bus.read(0xFFFC);
        let hi = bus.read(0xFFFD);
        self.pc = u16::from_le_bytes([lo, hi]);
    }

    /// Triggers a hardware IRQ if `I` flag is clear; returns 7 cycles if taken, else 0.
    pub fn irq<B: Bus6502>(&mut self, bus: &mut B) -> u32 {
        if (self.p & FLAG_I) != 0 || self.jammed {
            return 0;
        }
        let [lo, hi] = self.pc.to_le_bytes();
        bus.write_stack(self.sp, hi);
        self.sp = self.sp.wrapping_sub(1);
        bus.write_stack(self.sp, lo);
        self.sp = self.sp.wrapping_sub(1);
        bus.write_stack(self.sp, (self.p & !FLAG_B) | FLAG_U);
        self.sp = self.sp.wrapping_sub(1);
        self.p |= FLAG_I;
        let vlo = bus.read(0xFFFE);
        let vhi = bus.read(0xFFFF);
        self.pc = u16::from_le_bytes([vlo, vhi]);
        7
    }

    /// Runs instructions in a tight register-resident loop until the CPU jams
    /// (`KIL`) or at least `limit` cycles have elapsed, returning total cycles
    /// consumed (clamped to `limit`).
    pub fn run_for_cycles<B: Bus6502>(&mut self, bus: &mut B, limit: u32) -> u32 {
        let mut ran = 0u32;
        let mut local = FastCpu::from_cpu(*self);
        while !local.jammed && ran < limit {
            let base = local.step_one(bus);
            ran += bus.on_cycles(base);
        }
        *self = local.into_cpu();
        ran.min(limit)
    }

    /// Executes one 6502 instruction and returns its exact cycle count.
    #[inline]
    pub fn step<B: Bus6502>(&mut self, bus: &mut B) -> u32 {
        if self.jammed {
            return 2;
        }
        let mut local = FastCpu::from_cpu(*self);
        let cyc = local.step_one(bus);
        *self = local.into_cpu();
        cyc
    }
}

/// Internal register-resident CPU representation with lazy `N`/`Z` flag
/// encoding: `(nz & 0x180) != 0` iff `N`, and `(nz & 0xFF) == 0` iff `Z`.
#[derive(Clone, Copy)]
struct FastCpu {
    a: u8,
    x: u8,
    y: u8,
    sp: u8,
    pc: u16,
    p: u8,
    nz: u16,
    jammed: bool,
}

impl FastCpu {
    #[inline(always)]
    fn from_cpu(c: Cpu6502) -> Self {
        let nz = (u16::from(c.p & FLAG_N) << 1) | u16::from((c.p & FLAG_Z) == 0);
        Self {
            a: c.a,
            x: c.x,
            y: c.y,
            sp: c.sp,
            pc: c.pc,
            p: c.p & !(FLAG_N | FLAG_Z),
            nz,
            jammed: c.jammed,
        }
    }

    #[inline(always)]
    fn pack_p(&self) -> u8 {
        self.p
            | if (self.nz & 0x180) != 0 { FLAG_N } else { 0 }
            | if (self.nz & 0xFF) == 0 { FLAG_Z } else { 0 }
    }

    #[inline(always)]
    fn unpack_p(&mut self, p: u8) {
        self.p = p & !(FLAG_N | FLAG_Z);
        self.nz = (u16::from(p & FLAG_N) << 1) | u16::from((p & FLAG_Z) == 0);
    }

    #[inline(always)]
    fn into_cpu(self) -> Cpu6502 {
        Cpu6502 {
            a: self.a,
            x: self.x,
            y: self.y,
            sp: self.sp,
            pc: self.pc,
            p: self.pack_p(),
            jammed: self.jammed,
        }
    }

    #[inline(always)]
    fn set_nz(&mut self, val: u8) {
        self.nz = u16::from(val);
    }

    #[inline(always)]
    fn set_flag(&mut self, mask: u8, on: bool) {
        if on {
            self.p |= mask;
        } else {
            self.p &= !mask;
        }
    }

    #[inline(always)]
    fn fetch_u8<B: Bus6502>(&mut self, bus: &mut B) -> u8 {
        let v = bus.fetch_code(self.pc);
        self.pc = self.pc.wrapping_add(1);
        v
    }

    #[inline(always)]
    fn fetch_u16<B: Bus6502>(&mut self, bus: &mut B) -> u16 {
        let v = bus.fetch_code_u16(self.pc);
        self.pc = self.pc.wrapping_add(2);
        v
    }

    #[inline(always)]
    fn push<B: Bus6502>(&mut self, bus: &mut B, val: u8) {
        bus.write_stack(self.sp, val);
        self.sp = self.sp.wrapping_sub(1);
    }

    #[inline(always)]
    fn pop<B: Bus6502>(&mut self, bus: &mut B) -> u8 {
        self.sp = self.sp.wrapping_add(1);
        bus.read_stack(self.sp)
    }

    #[inline(always)]
    fn push_u16<B: Bus6502>(&mut self, bus: &mut B, val: u16) {
        let [lo, hi] = val.to_le_bytes();
        self.push(bus, hi);
        self.push(bus, lo);
    }

    #[inline(always)]
    fn pop_u16<B: Bus6502>(&mut self, bus: &mut B) -> u16 {
        let lo = self.pop(bus);
        let hi = self.pop(bus);
        u16::from_le_bytes([lo, hi])
    }

    #[inline(always)]
    fn read_zp_u16<B: Bus6502>(&self, bus: &mut B, zp: u8) -> u16 {
        let lo = bus.read_zp(zp);
        let hi = bus.read_zp(zp.wrapping_add(1));
        u16::from_le_bytes([lo, hi])
    }

    #[inline(always)]
    fn adc(&mut self, val: u8) {
        // RP2A03 omits BCD decimal mode: always binary addition.
        let carry = u16::from(self.p & FLAG_C);
        let sum = u16::from(self.a) + u16::from(val) + carry;
        let res = sum as u8;
        let overflow = ((self.a ^ res) & (val ^ res) & 0x80) != 0;
        self.set_flag(FLAG_C, sum > 0xFF);
        self.set_flag(FLAG_V, overflow);
        self.a = res;
        self.set_nz(res);
    }

    #[inline(always)]
    fn cmp(&mut self, lhs: u8, rhs: u8) {
        self.set_flag(FLAG_C, lhs >= rhs);
        self.set_nz(lhs.wrapping_sub(rhs));
    }

    #[inline(always)]
    fn branch<B: Bus6502>(&mut self, bus: &mut B, cond: bool) -> u32 {
        let rel = self.fetch_u8(bus) as i8;
        if cond {
            let old = self.pc;
            self.pc = self.pc.wrapping_add(rel as i16 as u16);
            if (old & 0xFF00) != (self.pc & 0xFF00) {
                4
            } else {
                3
            }
        } else {
            2
        }
    }

    #[inline(always)]
    fn addr_abs_x<B: Bus6502>(&mut self, bus: &mut B) -> (u16, bool) {
        let base = self.fetch_u16(bus);
        let addr = base.wrapping_add(u16::from(self.x));
        (addr, (base & 0xFF00) != (addr & 0xFF00))
    }

    #[inline(always)]
    fn addr_abs_y<B: Bus6502>(&mut self, bus: &mut B) -> (u16, bool) {
        let base = self.fetch_u16(bus);
        let addr = base.wrapping_add(u16::from(self.y));
        (addr, (base & 0xFF00) != (addr & 0xFF00))
    }

    #[inline(always)]
    fn addr_ind_x<B: Bus6502>(&mut self, bus: &mut B) -> u16 {
        let zp = self.fetch_u8(bus).wrapping_add(self.x);
        self.read_zp_u16(bus, zp)
    }

    #[inline(always)]
    fn addr_ind_y<B: Bus6502>(&mut self, bus: &mut B) -> (u16, bool) {
        let zp = self.fetch_u8(bus);
        let base = self.read_zp_u16(bus, zp);
        let addr = base.wrapping_add(u16::from(self.y));
        (addr, (base & 0xFF00) != (addr & 0xFF00))
    }

    #[inline(always)]
    fn step_one<B: Bus6502>(&mut self, bus: &mut B) -> u32 {
        let op = self.fetch_u8(bus);
        match op {
            // === Load / Store ===
            // LDA
            0xA9 => {
                self.a = self.fetch_u8(bus);
                self.set_nz(self.a);
                2
            }
            0xA5 => {
                let zp = self.fetch_u8(bus);
                self.a = bus.read_zp(zp);
                self.set_nz(self.a);
                3
            }
            0xB5 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                self.a = bus.read_zp(zp);
                self.set_nz(self.a);
                4
            }
            0xAD => {
                let a = self.fetch_u16(bus);
                self.a = bus.read(a);
                self.set_nz(self.a);
                4
            }
            0xBD => {
                let (a, c) = self.addr_abs_x(bus);
                self.a = bus.read(a);
                self.set_nz(self.a);
                4 + u32::from(c)
            }
            0xB9 => {
                let (a, c) = self.addr_abs_y(bus);
                self.a = bus.read(a);
                self.set_nz(self.a);
                4 + u32::from(c)
            }
            0xA1 => {
                let a = self.addr_ind_x(bus);
                self.a = bus.read(a);
                self.set_nz(self.a);
                6
            }
            0xB1 => {
                let (a, c) = self.addr_ind_y(bus);
                self.a = bus.read(a);
                self.set_nz(self.a);
                5 + u32::from(c)
            }

            // LDX
            0xA2 => {
                self.x = self.fetch_u8(bus);
                self.set_nz(self.x);
                2
            }
            0xA6 => {
                let zp = self.fetch_u8(bus);
                self.x = bus.read_zp(zp);
                self.set_nz(self.x);
                3
            }
            0xB6 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.y);
                self.x = bus.read_zp(zp);
                self.set_nz(self.x);
                4
            }
            0xAE => {
                let a = self.fetch_u16(bus);
                self.x = bus.read(a);
                self.set_nz(self.x);
                4
            }
            0xBE => {
                let (a, c) = self.addr_abs_y(bus);
                self.x = bus.read(a);
                self.set_nz(self.x);
                4 + u32::from(c)
            }

            // LDY
            0xA0 => {
                self.y = self.fetch_u8(bus);
                self.set_nz(self.y);
                2
            }
            0xA4 => {
                let zp = self.fetch_u8(bus);
                self.y = bus.read_zp(zp);
                self.set_nz(self.y);
                3
            }
            0xB4 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                self.y = bus.read_zp(zp);
                self.set_nz(self.y);
                4
            }
            0xAC => {
                let a = self.fetch_u16(bus);
                self.y = bus.read(a);
                self.set_nz(self.y);
                4
            }
            0xBC => {
                let (a, c) = self.addr_abs_x(bus);
                self.y = bus.read(a);
                self.set_nz(self.y);
                4 + u32::from(c)
            }

            // STA
            0x85 => {
                let zp = self.fetch_u8(bus);
                bus.write_zp(zp, self.a);
                3
            }
            0x95 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                bus.write_zp(zp, self.a);
                4
            }
            0x8D => {
                let a = self.fetch_u16(bus);
                bus.write(a, self.a);
                4
            }
            0x9D => {
                let (a, _) = self.addr_abs_x(bus);
                bus.write(a, self.a);
                5
            }
            0x99 => {
                let (a, _) = self.addr_abs_y(bus);
                bus.write(a, self.a);
                5
            }
            0x81 => {
                let a = self.addr_ind_x(bus);
                bus.write(a, self.a);
                6
            }
            0x91 => {
                let (a, _) = self.addr_ind_y(bus);
                bus.write(a, self.a);
                6
            }

            // STX
            0x86 => {
                let zp = self.fetch_u8(bus);
                bus.write_zp(zp, self.x);
                3
            }
            0x96 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.y);
                bus.write_zp(zp, self.x);
                4
            }
            0x8E => {
                let a = self.fetch_u16(bus);
                bus.write(a, self.x);
                4
            }

            // STY
            0x84 => {
                let zp = self.fetch_u8(bus);
                bus.write_zp(zp, self.y);
                3
            }
            0x94 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                bus.write_zp(zp, self.y);
                4
            }
            0x8C => {
                let a = self.fetch_u16(bus);
                bus.write(a, self.y);
                4
            }

            // === Transfers & Stack ===
            0xAA => {
                self.x = self.a;
                self.set_nz(self.x);
                2
            }
            0xA8 => {
                self.y = self.a;
                self.set_nz(self.y);
                2
            }
            0xBA => {
                self.x = self.sp;
                self.set_nz(self.x);
                2
            }
            0x8A => {
                self.a = self.x;
                self.set_nz(self.a);
                2
            }
            0x9A => {
                self.sp = self.x;
                2
            }
            0x98 => {
                self.a = self.y;
                self.set_nz(self.a);
                2
            }
            0x48 => {
                self.push(bus, self.a);
                3
            }
            0x08 => {
                let p = self.pack_p() | FLAG_B | FLAG_U;
                self.push(bus, p);
                3
            }
            0x68 => {
                self.a = self.pop(bus);
                self.set_nz(self.a);
                4
            }
            0x28 => {
                let p = (self.pop(bus) & !FLAG_B) | FLAG_U;
                self.unpack_p(p);
                4
            }

            // === Logical: ORA, AND, EOR, BIT ===
            0x09 | 0x05 | 0x15 | 0x0D | 0x1D | 0x19 | 0x01 | 0x11 => {
                let (v, cyc) = self.read_alu_operand(bus, op);
                self.a |= v;
                self.set_nz(self.a);
                cyc
            }
            0x29 | 0x25 | 0x35 | 0x2D | 0x3D | 0x39 | 0x21 | 0x31 => {
                let (v, cyc) = self.read_alu_operand(bus, op);
                self.a &= v;
                self.set_nz(self.a);
                cyc
            }
            0x49 | 0x45 | 0x55 | 0x4D | 0x5D | 0x59 | 0x41 | 0x51 => {
                let (v, cyc) = self.read_alu_operand(bus, op);
                self.a ^= v;
                self.set_nz(self.a);
                cyc
            }
            0x24 => {
                let zp = self.fetch_u8(bus);
                let v = bus.read_zp(zp);
                self.nz = (u16::from(v & 0x80) << 1) | u16::from(self.a & v);
                self.set_flag(FLAG_V, (v & 0x40) != 0);
                3
            }
            0x2C => {
                let addr = self.fetch_u16(bus);
                let v = bus.read(addr);
                self.nz = (u16::from(v & 0x80) << 1) | u16::from(self.a & v);
                self.set_flag(FLAG_V, (v & 0x40) != 0);
                4
            }

            // === Arithmetic: ADC, SBC, CMP, CPX, CPY ===
            0x69 | 0x65 | 0x75 | 0x6D | 0x7D | 0x79 | 0x61 | 0x71 => {
                let (v, cyc) = self.read_alu_operand(bus, op);
                self.adc(v);
                cyc
            }
            0xE9 | 0xEB | 0xE5 | 0xF5 | 0xED | 0xFD | 0xF9 | 0xE1 | 0xF1 => {
                let (v, cyc) = if op == 0xEB {
                    (self.fetch_u8(bus), 2)
                } else {
                    self.read_alu_operand(bus, op)
                };
                self.adc(!v);
                cyc
            }
            0xC9 | 0xC5 | 0xD5 | 0xCD | 0xDD | 0xD9 | 0xC1 | 0xD1 => {
                let (v, cyc) = self.read_alu_operand(bus, op);
                self.cmp(self.a, v);
                cyc
            }
            0xE0 => {
                let v = self.fetch_u8(bus);
                self.cmp(self.x, v);
                2
            }
            0xE4 => {
                let zp = self.fetch_u8(bus);
                let v = bus.read_zp(zp);
                self.cmp(self.x, v);
                3
            }
            0xEC => {
                let a = self.fetch_u16(bus);
                let v = bus.read(a);
                self.cmp(self.x, v);
                4
            }
            0xC0 => {
                let v = self.fetch_u8(bus);
                self.cmp(self.y, v);
                2
            }
            0xC4 => {
                let zp = self.fetch_u8(bus);
                let v = bus.read_zp(zp);
                self.cmp(self.y, v);
                3
            }
            0xCC => {
                let a = self.fetch_u16(bus);
                let v = bus.read(a);
                self.cmp(self.y, v);
                4
            }

            // === INC / DEC / Shifts ===
            0xE8 => {
                self.x = self.x.wrapping_add(1);
                self.set_nz(self.x);
                2
            }
            0xCA => {
                self.x = self.x.wrapping_sub(1);
                self.set_nz(self.x);
                2
            }
            0xC8 => {
                self.y = self.y.wrapping_add(1);
                self.set_nz(self.y);
                2
            }
            0x88 => {
                self.y = self.y.wrapping_sub(1);
                self.set_nz(self.y);
                2
            }
            0xE6 => {
                let zp = self.fetch_u8(bus);
                let v = bus.read_zp(zp).wrapping_add(1);
                bus.write_zp(zp, v);
                self.set_nz(v);
                5
            }
            0xF6 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                let v = bus.read_zp(zp).wrapping_add(1);
                bus.write_zp(zp, v);
                self.set_nz(v);
                6
            }
            0xEE | 0xFE => {
                let (addr, cyc) = self.rmw_addr(bus, op);
                let old = bus.read(addr);
                bus.write(addr, old);
                let v = old.wrapping_add(1);
                bus.write(addr, v);
                self.set_nz(v);
                cyc
            }
            0xC6 => {
                let zp = self.fetch_u8(bus);
                let v = bus.read_zp(zp).wrapping_sub(1);
                bus.write_zp(zp, v);
                self.set_nz(v);
                5
            }
            0xD6 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                let v = bus.read_zp(zp).wrapping_sub(1);
                bus.write_zp(zp, v);
                self.set_nz(v);
                6
            }
            0xCE | 0xDE => {
                let (addr, cyc) = self.rmw_addr(bus, op);
                let old = bus.read(addr);
                bus.write(addr, old);
                let v = old.wrapping_sub(1);
                bus.write(addr, v);
                self.set_nz(v);
                cyc
            }
            0x0A => {
                self.set_flag(FLAG_C, (self.a & 0x80) != 0);
                self.a <<= 1;
                self.set_nz(self.a);
                2
            }
            0x06 => {
                let zp = self.fetch_u8(bus);
                let mut v = bus.read_zp(zp);
                self.set_flag(FLAG_C, (v & 0x80) != 0);
                v <<= 1;
                bus.write_zp(zp, v);
                self.set_nz(v);
                5
            }
            0x16 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                let mut v = bus.read_zp(zp);
                self.set_flag(FLAG_C, (v & 0x80) != 0);
                v <<= 1;
                bus.write_zp(zp, v);
                self.set_nz(v);
                6
            }
            0x0E | 0x1E => {
                let (addr, cyc) = self.rmw_addr(bus, op);
                let old = bus.read(addr);
                bus.write(addr, old);
                self.set_flag(FLAG_C, (old & 0x80) != 0);
                let v = old << 1;
                bus.write(addr, v);
                self.set_nz(v);
                cyc
            }
            0x4A => {
                self.set_flag(FLAG_C, (self.a & 0x01) != 0);
                self.a >>= 1;
                self.set_nz(self.a);
                2
            }
            0x46 => {
                let zp = self.fetch_u8(bus);
                let mut v = bus.read_zp(zp);
                self.set_flag(FLAG_C, (v & 0x01) != 0);
                v >>= 1;
                bus.write_zp(zp, v);
                self.set_nz(v);
                5
            }
            0x56 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                let mut v = bus.read_zp(zp);
                self.set_flag(FLAG_C, (v & 0x01) != 0);
                v >>= 1;
                bus.write_zp(zp, v);
                self.set_nz(v);
                6
            }
            0x4E | 0x5E => {
                let (addr, cyc) = self.rmw_addr(bus, op);
                let old = bus.read(addr);
                bus.write(addr, old);
                self.set_flag(FLAG_C, (old & 0x01) != 0);
                let v = old >> 1;
                bus.write(addr, v);
                self.set_nz(v);
                cyc
            }
            0x2A => {
                let c = self.p & FLAG_C;
                self.set_flag(FLAG_C, (self.a & 0x80) != 0);
                self.a = (self.a << 1) | c;
                self.set_nz(self.a);
                2
            }
            0x26 => {
                let zp = self.fetch_u8(bus);
                let mut v = bus.read_zp(zp);
                let c = self.p & FLAG_C;
                self.set_flag(FLAG_C, (v & 0x80) != 0);
                v = (v << 1) | c;
                bus.write_zp(zp, v);
                self.set_nz(v);
                5
            }
            0x36 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                let mut v = bus.read_zp(zp);
                let c = self.p & FLAG_C;
                self.set_flag(FLAG_C, (v & 0x80) != 0);
                v = (v << 1) | c;
                bus.write_zp(zp, v);
                self.set_nz(v);
                6
            }
            0x2E | 0x3E => {
                let (addr, cyc) = self.rmw_addr(bus, op);
                let old = bus.read(addr);
                bus.write(addr, old);
                let c = self.p & FLAG_C;
                self.set_flag(FLAG_C, (old & 0x80) != 0);
                let v = (old << 1) | c;
                bus.write(addr, v);
                self.set_nz(v);
                cyc
            }
            0x6A => {
                let c = (self.p & FLAG_C) << 7;
                self.set_flag(FLAG_C, (self.a & 0x01) != 0);
                self.a = (self.a >> 1) | c;
                self.set_nz(self.a);
                2
            }
            0x66 => {
                let zp = self.fetch_u8(bus);
                let mut v = bus.read_zp(zp);
                let c = (self.p & FLAG_C) << 7;
                self.set_flag(FLAG_C, (v & 0x01) != 0);
                v = (v >> 1) | c;
                bus.write_zp(zp, v);
                self.set_nz(v);
                5
            }
            0x76 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                let mut v = bus.read_zp(zp);
                let c = (self.p & FLAG_C) << 7;
                self.set_flag(FLAG_C, (v & 0x01) != 0);
                v = (v >> 1) | c;
                bus.write_zp(zp, v);
                self.set_nz(v);
                6
            }
            0x6E | 0x7E => {
                let (addr, cyc) = self.rmw_addr(bus, op);
                let old = bus.read(addr);
                bus.write(addr, old);
                let c = (self.p & FLAG_C) << 7;
                self.set_flag(FLAG_C, (old & 0x01) != 0);
                let v = (old >> 1) | c;
                bus.write(addr, v);
                self.set_nz(v);
                cyc
            }

            // === Branches ===
            0x10 => self.branch(bus, (self.nz & 0x180) == 0),
            0x30 => self.branch(bus, (self.nz & 0x180) != 0),
            0x50 => self.branch(bus, (self.p & FLAG_V) == 0),
            0x70 => self.branch(bus, (self.p & FLAG_V) != 0),
            0x90 => self.branch(bus, (self.p & FLAG_C) == 0),
            0xB0 => self.branch(bus, (self.p & FLAG_C) != 0),
            0xD0 => self.branch(bus, (self.nz & 0xFF) != 0),
            0xF0 => self.branch(bus, (self.nz & 0xFF) == 0),

            // === Jumps & Subroutines ===
            0x4C => {
                self.pc = self.fetch_u16(bus);
                3
            }
            0x6C => {
                // Hardware 6502 page-boundary wrap bug on indirect JMP ($xxFF).
                let ptr = self.fetch_u16(bus);
                let lo = bus.read(ptr);
                let hi_addr = (ptr & 0xFF00) | ((ptr.wrapping_add(1)) & 0x00FF);
                let hi = bus.read(hi_addr);
                self.pc = u16::from_le_bytes([lo, hi]);
                5
            }
            0x20 => {
                let target = self.fetch_u16(bus);
                let ret = self.pc.wrapping_sub(1);
                self.push_u16(bus, ret);
                self.pc = target;
                6
            }
            0x60 => {
                let ret = self.pop_u16(bus);
                self.pc = ret.wrapping_add(1);
                6
            }
            0x40 => {
                let p = (self.pop(bus) & !FLAG_B) | FLAG_U;
                self.unpack_p(p);
                self.pc = self.pop_u16(bus);
                6
            }
            0x00 => {
                let _ = self.fetch_u8(bus);
                let pc = self.pc;
                self.push_u16(bus, pc);
                let p = self.pack_p() | FLAG_B | FLAG_U;
                self.push(bus, p);
                self.p |= FLAG_I;
                let lo = bus.read(0xFFFE);
                let hi = bus.read(0xFFFF);
                self.pc = u16::from_le_bytes([lo, hi]);
                7
            }

            // === Flags ===
            0x18 => {
                self.p &= !FLAG_C;
                2
            }
            0x38 => {
                self.p |= FLAG_C;
                2
            }
            0x58 => {
                self.p &= !FLAG_I;
                2
            }
            0x78 => {
                self.p |= FLAG_I;
                2
            }
            0xB8 => {
                self.p &= !FLAG_V;
                2
            }
            0xD8 => {
                self.p &= !FLAG_D;
                2
            }
            0xF8 => {
                self.p |= FLAG_D;
                2
            }

            // Official NOP
            0xEA => 2,

            // KIL / JAM opcodes (used as clean return sentinels by NSF trampolines)
            0x02 | 0x12 | 0x22 | 0x32 | 0x42 | 0x52 | 0x62 | 0x72 | 0x92 | 0xB2 | 0xD2 | 0xF2 => {
                self.jammed = true;
                2
            }

            // Rare unofficial opcodes and multi-byte NOPs kept out-of-line to
            // keep the main dispatch loop compact inside L1 I-cache / uop cache.
            _ => self.step_rare(bus, op),
        }
    }

    #[cold]
    #[inline(never)]
    fn step_rare<B: Bus6502>(&mut self, bus: &mut B, op: u8) -> u32 {
        match op {
            // === Unofficial NOPs ===
            0x1A | 0x3A | 0x5A | 0x7A | 0xDA | 0xFA => 2,
            0x80 | 0x82 | 0x89 | 0xC2 | 0xE2 => {
                let _ = self.fetch_u8(bus);
                2
            }
            0x04 | 0x44 | 0x64 => {
                let _ = self.fetch_u8(bus);
                3
            }
            0x14 | 0x34 | 0x54 | 0x74 | 0xD4 | 0xF4 => {
                let _ = self.fetch_u8(bus);
                4
            }
            0x0C => {
                let _ = self.fetch_u16(bus);
                4
            }
            0x1C | 0x3C | 0x5C | 0x7C | 0xDC | 0xFC => {
                let (_, c) = self.addr_abs_x(bus);
                4 + u32::from(c)
            }

            // === Common Unofficial Opcodes used in NSF drivers ===
            // LAX
            0xA7 | 0xB7 | 0xAF | 0xBF | 0xA3 | 0xB3 => {
                let (addr, cyc) = match op {
                    0xA7 => (u16::from(self.fetch_u8(bus)), 3),
                    0xB7 => (u16::from(self.fetch_u8(bus).wrapping_add(self.y)), 4),
                    0xAF => (self.fetch_u16(bus), 4),
                    0xBF => {
                        let (a, c) = self.addr_abs_y(bus);
                        (a, 4 + u32::from(c))
                    }
                    0xA3 => (self.addr_ind_x(bus), 6),
                    _ => {
                        let (a, c) = self.addr_ind_y(bus);
                        (a, 5 + u32::from(c))
                    }
                };
                let v = bus.read(addr);
                self.a = v;
                self.x = v;
                self.set_nz(v);
                cyc
            }
            // SAX
            0x87 | 0x97 | 0x8F | 0x83 => {
                let (addr, cyc) = match op {
                    0x87 => (u16::from(self.fetch_u8(bus)), 3),
                    0x97 => (u16::from(self.fetch_u8(bus).wrapping_add(self.y)), 4),
                    0x8F => (self.fetch_u16(bus), 4),
                    _ => (self.addr_ind_x(bus), 6),
                };
                bus.write(addr, self.a & self.x);
                cyc
            }
            // DCP (DEC + CMP)
            0xC7 | 0xD7 | 0xCF | 0xDF | 0xDB | 0xC3 | 0xD3 => {
                let (addr, cyc) = self.unofficial_rmw_addr(bus, op);
                let v = bus.read(addr).wrapping_sub(1);
                bus.write(addr, v);
                self.cmp(self.a, v);
                cyc
            }
            // ISB / ISC (INC + SBC)
            0xE7 | 0xF7 | 0xEF | 0xFF | 0xFB | 0xE3 | 0xF3 => {
                let (addr, cyc) = self.unofficial_rmw_addr(bus, op);
                let v = bus.read(addr).wrapping_add(1);
                bus.write(addr, v);
                self.adc(!v);
                cyc
            }
            // SLO (ASL + ORA)
            0x07 | 0x17 | 0x0F | 0x1F | 0x1B | 0x03 | 0x13 => {
                let (addr, cyc) = self.unofficial_rmw_addr(bus, op);
                let mut v = bus.read(addr);
                self.set_flag(FLAG_C, (v & 0x80) != 0);
                v <<= 1;
                bus.write(addr, v);
                self.a |= v;
                self.set_nz(self.a);
                cyc
            }
            // RLA (ROL + AND)
            0x27 | 0x37 | 0x2F | 0x3F | 0x3B | 0x23 | 0x33 => {
                let (addr, cyc) = self.unofficial_rmw_addr(bus, op);
                let mut v = bus.read(addr);
                let c = self.p & FLAG_C;
                self.set_flag(FLAG_C, (v & 0x80) != 0);
                v = (v << 1) | c;
                bus.write(addr, v);
                self.a &= v;
                self.set_nz(self.a);
                cyc
            }
            // SRE (LSR + EOR)
            0x47 | 0x57 | 0x4F | 0x5F | 0x5B | 0x43 | 0x53 => {
                let (addr, cyc) = self.unofficial_rmw_addr(bus, op);
                let mut v = bus.read(addr);
                self.set_flag(FLAG_C, (v & 0x01) != 0);
                v >>= 1;
                bus.write(addr, v);
                self.a ^= v;
                self.set_nz(self.a);
                cyc
            }
            // RRA (ROR + ADC)
            0x67 | 0x77 | 0x6F | 0x7F | 0x7B | 0x63 | 0x73 => {
                let (addr, cyc) = self.unofficial_rmw_addr(bus, op);
                let mut v = bus.read(addr);
                let c = (self.p & FLAG_C) << 7;
                self.set_flag(FLAG_C, (v & 0x01) != 0);
                v = (v >> 1) | c;
                bus.write(addr, v);
                self.adc(v);
                cyc
            }
            // ANC / ALR / ARR / AXS
            0x0B | 0x2B => {
                let v = self.fetch_u8(bus);
                self.a &= v;
                self.set_nz(self.a);
                self.set_flag(FLAG_C, (self.a & 0x80) != 0);
                2
            }
            0x4B => {
                let v = self.fetch_u8(bus);
                self.a &= v;
                self.set_flag(FLAG_C, (self.a & 0x01) != 0);
                self.a >>= 1;
                self.set_nz(self.a);
                2
            }
            0x6B => {
                let v = self.fetch_u8(bus);
                self.a &= v;
                let c = (self.p & FLAG_C) << 7;
                self.a = (self.a >> 1) | c;
                self.set_nz(self.a);
                self.set_flag(FLAG_C, (self.a & 0x40) != 0);
                self.set_flag(FLAG_V, (((self.a >> 6) ^ (self.a >> 5)) & 1) != 0);
                2
            }
            0xCB => {
                let imm = self.fetch_u8(bus);
                let ax = self.a & self.x;
                self.set_flag(FLAG_C, ax >= imm);
                self.x = ax.wrapping_sub(imm);
                self.set_nz(self.x);
                2
            }

            // Remaining rare unstable opcodes: treat safely as NOPs.
            _ => 2,
        }
    }

    #[inline(always)]
    fn read_alu_operand<B: Bus6502>(&mut self, bus: &mut B, op: u8) -> (u8, u32) {
        match op & 0x1F {
            0x09 => (self.fetch_u8(bus), 2),
            0x05 => {
                let zp = self.fetch_u8(bus);
                (bus.read_zp(zp), 3)
            }
            0x15 => {
                let zp = self.fetch_u8(bus).wrapping_add(self.x);
                (bus.read_zp(zp), 4)
            }
            0x0D => {
                let a = self.fetch_u16(bus);
                (bus.read(a), 4)
            }
            0x1D => {
                let (a, c) = self.addr_abs_x(bus);
                (bus.read(a), 4 + u32::from(c))
            }
            0x19 => {
                let (a, c) = self.addr_abs_y(bus);
                (bus.read(a), 4 + u32::from(c))
            }
            0x01 => {
                let a = self.addr_ind_x(bus);
                (bus.read(a), 6)
            }
            _ => {
                let (a, c) = self.addr_ind_y(bus);
                (bus.read(a), 5 + u32::from(c))
            }
        }
    }

    #[inline(always)]
    fn rmw_addr<B: Bus6502>(&mut self, bus: &mut B, op: u8) -> (u16, u32) {
        match op & 0x1F {
            0x06 => (u16::from(self.fetch_u8(bus)), 5),
            0x16 => (u16::from(self.fetch_u8(bus).wrapping_add(self.x)), 6),
            0x0E => (self.fetch_u16(bus), 6),
            _ => {
                let (a, _) = self.addr_abs_x(bus);
                (a, 7)
            }
        }
    }

    #[inline(always)]
    fn unofficial_rmw_addr<B: Bus6502>(&mut self, bus: &mut B, op: u8) -> (u16, u32) {
        match op & 0x1F {
            0x07 => (u16::from(self.fetch_u8(bus)), 5),
            0x17 => (u16::from(self.fetch_u8(bus).wrapping_add(self.x)), 6),
            0x0F => (self.fetch_u16(bus), 6),
            0x1F => {
                let (a, _) = self.addr_abs_x(bus);
                (a, 7)
            }
            0x1B => {
                let (a, _) = self.addr_abs_y(bus);
                (a, 7)
            }
            0x03 => (self.addr_ind_x(bus), 8),
            _ => {
                let (a, _) = self.addr_ind_y(bus);
                (a, 8)
            }
        }
    }
}
