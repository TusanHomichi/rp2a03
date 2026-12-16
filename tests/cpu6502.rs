use rp2a03::{Bus6502, Cpu6502};

struct FlatBus([u8; 65_536]);

impl Bus6502 for FlatBus {
    fn read(&mut self, addr: u16) -> u8 {
        self.0[usize::from(addr)]
    }
    fn write(&mut self, addr: u16, val: u8) {
        self.0[usize::from(addr)] = val;
    }
}

#[test]
fn rp2a03_6502_ignores_bcd_mode_and_preserves_jmp_indirect_wrap_bug() {
    let mut bus = FlatBus([0; 65_536]);
    // Reset vector -> $8000
    bus.0[0xFFFC] = 0x00;
    bus.0[0xFFFD] = 0x80;

    // $8000: SED ; CLC ; LDA #$09 ; ADC #$01 ; STA $10 ; JMP ($81FF)
    let code = [
        0xF8, // SED (must be ignored by RP2A03 ADC!)
        0x18, // CLC
        0xA9, 0x09, // LDA #$09
        0x69, 0x01, // ADC #$01 -> must be 0x0A, NOT BCD 0x10!
        0x85, 0x10, // STA $10
        0x6C, 0xFF, 0x81, // JMP ($81FF) -> reads lo@$81FF, hi@$8100 (NOT $8200!)
    ];
    bus.0[0x8000..0x8000 + code.len()].copy_from_slice(&code);
    bus.0[0x81FF] = 0x34;
    bus.0[0x8100] = 0x90; // wrapped high byte
    bus.0[0x8200] = 0xEE; // wrong high byte if bug not emulated

    // $9034: LAX $10 (unofficial!) ; DCP $10 ; KIL
    bus.0[0x9034..0x9039].copy_from_slice(&[0xA7, 0x10, 0xC7, 0x10, 0x02]);

    let mut cpu = Cpu6502::new();
    cpu.reset(&mut bus);
    while !cpu.jammed {
        cpu.step(&mut bus);
    }

    assert_eq!(cpu.a, 0x0A, "RP2A03 ADC must ignore D flag (binary 0x0A)");
    assert_eq!(cpu.x, 0x0A, "unofficial LAX must load both A and X");
    assert_eq!(bus.0[0x10], 0x09, "unofficial DCP must decrement $10");
    assert_eq!(cpu.pc, 0x9039, "JMP ($81FF) must wrap within page $81");
}

#[test]
fn run_for_cycles_lazy_flags_and_zp_ops_match_step_exactly() {
    let mut bus_step = FlatBus([0; 65_536]);
    bus_step.0[0xFFFC] = 0x00;
    bus_step.0[0xFFFD] = 0x80;
    // Exercise ZP loads/stores/RMW, BIT (N=1,Z=1 and N=0,Z=0), PHP/PLP, branches.
    let prog: &[u8] = &[
        0xA9, 0x80, // LDA #$80 (N=1, Z=0)
        0x85, 0x20, // STA $20
        0xA9, 0x01, // LDA #$01
        0x24, 0x20, // BIT $20 -> N=1, V=0, Z=1!
        0xD0, 0x04, // BNE +4 (must NOT take: Z=1)
        0x10, 0x02, // BPL +2 (must NOT take: N=1)
        0xE6, 0x20, // INC $20 -> $81
        0x08, // PHP
        0x68, // PLA -> A = packed P
        0x85, 0x21, // STA $21
        0xA2, 0x05, // LDX #$05
        0x86, 0x22, // STX $22
        0xC6, 0x22, // DEC $22 -> 4
        0x06, 0x22, // ASL $22 -> 8
        0x46, 0x22, // LSR $22 -> 4
        0x38, // SEC
        0x26, 0x22, // ROL $22 -> 9
        0x66, 0x22, // ROR $22 -> 4, C=1
        0xA4, 0x22, // LDY $22 -> 4
        0xC4, 0x22, // CPY $22 -> Z=1, C=1
        0xF0, 0x02, // BEQ +2 (must take!)
        0xA9, 0xEE, // skipped
        0x02, // KIL
    ];
    bus_step.0[0x8000..0x8000 + prog.len()].copy_from_slice(prog);
    let mut bus_fast = FlatBus(bus_step.0);

    let mut cpu_step = Cpu6502::new();
    let mut cpu_fast = Cpu6502::new();
    cpu_step.reset(&mut bus_step);
    cpu_fast.reset(&mut bus_fast);

    let mut step_cycles = 0u32;
    while !cpu_step.jammed {
        step_cycles += cpu_step.step(&mut bus_step);
    }
    let fast_cycles = cpu_fast.run_for_cycles(&mut bus_fast, 10_000);

    assert_eq!(cpu_fast, cpu_step);
    assert_eq!(fast_cycles, step_cycles);
    assert_eq!(bus_fast.0[0x20..=0x22], bus_step.0[0x20..=0x22]);
    assert_eq!(bus_fast.0[0x20], 0x81);
    assert_eq!(bus_fast.0[0x22], 0x04);
}
