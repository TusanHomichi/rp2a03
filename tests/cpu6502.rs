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
