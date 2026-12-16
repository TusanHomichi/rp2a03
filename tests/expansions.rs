use rp2a03::{ExpansionFlags, OutputFilter, Region, Rp2a03};

fn peak_of(chip: &mut Rp2a03) -> f32 {
    let mut buf = [0.0_f32; 2048];
    chip.render_mono_f32(48_000, &mut buf);
    assert!(buf.iter().all(|s| s.is_finite()));
    buf.iter().map(|s| s.abs()).fold(0.0_f32, f32::max)
}

#[test]
fn vrc6_pulses_sawtooth_and_halt_work() {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::VRC6)
        .with_output_filter(OutputFilter::DcBlock);
    // Pulse 1 + Sawtooth
    chip.write_register(0x9000, 0x3F);
    chip.write_register(0x9001, 0xFE);
    chip.write_register(0x9002, 0x80);
    chip.write_register(0xB000, 0x20);
    chip.write_register(0xB001, 0xD0);
    chip.write_register(0xB002, 0x80);
    assert!(peak_of(&mut chip) > 0.05);

    // Halt via $9003 bit 0 -> DC level only -> DcBlock settles near 0.
    chip.write_register(0x9003, 0x01);
    let mut drain = [0.0_f32; 8192];
    chip.render_mono_f32(48_000, &mut drain);
    assert!(drain[8191].abs() < 0.01);
}

#[test]
fn mmc5_pulses_and_raw_pcm_work() {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::MMC5)
        .with_output_filter(OutputFilter::DcBlock);
    chip.write_register(0x5015, 0x03);
    chip.write_register(0x5000, 0xBF);
    chip.write_register(0x5002, 0xD0);
    chip.write_register(0x5003, 0x08);
    assert_eq!(chip.read_expansion(0x5015), Some(0x01));
    assert!(peak_of(&mut chip) > 0.04);

    // Raw 8-bit PCM write ($5011)
    chip.write_register(0x5015, 0x00);
    chip.write_register(0x5010, 0x00);
    chip.write_register(0x5011, 0xC0);
    assert!(chip.expansions().mmc5.output() > 0.2);
}

#[test]
fn fds_wavetable_and_fm_modulation_work() {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::FDS)
        .with_output_filter(OutputFilter::DcBlock);
    // Enable wavetable write, load a ramp wave into $4040..=$407F
    chip.write_register(0x4089, 0x80);
    for i in 0..64u16 {
        chip.write_register(0x4040 + i, i as u8);
    }
    assert_eq!(chip.read_expansion(0x4050), Some(0x40 | 16));
    chip.write_register(0x4089, 0x00); // disable wave write, max master vol
    chip.write_register(0x4080, 0xA0); // constant vol gain = 32
    chip.write_register(0x4082, 0x80);
    chip.write_register(0x4083, 0x01); // wave freq = 0x180, unhalt!
    // Program FM modulation
    chip.write_register(0x4087, 0x80); // halt mod to write table
    for _ in 0..32 {
        chip.write_register(0x4088, 0x02);
    }
    chip.write_register(0x4084, 0x90); // mod gain = 16
    chip.write_register(0x4086, 0x40);
    chip.write_register(0x4087, 0x00); // unhalt mod
    assert!(peak_of(&mut chip) > 0.05);
}

#[test]
fn n163_multiplexed_wavetable_channels_work() {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::N163)
        .with_output_filter(OutputFilter::DcBlock);
    // Write 16-sample square wave into RAM[0..8] via $F800 auto-increment
    chip.write_register(0xF800, 0x80);
    for i in 0..8 {
        chip.write_register(0x4800, if i < 4 { 0xFF } else { 0x00 });
    }
    // Configure channel 7 ($78..$7F): 2 active channels (bits 4..6 = 1), vol = 15, len = 16 (256-16=240=0xF0)
    chip.write_register(0xF800, 0x80 | 0x78);
    chip.write_register(0x4800, 0x00); // freq lo
    chip.write_register(0x4800, 0x00); // phase lo
    chip.write_register(0x4800, 0x20); // freq mid
    chip.write_register(0x4800, 0x00); // phase mid
    chip.write_register(0x4800, 0xF0); // wave_len = 16, freq hi = 0
    chip.write_register(0x4800, 0x00); // phase hi
    chip.write_register(0x4800, 0x00); // wave offset = 0
    chip.write_register(0x4800, 0x1F); // 2 channels, vol = 15
    assert!(peak_of(&mut chip) > 0.05);
}

#[test]
fn sunsoft5b_tones_and_hardware_envelope_work() {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::SUNSOFT_5B)
        .with_output_filter(OutputFilter::DcBlock);
    let mut w = |reg: u8, val: u8| {
        chip.write_register(0xC000, reg);
        chip.write_register(0xE000, val);
    };
    w(0x00, 0xFE); // Channel A period low
    w(0x01, 0x00); // Channel A period high
    w(0x07, 0x3E); // Enable tone A only
    w(0x08, 0x10); // Channel A uses hardware envelope
    w(0x0B, 0x80); // Envelope period
    w(0x0C, 0x01);
    w(0x0D, 0x0E); // Alternating triangle envelope
    assert!(peak_of(&mut chip) > 0.04);
}

#[test]
fn vrc7_builtin_and_custom_fm_patches_work() {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::VRC7)
        .with_output_filter(OutputFilter::DcBlock);
    let write_vrc7 = |c: &mut Rp2a03, reg: u8, val: u8| {
        c.write_register(0x9010, reg);
        c.write_register(0x9030, val);
    };
    // Built-in Guitar patch (inst 2) on channel 0, octave 4, F-num 0x120, key on
    write_vrc7(&mut chip, 0x30, 0x20); // inst 2, max vol (0 attenuation)
    write_vrc7(&mut chip, 0x10, 0x20); // fnum low
    write_vrc7(&mut chip, 0x20, 0x19); // key-on + block 4 + fnum bit 8 = 1
    assert!(peak_of(&mut chip) > 0.03);

    // Custom patch (inst 0) on channel 1
    write_vrc7(&mut chip, 0x00, 0x01);
    write_vrc7(&mut chip, 0x01, 0x21);
    write_vrc7(&mut chip, 0x02, 0x10);
    write_vrc7(&mut chip, 0x03, 0x00);
    write_vrc7(&mut chip, 0x04, 0xF0);
    write_vrc7(&mut chip, 0x05, 0xF2);
    write_vrc7(&mut chip, 0x06, 0x00);
    write_vrc7(&mut chip, 0x07, 0x04);
    write_vrc7(&mut chip, 0x31, 0x00); // custom patch 0, full vol
    write_vrc7(&mut chip, 0x11, 0x40);
    write_vrc7(&mut chip, 0x21, 0x18);
    assert!(peak_of(&mut chip) > 0.03);
}

#[test]
fn vrc7_damp_rekey_and_am_pm_lfo_work() {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::VRC7)
        .with_output_filter(OutputFilter::DcBlock);
    chip.set_mute_mask(0x1F); // isolate VRC7 from core 2A03
    let write_vrc7 = |c: &mut Rp2a03, reg: u8, val: u8| {
        c.write_register(0x9010, reg);
        c.write_register(0x9030, val);
    };
    // Patch 11 (Vibraphone: AM + PM enabled, fast AR=15, sustained release)
    write_vrc7(&mut chip, 0x30, 0xB0);
    write_vrc7(&mut chip, 0x10, 0xAB);
    write_vrc7(&mut chip, 0x20, 0x3A); // key-on + sustain
    let mut hold = [0.0_f32; 480]; // 10 ms at 48 kHz
    chip.render_mono_f32(48_000, &mut hold);
    let pre_peak = hold.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
    assert!(pre_peak > 0.08);

    // Key-off briefly, then immediately re-key while still ringing -> triggers DAMP.
    write_vrc7(&mut chip, 0x20, 0x2A);
    let mut brief_rel = [0.0_f32; 48]; // 1 ms
    chip.render_mono_f32(48_000, &mut brief_rel);
    write_vrc7(&mut chip, 0x20, 0x3A); // re-key into DAMP

    // During DAMP (~2 ms) the carrier ramps toward silence before re-attacking.
    let mut damp_and_reattack = [0.0_f32; 480]; // 10 ms
    chip.render_mono_f32(48_000, &mut damp_and_reattack);
    assert!(damp_and_reattack.iter().all(|s| s.is_finite()));
    // Minimum 0.5 ms window RMS during DAMP should dip well below the steady-state peak,
    // and the re-attacked tail (5..10 ms) should recover cleanly.
    let mut min_win = f32::MAX;
    for chunk in damp_and_reattack[..240].as_chunks::<24>().0 {
        let rms = (chunk.iter().map(|&x| x * x).sum::<f32>() / 24.0).sqrt();
        min_win = min_win.min(rms);
    }
    let post_peak = damp_and_reattack[240..]
        .iter()
        .map(|s| s.abs())
        .fold(0.0_f32, f32::max);
    assert!(
        min_win < pre_peak * 0.25,
        "expected DAMP dip: min_win={min_win}, pre_peak={pre_peak}"
    );
    assert!(
        post_peak > pre_peak * 0.4 && post_peak > min_win * 4.0,
        "expected re-attack recovery: post_peak={post_peak}, min_win={min_win}, pre_peak={pre_peak}"
    );
}
