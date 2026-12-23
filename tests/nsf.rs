use rp2a03::{
    ApuRegisterWrite, ExpansionFlags, NSF_MAGIC, NSFE_MAGIC, NsfError, NsfFile, NsfPlayer,
};

#[test]
fn bankswitched_nsf_and_nsfe_parse_and_play() {
    // Build a 2-bank (8 KiB) bankswitched NSF with VRC6 enabled.
    let mut nsf = vec![0u8; 128 + 8192];
    nsf[..5].copy_from_slice(NSF_MAGIC);
    nsf[5] = 1;
    nsf[6] = 2; // 2 songs
    nsf[7] = 1; // start song 1
    nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[12..14].copy_from_slice(&0x9000u16.to_le_bytes());
    nsf[0x0E..0x17].copy_from_slice(b"Test Song");
    nsf[0x70..0x78].copy_from_slice(&[0, 1, 0, 0, 0, 0, 0, 0]); // bank 0 at $8000, bank 1 at $9000
    nsf[0x7B] = ExpansionFlags::VRC6.bits();

    // Bank 0 @ $8000 (INIT): enable Pulse 1 + VRC6 Pulse 1, RTS
    let init = [
        0xA9, 0x01, 0x8D, 0x15, 0x40, // LDA #$01; STA $4015
        0xA9, 0xBF, 0x8D, 0x00, 0x40, // LDA #$BF; STA $4000
        0xA9, 0xFD, 0x8D, 0x02, 0x40, // LDA #$FD; STA $4002
        0xA9, 0x08, 0x8D, 0x03, 0x40, // LDA #$08; STA $4003
        0xA9, 0x3F, 0x8D, 0x00, 0x90, // VRC6 P1 vol=15
        0xA9, 0xD0, 0x8D, 0x01, 0x90, // VRC6 P1 period lo
        0xA9, 0x80, 0x8D, 0x02, 0x90, // VRC6 P1 enable
        0x60, // RTS
    ];
    nsf[128..128 + init.len()].copy_from_slice(&init);

    // Bank 1 @ $9000 (PLAY): increment $00 and write to Pulse 1 period lo, RTS
    let play = [0xE6, 0x00, 0xA5, 0x00, 0x09, 0x80, 0x8D, 0x02, 0x40, 0x60];
    nsf[128 + 4096..128 + 4096 + play.len()].copy_from_slice(&play);

    let file = NsfFile::parse(&nsf).expect("valid NSF");
    assert_eq!(file.title, b"Test Song");
    assert!(file.is_bankswitched());
    assert!(file.expansions.contains(ExpansionFlags::VRC6));

    let mut player = NsfPlayer::from_bytes(&nsf).expect("valid player");
    let mut out = vec![[0.0_f32; 2]; 4096];
    player.render_stereo_f32(48_000, &mut out);
    assert!(out.iter().any(|[l, _]| l.abs() > 0.05));

    // Also test NSFE chunk parser!
    let mut nsfe = Vec::new();
    nsfe.extend_from_slice(NSFE_MAGIC);
    // INFO chunk (10 bytes)
    nsfe.extend_from_slice(&10u32.to_le_bytes());
    nsfe.extend_from_slice(b"INFO");
    nsfe.extend_from_slice(&0x8000u16.to_le_bytes());
    nsfe.extend_from_slice(&0x8000u16.to_le_bytes());
    nsfe.extend_from_slice(&0x8030u16.to_le_bytes());
    nsfe.extend_from_slice(&[0x00, 0x00, 1, 0]);
    // DATA chunk
    let mut prg = vec![0x60u8; 64];
    prg[..init.len()].copy_from_slice(&init);
    nsfe.extend_from_slice(&(prg.len() as u32).to_le_bytes());
    nsfe.extend_from_slice(b"DATA");
    nsfe.extend_from_slice(&prg);
    // NEND chunk
    nsfe.extend_from_slice(&0u32.to_le_bytes());
    nsfe.extend_from_slice(b"NEND");

    let mut nsfe_player = NsfPlayer::from_bytes(&nsfe).expect("valid NSFE");
    let mut out2 = vec![[0i16; 2]; 2048];
    nsfe_player.render_stereo_i16(48_000, &mut out2);
    assert!(out2.iter().any(|&[l, _]| l.abs() > 1_000));

    // Error handling
    assert_eq!(NsfFile::parse(b"BAD!"), Err(NsfError::InvalidMagic));
    assert_eq!(NsfFile::parse(b"NES"), Err(NsfError::TooShort));
}

#[test]
fn nsf_standard_sentinel_speeds_map_to_hardware_ppu_frames() {
    let make_nsf = |region_byte: u8, ntsc_us: u16, pal_us: u16| {
        let mut nsf = vec![0u8; 128 + 16];
        nsf[..5].copy_from_slice(NSF_MAGIC);
        nsf[5] = 1;
        nsf[6] = 1;
        nsf[7] = 1;
        nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
        nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
        nsf[12..14].copy_from_slice(&0x8000u16.to_le_bytes());
        nsf[0x6E..0x70].copy_from_slice(&ntsc_us.to_le_bytes());
        nsf[0x78..0x7A].copy_from_slice(&pal_us.to_le_bytes());
        nsf[0x7A] = region_byte;
        nsf[128] = 0x60; // RTS
        nsf
    };

    // Historical NTSC sentinel 16666 µs ($411A) -> exact 60.0988 Hz PPU frame (29,781 cycles)
    let ntsc_legacy = make_nsf(0, 16_666, 0);
    assert_eq!(
        NsfFile::parse(&ntsc_legacy).unwrap().play_period_cycles(),
        29_781
    );

    // Historical PAL sentinel 20000 µs ($4E20) -> exact 50.0070 Hz PPU frame (33,248 cycles)
    let pal_legacy = make_nsf(1, 0, 20_000);
    assert_eq!(
        NsfFile::parse(&pal_legacy).unwrap().play_period_cycles(),
        33_248
    );

    // Non-standard 120 Hz NTSC driver (8333 µs) is honored verbatim
    let ntsc_120hz = make_nsf(0, 8_333, 0);
    assert_eq!(
        NsfFile::parse(&ntsc_120hz).unwrap().play_period_cycles(),
        14_914
    );
}

#[test]
fn traced_init_and_play_capture_ordered_apu_writes_bank_switches_and_budgets() {
    // 2-bank bankswitched NSF:
    // - Bank 0 ($8000, INIT): writes $4015=$01, $4014=$02 (ignored), $4000=$BF, $4002=$FD, $4003=$08, RTS
    // - Bank 1 ($9000, PLAY): switches $5FFA=1, reads $4015, writes $4002=(frame), RTS
    let mut nsf = vec![0u8; 128 + 8192];
    nsf[..5].copy_from_slice(NSF_MAGIC);
    nsf[5] = 1;
    nsf[6] = 2;
    nsf[7] = 1;
    nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[12..14].copy_from_slice(&0x9000u16.to_le_bytes());
    nsf[0x70..0x78].copy_from_slice(&[0, 1, 0, 0, 0, 0, 0, 0]);

    let init = [
        0xA9, 0x01, 0x8D, 0x15, 0x40, // LDA #$01; STA $4015
        0xA9, 0x02, 0x8D, 0x14, 0x40, // LDA #$02; STA $4014 (OAM DMA, not APU)
        0xA9, 0x01, 0x8D, 0x16, 0x40, // LDA #$01; STA $4016 (joypad, not APU)
        0xA9, 0xBF, 0x8D, 0x00, 0x40, // LDA #$BF; STA $4000
        0xA9, 0xFD, 0x8D, 0x02, 0x40, // LDA #$FD; STA $4002
        0xA9, 0x08, 0x8D, 0x03, 0x40, // LDA #$08; STA $4003
        0x60, // RTS
    ];
    nsf[128..128 + init.len()].copy_from_slice(&init);

    let play = [
        0xA9, 0x01, 0x8D, 0xFA, 0x5F, // LDA #$01; STA $5FFA (bank switch)
        0xAD, 0x15, 0x40, // LDA $4015 (status read)
        0xE6, 0x00, // INC $00
        0xA5, 0x00, // LDA $00
        0x8D, 0x02, 0x40, // STA $4002
        0x60, // RTS
    ];
    nsf[128 + 4096..128 + 4096 + play.len()].copy_from_slice(&play);

    let mut player = NsfPlayer::from_bytes(&nsf).expect("valid NSF");
    let mut init_writes = Vec::new();
    let init_stats = player.select_track_traced(0, 100_000, |w| init_writes.push(w));
    assert!(init_stats.returned);
    assert!(init_stats.cycles > 0);
    assert_eq!(init_stats.bank_switches, 0);
    let pairs: Vec<(u16, u8)> = init_writes.iter().map(|w| (w.addr, w.value)).collect();
    assert_eq!(
        pairs,
        vec![
            (0x4015, 0x01),
            (0x4000, 0xBF),
            (0x4002, 0xFD),
            (0x4003, 0x08)
        ]
    );
    assert!(init_writes.windows(2).all(|w| w[0].cycle < w[1].cycle));

    for frame in 1u8..=3 {
        let mut writes = Vec::new();
        let stats = player.step_play_frame_traced(50_000, |w: ApuRegisterWrite| writes.push(w));
        assert!(stats.returned);
        assert_eq!(stats.bank_switches, 1);
        assert_eq!(writes.len(), 1);
        assert_eq!((writes[0].addr, writes[0].value), (0x4002, frame));
    }

    // Infinite-loop PLAY must report `returned == false` without hanging.
    let mut loop_nsf = nsf.clone();
    loop_nsf[128 + 4096..128 + 4096 + 3].copy_from_slice(&[0x4C, 0x00, 0x90]); // JMP $9000
    let mut looper = NsfPlayer::from_bytes(&loop_nsf).expect("valid NSF");
    let stats = looper.step_play_frame_traced(256, |_| {});
    assert!(!stats.returned);
    assert!(stats.cycles >= 256);
}
