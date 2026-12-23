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

#[test]
fn traced_routines_reject_unexpected_jam_and_enforce_inclusive_cycle_budgets() {
    // Bare RTS NSF: JSR (6) + RTS (6) + trampoline sentinel KIL (2) = 14 cycles exact.
    let mut nsf = vec![0u8; 128 + 16];
    nsf[..5].copy_from_slice(NSF_MAGIC);
    nsf[5] = 1;
    nsf[6] = 1;
    nsf[7] = 1;
    nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[12..14].copy_from_slice(&0x8001u16.to_le_bytes());
    nsf[128] = 0x60; // INIT: RTS
    nsf[129] = 0x60; // PLAY: RTS

    // Exact (14), one-under (13), and one-over (15) budgets on INIT and PLAY.
    let mut p = NsfPlayer::from_bytes_uninit(&nsf).expect("valid NSF");
    let under = p.select_track_traced(0, 13, |_| {});
    assert_eq!(under.cycles, 14);
    assert!(!under.returned, "14 cycles must fail a 13-cycle budget");
    let exact = p.select_track_traced(0, 14, |_| {});
    assert_eq!(exact.cycles, 14);
    assert!(
        exact.returned,
        "14 cycles must pass an exact 14-cycle budget"
    );
    let over = p.select_track_traced(0, 15, |_| {});
    assert_eq!(over.cycles, 14);
    assert!(over.returned);

    let play_under = p.step_play_frame_traced(13, |_| {});
    assert_eq!(play_under.cycles, 14);
    assert!(!play_under.returned);
    let play_exact = p.step_play_frame_traced(14, |_| {});
    assert_eq!(play_exact.cycles, 14);
    assert!(play_exact.returned);

    // Unexpected KIL opcode (0x02) inside driver INIT or PLAY must report `returned == false`.
    let mut jam_init = nsf.clone();
    jam_init[128] = 0x02; // KIL in INIT
    let mut pj = NsfPlayer::from_bytes_uninit(&jam_init).expect("uninit skips INIT");
    let s = pj.select_track_traced(0, 1000, |_| {});
    assert!(
        !s.returned,
        "driver KIL must not be accepted as a valid RTS"
    );

    let mut jam_play = nsf.clone();
    jam_play[129] = 0x02; // KIL in PLAY
    let mut pj2 = NsfPlayer::from_bytes_uninit(&jam_play).expect("valid NSF");
    assert!(pj2.select_track_traced(0, 1000, |_| {}).returned);
    assert!(!pj2.step_play_frame_traced(1000, |_| {}).returned);

    // `from_bytes_uninit` must not run an infinite-loop INIT on construction.
    let mut loop_init = nsf;
    loop_init[128..131].copy_from_slice(&[0x4C, 0x00, 0x80]); // JMP $8000
    let mut pl = NsfPlayer::from_bytes_uninit(&loop_init).expect("uninit skips infinite INIT");
    let s = pl.select_track_traced(0, 64, |_| {});
    assert!(!s.returned);
    assert!(s.cycles >= 64);
}

#[test]
fn traced_dmc_stalls_do_not_leak_and_first_play_matches_live_frame_timing() {
    // NSF where INIT starts a fast DMC sample (period 54 cycles/bit = 432 cycles/byte)
    // and enables Pulse 1 with a short length counter (length index 3 -> length 2 -> expires
    // in 1 frame!). PLAY reads $4015 and writes it to $4002 so we can observe status parity,
    // then executes a bare RTS on frame 2 while DMC runs during the idle frame.
    let mut nsf = vec![0u8; 128 + 0x4000];
    nsf[..5].copy_from_slice(NSF_MAGIC);
    nsf[5] = 1;
    nsf[6] = 1;
    nsf[7] = 1;
    nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[12..14].copy_from_slice(&0x8040u16.to_le_bytes());

    // INIT @ $8000: enable Pulse 1 (length = 2 via $4003 = $18 -> index 3) + DMC fast sample.
    let init = [
        0xA9, 0x01, 0x8D, 0x15, 0x40, // LDA #$01; STA $4015 (Pulse 1 on)
        0xA9, 0x1F, 0x8D, 0x00, 0x40, // LDA #$1F; STA $4000 (length counter active!)
        0xA9, 0xFD, 0x8D, 0x02, 0x40, // LDA #$FD; STA $4002
        0xA9, 0x18, 0x8D, 0x03,
        0x40, // LDA #$18; STA $4003 (len table[3] = 2 -> expires within 1 frame)
        0xA9, 0x0F, 0x8D, 0x10, 0x40, // LDA #$0F; STA $4010 (DMC fastest rate)
        0xA9, 0x00, 0x8D, 0x12, 0x40, // LDA #$00; STA $4012 ($C000)
        0xA9, 0x20, 0x8D, 0x13, 0x40, // LDA #$20; STA $4013 (513 bytes)
        0xA9, 0x11, 0x8D, 0x15, 0x40, // LDA #$11; STA $4015 (start DMC + keep Pulse 1)
        0x60, // RTS
    ];
    nsf[128..128 + init.len()].copy_from_slice(&init);

    // PLAY @ $8040: read $4015 and mirror bits 0..4 to $4002 (6+4+4+6+2 = 22 cycles base), RTS.
    let play = [
        0xAD, 0x15, 0x40, // LDA $4015 (4)
        0x8D, 0x02, 0x40, // STA $4002 (4)
        0x60, // RTS (6)
    ];
    nsf[128 + 0x40..128 + 0x40 + play.len()].copy_from_slice(&play);

    let mut traced = NsfPlayer::from_bytes_uninit(&nsf).expect("valid NSF");
    assert!(traced.select_track_traced(0, 100_000, |_| {}).returned);

    // First PLAY runs 1 full frame after INIT (matching live render_*), so Pulse 1's length
    // counter of 2 has already expired (bit 0 == 0) while DMC is active (bit 4 == 1)!
    let mut f1_writes = Vec::new();
    let s1 = traced.step_play_frame_traced(100_000, |w| f1_writes.push(w));
    assert!(s1.returned);
    assert_eq!(f1_writes.len(), 1);
    assert_eq!(
        f1_writes[0].value & 0x01,
        0,
        "Pulse 1 length=2 must expire during the 1-frame period between INIT and first PLAY"
    );
    assert_eq!(f1_writes[0].value & 0x10, 0x10, "DMC must remain active");

    // Idle-frame DMC DMA stalls (~69 bytes * 4 cycles = ~276 cycles) must NOT leak into PLAY #2!
    let s2 = traced.step_play_frame_traced(100_000, |_| {});
    assert!(s2.returned);
    assert!(
        s2.cycles <= 30,
        "idle-frame DMC stalls leaked into PLAY #2: got {} cycles (expected ~22..26)",
        s2.cycles
    );
}

#[test]
fn absolute_rmw_emits_hardware_dummy_write_before_modified_write() {
    // PLAY executes `INC $4002` (open bus $00 -> dummy write $00, then modified write $01).
    let mut nsf = vec![0u8; 128 + 32];
    nsf[..5].copy_from_slice(NSF_MAGIC);
    nsf[5] = 1;
    nsf[6] = 1;
    nsf[7] = 1;
    nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[12..14].copy_from_slice(&0x8010u16.to_le_bytes());
    nsf[128] = 0x60; // INIT: RTS
    nsf[128 + 0x10..128 + 0x14].copy_from_slice(&[0xEE, 0x02, 0x40, 0x60]); // INC $4002; RTS

    let mut p = NsfPlayer::from_bytes_uninit(&nsf).expect("valid NSF");
    assert!(p.select_track_traced(0, 1000, |_| {}).returned);
    let mut writes = Vec::new();
    assert!(p.step_play_frame_traced(1000, |w| writes.push(w)).returned);
    let pairs: Vec<(u16, u8)> = writes.iter().map(|w| (w.addr, w.value)).collect();
    assert_eq!(
        pairs.len(),
        2,
        "INC abs must emit original then modified write"
    );
    assert_eq!(pairs[0].0, 0x4002);
    assert_eq!(pairs[1].0, 0x4002);
    assert_eq!(pairs[1].1, pairs[0].1.wrapping_add(1));
}

/// Pulse 1 on, holding a note.
const NOTE_ON: [u8; 21] = [
    0xA9, 0x01, 0x8D, 0x15, 0x40, // LDA #$01; STA $4015
    0xA9, 0xBF, 0x8D, 0x00, 0x40, // LDA #$BF; STA $4000
    0xA9, 0xFD, 0x8D, 0x02, 0x40, // LDA #$FD; STA $4002
    0xA9, 0x08, 0x8D, 0x03, 0x40, // LDA #$08; STA $4003
    0x60, // RTS
];

fn plays_a_note(play: u16, code: &[u8]) -> bool {
    let mut nsf = vec![0u8; 128];
    nsf[..5].copy_from_slice(NSF_MAGIC);
    nsf[5..8].copy_from_slice(&[1, 1, 1]);
    nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
    nsf[12..14].copy_from_slice(&play.to_le_bytes());
    nsf.extend_from_slice(code);

    let mut stereo = vec![[0.0_f32; 2]; 9_600];
    let mut player = NsfPlayer::from_bytes(&nsf).expect("valid NSF");
    player.render_stereo_f32(48_000, &mut stereo);
    stereo.iter().any(|[left, _]| left.abs() > 0.02)
}

#[test]
fn a_driver_copied_to_ram_plays() {
    let mut code = vec![
        0xA2, 0x14, // LDX #$14
        0xBD, 0x10, 0x80, // LDA $8010,X
        0x9D, 0x00, 0x02, // STA $0200,X
        0xCA, // DEX
        0x10, 0xF7, // BPL
        0x60, // RTS
        0x4C, 0x00, 0x02, // $800C (PLAY): JMP $0200
        0xEA,
    ];
    code.extend_from_slice(&NOTE_ON);
    assert!(plays_a_note(0x800C, &code));
}

#[test]
fn a_play_call_longer_than_its_period_finishes() {
    let mut code = vec![
        0x60, // $8000 (INIT): RTS
        0xA0, 0x40, // $8001 (PLAY): LDY #$40
        0xA2, 0x00, // LDX #$00
        0xCA, // DEX
        0xD0, 0xFD, // BNE
        0x88, // DEY
        0xD0, 0xF8, // BNE
    ];
    code.extend_from_slice(&NOTE_ON);
    assert!(plays_a_note(0x8001, &code));
}
