use rp2a03::{ExpansionFlags, NSF_MAGIC, NSFE_MAGIC, NsfError, NsfFile, NsfPlayer};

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
