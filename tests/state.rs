use rp2a03::{OutputFilter, Region, ResampleMode, Rp2a03, STATE_SIZE, StateError};

#[test]
fn save_and_load_state_is_bit_exact_and_atomic() {
    let mut a = Rp2a03::new(Region::Ntsc)
        .with_resample_mode(ResampleMode::BandLimited)
        .with_output_filter(OutputFilter::NesAnalog);
    a.write_register(0x4015, 0x0F);
    a.write_register(0x4000, 0x9F);
    a.write_register(0x4002, 0xA0);
    a.write_register(0x4003, 0x18);
    a.write_register(0x4008, 0xFF);
    a.write_register(0x400A, 0x60);
    a.write_register(0x400B, 0x10);
    a.write_register(0x400C, 0x1A);
    a.write_register(0x400E, 0x04);
    a.write_register(0x400F, 0x10);

    let mut warmup = [[0.0_f32; 2]; 777];
    a.render_stereo_f32(48_000, &mut warmup);

    let mut saved = [0u8; STATE_SIZE];
    assert_eq!(a.save_state_into(&mut saved), Ok(STATE_SIZE));

    let mut b = Rp2a03::new(Region::Pal);
    b.load_state(&saved).expect("valid state");

    let mut out_a = [[0.0_f32; 2]; 1024];
    let mut out_b = [[0.0_f32; 2]; 1024];
    a.render_stereo_f32(48_000, &mut out_a);
    b.render_stereo_f32(48_000, &mut out_b);
    assert_eq!(out_a, out_b, "restored Rp2a03 must be 100% bit-exact");

    // Corrupt magic & version must fail atomically without modifying `b`.
    let snap_before = b.apu().snapshot();
    let mut bad = saved;
    bad[0] = b'X';
    assert_eq!(b.load_state(&bad), Err(StateError::InvalidMagic));
    assert_eq!(b.apu().snapshot(), snap_before);

    bad[0] = b'R';
    bad[4] = 99;
    assert_eq!(b.load_state(&bad), Err(StateError::UnsupportedVersion(99)));
    assert_eq!(b.apu().snapshot(), snap_before);
}
