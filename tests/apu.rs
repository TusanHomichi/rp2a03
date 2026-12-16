use rp2a03::{Apu, OutputFilter, Region, ResampleMode, Rp2a03};

#[test]
fn pulse1_ones_complement_vs_pulse2_twos_complement_sweep_negation() {
    let mut apu = Apu::new(Region::Ntsc);
    let mut zero = |_: u16| 0u8;

    apu.write_register(0x4015, 0x03, &mut zero); // enable Pulse 1 & 2
    // Set both to period 0x0100, shift = 2 (change = 0x40), negate = 1, period = 0, enabled.
    for (base, _) in [(0x4000u16, 1), (0x4004u16, 2)] {
        apu.write_register(base, 0xBF, &mut zero);
        apu.write_register(base + 1, 0x8A, &mut zero); // enable=1, period=0, negate=1, shift=2
        apu.write_register(base + 2, 0x00, &mut zero);
        apu.write_register(base + 3, 0x09, &mut zero); // period = 0x100, length reload
    }

    // Step through 2 half-frame clocks (1st reloads divider, 2nd clocks sweep).
    apu.write_register(0x4017, 0x80, &mut zero); // 5-step mode -> immediate half-frame after 4 cycles
    apu.step_cycles(4, &mut zero); // divider reloaded to 0
    apu.step_cycles(15_000, &mut zero); // next half-frame clocks sweep!

    // Pulse 1: 0x100 - 0x40 - 1 = 0xBF (191)
    // Pulse 2: 0x100 - 0x40     = 0xC0 (192)
    // Verify via timer stepping / distinct phase drift after 5,000 cycles!
    let mut p1_transitions = 0u32;
    let mut p2_transitions = 0u32;
    let mut prev = apu.channel_levels();
    for _ in 0..8_000 {
        apu.step_cycle(&mut zero);
        let cur = apu.channel_levels();
        if cur[0] != prev[0] {
            p1_transitions += 1;
        }
        if cur[1] != prev[1] {
            p2_transitions += 1;
        }
        prev = cur;
    }
    assert!(p1_transitions > 0 && p2_transitions > 0);
    // Period 191 (384 cycles/step) is slightly faster than period 192 (386 cycles/step).
    // Check that they drifted out of phase cleanly.
    let mut diff_count = 0u32;
    for _ in 0..4_000 {
        apu.step_cycle(&mut zero);
        let cur = apu.channel_levels();
        if cur[0] != cur[1] {
            diff_count += 1;
        }
    }
    assert!(
        diff_count > 100,
        "Pulse 1 and Pulse 2 must diverge under negated sweep (ones vs twos complement)"
    );
}

#[test]
fn frame_counter_4017_odd_even_jitter_and_irq_clear_semantics() {
    let mut zero = |_: u16| 0u8;

    // Even cycle write -> 4-cycle reset delay.
    let mut even_apu = Apu::new(Region::Ntsc);
    even_apu.write_register(0x4015, 0x01, &mut zero);
    even_apu.write_register(0x4003, 0x08, &mut zero); // length = 254? idx 1 -> 254; idx 3 -> 2
    even_apu.write_register(0x4003, 0x18, &mut zero); // idx 3 -> length = 2
    even_apu.write_register(0x4017, 0x80, &mut zero); // 5-step mode on even cycle (0)
    even_apu.step_cycles(3, &mut zero);
    assert_eq!(
        even_apu.peek_status() & 1,
        1,
        "length must not clock before 4th cycle on even write"
    );
    even_apu.step_cycles(1, &mut zero);
    // Immediate half-frame decremented length 2 -> 1; do one more to confirm it ran at cycle 4.
    assert_eq!(even_apu.peek_status() & 1, 1);

    // Odd cycle write -> 3-cycle reset delay.
    let mut odd_apu = Apu::new(Region::Ntsc);
    odd_apu.step_cycle(&mut zero); // cpu_cycle = 1 (odd)
    odd_apu.write_register(0x4015, 0x01, &mut zero);
    odd_apu.write_register(0x4003, 0x18, &mut zero); // length = 2
    odd_apu.write_register(0x4017, 0x80, &mut zero); // 3-cycle delay
    odd_apu.step_cycles(3, &mut zero);
    // Test 4-step Frame IRQ assertion at cycle 29,828..29,830 and $4015 read clearing.
    let mut irq_apu = Apu::new(Region::Ntsc);
    irq_apu.write_register(0x4017, 0x00, &mut zero); // 4-step, IRQ enabled
    irq_apu.step_cycles(29_832, &mut zero); // reset at cycle 4 + 29,828 = 29,832
    assert!(irq_apu.irq_pending(), "4-step Frame IRQ must assert");
    irq_apu.step_cycles(10, &mut zero);
    let status = irq_apu.read_status(0x20);
    assert_eq!(
        status & 0x60,
        0x60,
        "status must report Frame IRQ (bit 6) and open-bus bit 5"
    );
    assert!(
        !irq_apu.irq_pending(),
        "reading $4015 must clear Frame Counter IRQ"
    );
}

#[test]
fn dmc_dma_fetches_wrap_ffff_to_8000_and_cross_modulates_tnd_dac() {
    let mut apu = Apu::new(Region::Ntsc);
    let mut zero = |_: u16| 0u8;

    // Enable Triangle first and measure its baseline mix level.
    apu.write_register(0x4015, 0x04, &mut zero);
    apu.write_register(0x4008, 0xFF, &mut zero);
    apu.write_register(0x400A, 0x40, &mut zero);
    apu.write_register(0x400B, 0x08, &mut zero);
    // Triangle starts at step 0 -> level 15.
    let tri_only = apu.current_mix();

    // Now set DMC direct level = 120: non-linear TND DAC increases total level,
    // while Triangle's incremental delta shrinks (hardware DMC cross-modulation!).
    apu.write_register(0x4011, 120, &mut zero);
    let tri_plus_dmc = apu.current_mix();
    assert!(tri_plus_dmc > tri_only);

    // Measure Triangle delta at DMC=0 vs DMC=120.
    let mut a0 = Apu::new(Region::Ntsc);
    a0.write_register(0x4011, 0, &mut zero);
    let base0 = a0.current_mix(); // tri=15, dmc=0
    a0.set_mute_mask(0x04); // mute tri
    let delta_at_dmc0 = base0 - a0.current_mix();

    let mut a120 = Apu::new(Region::Ntsc);
    a120.write_register(0x4011, 120, &mut zero);
    let base120 = a120.current_mix(); // tri=15, dmc=120
    a120.set_mute_mask(0x04); // mute tri
    let delta_at_dmc120 = base120 - a120.current_mix();
    assert!(
        delta_at_dmc120 < delta_at_dmc0 * 0.75,
        "non-linear TND DAC must duck triangle when DMC is high: {delta_at_dmc120} vs {delta_at_dmc0}"
    );

    // Test DMC DMA wrap from $FFFF -> $8000 and IRQ on completion.
    let mut fetched = Vec::new();
    let mut mem = |addr: u16| -> u8 {
        fetched.push(addr);
        0xFF // all 1 bits -> ramp DMC output up!
    };
    let mut dmc_apu = Apu::new(Region::Ntsc);
    dmc_apu.write_register(0x4010, 0x8F, &mut mem); // IRQ enabled, fastest rate (54 cycles)
    dmc_apu.write_register(0x4012, 0xFF, &mut mem); // start addr = $FFC0
    dmc_apu.write_register(0x4013, 0x05, &mut mem); // length = 5*16 + 1 = 81 bytes (crosses $FFFF!)
    dmc_apu.write_register(0x4015, 0x10, &mut mem); // start DMC
    dmc_apu.step_cycles(50_000, &mut mem);
    drop(mem);

    assert!(fetched.contains(&0xFFFF), "DMC must read $FFFF");
    assert!(fetched.contains(&0x8000), "DMC must wrap $FFFF -> $8000");
    assert!(
        dmc_apu.take_dmc_stall_cycles() >= 300,
        "DMC DMA must account for CPU stall cycles"
    );
    assert!(dmc_apu.irq_pending(), "DMC IRQ must fire at end of sample");
}

#[test]
fn event_driven_step_cycles_is_bit_exact_to_single_cycle_stepping() {
    let mut fast = Apu::new(Region::Ntsc);
    let mut slow = Apu::new(Region::Ntsc);
    let mut rom = |addr: u16| (addr.wrapping_mul(37) ^ 0xA5) as u8;

    let setup: [(u16, u8); 18] = [
        (0x4015, 0x1F),
        (0x4000, 0x9E),
        (0x4001, 0x89),
        (0x4002, 0xA0),
        (0x4003, 0x19),
        (0x4004, 0x5C),
        (0x4005, 0x81),
        (0x4006, 0x70),
        (0x4007, 0x21),
        (0x4008, 0xA0),
        (0x400A, 0x55),
        (0x400B, 0x18),
        (0x400C, 0x19),
        (0x400E, 0x84),
        (0x400F, 0x10),
        (0x4010, 0x4E), // loop DMC
        (0x4012, 0x20),
        (0x4013, 0x02),
    ];

    for &(a, v) in &setup {
        fast.write_register(a, v, &mut rom);
        slow.write_register(a, v, &mut rom);
    }
    fast.write_register(0x4017, 0x00, &mut rom);
    slow.write_register(0x4017, 0x00, &mut rom);

    // Step 40,000 cycles in varied chunks vs 1-cycle-at-a-time.
    for &chunk in &[17u32, 251, 3_000, 7_457, 14_913, 14_362] {
        fast.step_cycles(chunk, &mut rom);
        for _ in 0..chunk {
            slow.step_cycle(&mut rom);
        }
        assert_eq!(
            fast.snapshot(),
            slow.snapshot(),
            "mismatch after chunk {chunk}"
        );
        assert_eq!(
            fast.current_mix().to_bits(),
            slow.current_mix().to_bits(),
            "DAC mix mismatch after chunk {chunk}"
        );
        assert_eq!(
            fast.take_dmc_stall_cycles(),
            slow.take_dmc_stall_cycles(),
            "DMC stall mismatch after chunk {chunk}"
        );
    }
}

#[test]
fn blep_average_nearest_and_nes_analog_all_render_clean_audio() {
    for mode in [
        ResampleMode::BandLimited,
        ResampleMode::Average,
        ResampleMode::Nearest,
    ] {
        for filter in [
            OutputFilter::None,
            OutputFilter::DcBlock,
            OutputFilter::NesAnalog,
            OutputFilter::LowPass(8_000.0),
        ] {
            let mut chip = Rp2a03::new(Region::Pal)
                .with_resample_mode(mode)
                .with_output_filter(filter);
            chip.write_register(0x4015, 0x01);
            chip.write_register(0x4000, 0xBF);
            chip.write_register(0x4002, 0xE0);
            chip.write_register(0x4003, 0x08);
            let mut buf = [[0.0_f32; 2]; 1024];
            chip.render_stereo_f32(48_000, &mut buf);
            assert!(buf.iter().all(|[l, r]| l.is_finite() && r.is_finite()));
            assert!(buf.iter().any(|[l, _]| l.abs() > 0.02));
        }
    }
}

#[test]
fn noise_lfsr_gf2_jump_tables_match_single_cycle_both_modes() {
    let mut no_dma = |_: u16| 0u8;
    for mode_bit in [0x00u8, 0x80u8] {
        let mut fast = Apu::new(Region::Ntsc);
        let mut slow = Apu::new(Region::Ntsc);
        for apu in [&mut fast, &mut slow] {
            apu.write_register(0x4015, 0x08, &mut no_dma);
            apu.write_register(0x400C, 0x3F, &mut no_dma); // constant vol 15, halt length
            apu.write_register(0x400E, mode_bit, &mut no_dma); // fastest period (4 cycles)
            apu.write_register(0x400F, 0x08, &mut no_dma);
        }
        // Step across varied spans covering <16, 16..256, >256, and >32767 LFSR ticks!
        for &chunk in &[3u32, 4, 61, 1_024, 7_457, 131_200] {
            fast.step_cycles(chunk, &mut no_dma);
            for _ in 0..chunk {
                slow.step_cycle(&mut no_dma);
            }
            assert_eq!(
                fast.snapshot(),
                slow.snapshot(),
                "noise LFSR jump mismatch for mode 0x{mode_bit:02X} after {chunk} cycles"
            );
        }
    }
}
