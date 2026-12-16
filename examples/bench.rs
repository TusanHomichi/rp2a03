//! Measure RP2A03 APU (BLEP / Average / Nearest) and NSF playback throughput.

use rp2a03::{ExpansionFlags, NsfPlayer, OutputFilter, Region, ResampleMode, Rp2a03, STATE_SIZE};
use std::hint::black_box;
use std::time::Instant;

fn busy_apu(expansions: ExpansionFlags, mode: ResampleMode) -> Rp2a03 {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(expansions)
        .with_resample_mode(mode)
        .with_output_filter(OutputFilter::NesAnalog);
    chip.write_register(0x4015, 0x0F);
    chip.write_register(0x4000, 0xBF);
    chip.write_register(0x4002, 0xFD);
    chip.write_register(0x4003, 0x08);
    chip.write_register(0x4004, 0x7C);
    chip.write_register(0x4006, 0xA9);
    chip.write_register(0x4007, 0x08);
    chip.write_register(0x4008, 0xFF);
    chip.write_register(0x400A, 0x80);
    chip.write_register(0x400B, 0x08);
    chip.write_register(0x400C, 0x18);
    chip.write_register(0x400E, 0x05);
    chip.write_register(0x400F, 0x08);
    if expansions.contains(ExpansionFlags::VRC6) {
        chip.write_register(0x9000, 0x3A);
        chip.write_register(0x9001, 0x90);
        chip.write_register(0x9002, 0x80);
        chip.write_register(0xB000, 0x20);
        chip.write_register(0xB001, 0xC0);
        chip.write_register(0xB002, 0x80);
    }
    chip
}

fn bench_chip(mut chip: Rp2a03, seconds: u32) -> (f64, f64) {
    let mut buf = vec![[0.0_f32; 2]; 1024];
    let total = 48_000 * (seconds as usize);
    let start = Instant::now();
    let mut done = 0;
    let mut acc = 0.0_f64;
    while done < total {
        let n = (total - done).min(buf.len());
        chip.render_stereo_f32(48_000, &mut buf[..n]);
        acc += f64::from(buf[n - 1][0]);
        done += n;
    }
    (f64::from(seconds) / start.elapsed().as_secs_f64(), acc)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if !args.is_empty() {
        let seconds = 10u32;
        for path in &args {
            let data = std::fs::read(path).expect("read nsf file");
            let run = |mode: ResampleMode, filter: OutputFilter| {
                let mut player = NsfPlayer::from_bytes(&data).expect("valid nsf");
                player.apu_mut().set_resample_mode(mode);
                player.apu_mut().set_output_filter(filter);
                let mut buf = vec![[0i16; 2]; 1024];
                let total = 48_000 * (seconds as usize);
                let start = Instant::now();
                let mut done = 0;
                let mut acc = 0i64;
                while done < total {
                    let n = (total - done).min(buf.len());
                    player.render_stereo_i16(48_000, &mut buf[..n]);
                    acc = acc.wrapping_add(i64::from(buf[n - 1][0]));
                    done += n;
                }
                black_box(acc);
                f64::from(seconds) / start.elapsed().as_secs_f64()
            };
            let blep_dc = run(ResampleMode::BandLimited, OutputFilter::DcBlock);
            let blep_nes = run(ResampleMode::BandLimited, OutputFilter::NesAnalog);
            println!("{path}: 48k_dc={blep_dc:6.1}x  48k_nes={blep_nes:6.1}x");
        }
        return;
    }

    let seconds = 10u32;
    let (blep_x, a0) = bench_chip(
        busy_apu(ExpansionFlags::NONE, ResampleMode::BandLimited),
        seconds,
    );
    let (avg_x, a1) = bench_chip(
        busy_apu(ExpansionFlags::NONE, ResampleMode::Average),
        seconds,
    );
    let (vrc6_x, a2) = bench_chip(
        busy_apu(ExpansionFlags::VRC6, ResampleMode::BandLimited),
        seconds,
    );
    black_box(a0 + a1 + a2);
    println!(
        "rp2a03 efficiency: size_of::<Rp2a03>() = {} bytes, STATE_SIZE = {} bytes",
        core::mem::size_of::<Rp2a03>(),
        STATE_SIZE
    );
    println!("rp2a03 throughput ({seconds}s busy 4-channel APU @ 48 kHz + NesAnalog):");
    println!("  RP2A03 BLIP (12-tap polyphase): {blep_x:6.1}x realtime");
    println!("  RP2A03 Average (boxcar):        {avg_x:6.1}x realtime");
    println!("  RP2A03 + VRC6 BLIP:             {vrc6_x:6.1}x realtime");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn busy_apu_renders_finite_audio() {
        let mut chip = busy_apu(ExpansionFlags::VRC6, ResampleMode::BandLimited);
        let mut buf = [[0.0_f32; 2]; 256];
        chip.render_stereo_f32(48_000, &mut buf);
        assert!(buf.iter().all(|[l, r]| l.is_finite() && r.is_finite()));
        assert!(buf.iter().any(|[l, _]| l.abs() > 0.05));
    }
}
