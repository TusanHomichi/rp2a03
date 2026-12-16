//! Render an `.nsf` or `.nsfe` NES/Famicom soundtrack to a 16-bit stereo WAV file.

use rp2a03::{NsfPlayer, OutputFilter, ResampleMode};
use std::fs::OpenOptions;
use std::io::Write;

fn write_wav(path: &str, sample_rate: u32, frames: &[[i16; 2]]) -> std::io::Result<()> {
    let mut file = OpenOptions::new().write(true).create_new(true).open(path)?;
    let data_bytes = (frames.len() * 4) as u32;
    file.write_all(b"RIFF")?;
    file.write_all(&(36 + data_bytes).to_le_bytes())?;
    file.write_all(b"WAVEfmt ")?;
    file.write_all(&16u32.to_le_bytes())?;
    file.write_all(&1u16.to_le_bytes())?;
    file.write_all(&2u16.to_le_bytes())?;
    file.write_all(&sample_rate.to_le_bytes())?;
    file.write_all(&(sample_rate * 4).to_le_bytes())?;
    file.write_all(&4u16.to_le_bytes())?;
    file.write_all(&16u16.to_le_bytes())?;
    file.write_all(b"data")?;
    file.write_all(&data_bytes.to_le_bytes())?;
    for &[l, r] in frames {
        file.write_all(&l.to_le_bytes())?;
        file.write_all(&r.to_le_bytes())?;
    }
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let mut positional = Vec::new();
    let mut track: Option<u8> = None;
    let mut rate: u32 = 48_000;
    let mut duration_secs: f32 = 30.0;
    let mut fade_secs: f32 = 2.0;
    let mut mode = ResampleMode::BandLimited;
    let mut filter = OutputFilter::NesAnalog;

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--track" => track = args.next().and_then(|s| s.parse().ok()),
            "--rate" => {
                if let Some(s) = args.next() {
                    rate = s.parse()?;
                }
            }
            "--duration" => {
                if let Some(s) = args.next() {
                    duration_secs = s.parse()?;
                }
            }
            "--fade" => {
                if let Some(s) = args.next() {
                    fade_secs = s.parse()?;
                }
            }
            "--band-limited" => mode = ResampleMode::BandLimited,
            "--average" => mode = ResampleMode::Average,
            "--nearest" => mode = ResampleMode::Nearest,
            "--filter" => {
                if let Some(s) = args.next() {
                    filter = match s.as_str() {
                        "none" => OutputFilter::None,
                        "dc-block" => OutputFilter::DcBlock,
                        "nes" => OutputFilter::NesAnalog,
                        other => {
                            if let Some(hz) = other.strip_prefix("lp:") {
                                OutputFilter::LowPass(hz.parse()?)
                            } else {
                                return Err(format!("unknown filter: {other}").into());
                            }
                        }
                    };
                }
            }
            _ => positional.push(arg),
        }
    }

    if positional.len() < 2 {
        eprintln!(
            "usage: nsf <input.nsf|nsfe> <output.wav> [--track N] [--rate HZ] [--duration SECS] [--fade SECS] [--band-limited|--average|--nearest] [--filter none|dc-block|nes|lp:HZ]"
        );
        std::process::exit(2);
    }

    let data = std::fs::read(&positional[0])?;
    let mut player = NsfPlayer::from_bytes(&data)?;
    player.apu_mut().set_resample_mode(mode);
    player.apu_mut().set_output_filter(filter);
    if let Some(t) = track {
        player.select_track(t);
    }

    let total_frames = ((rate as f32) * duration_secs).round().max(1.0) as usize;
    let fade_frames = ((rate as f32) * fade_secs).round().max(0.0) as usize;
    let mut frames = vec![[0i16; 2]; total_frames];
    player.render_stereo_i16(rate, &mut frames);

    if fade_frames > 0 && fade_frames < total_frames {
        let start = total_frames - fade_frames;
        for (i, slot) in frames[start..].iter_mut().enumerate() {
            let gain = 1.0 - (i as f32) / (fade_frames as f32);
            slot[0] = (f32::from(slot[0]) * gain) as i16;
            slot[1] = (f32::from(slot[1]) * gain) as i16;
        }
    }

    write_wav(&positional[1], rate, &frames)?;
    println!(
        "Rendered track {}/{} ({:.1}s @ {} Hz, expansions=0x{:02X}) -> {}",
        player.current_track() + 1,
        player.file().total_songs,
        duration_secs,
        rate,
        player.file().expansions.bits(),
        positional[1]
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp2a03::NSF_MAGIC;

    #[test]
    fn renders_synthetic_nsf_bytes() {
        let mut nsf = vec![0u8; 128 + 32];
        nsf[..5].copy_from_slice(NSF_MAGIC);
        nsf[5] = 1; // version
        nsf[6] = 1; // songs
        nsf[7] = 1; // start song
        nsf[8..10].copy_from_slice(&0x8000u16.to_le_bytes());
        nsf[10..12].copy_from_slice(&0x8000u16.to_le_bytes());
        nsf[12..14].copy_from_slice(&0x8010u16.to_le_bytes());
        // INIT @ $8000: enable Pulse 1 @ ~440 Hz, RTS
        let init = [
            0xA9, 0x01, 0x8D, 0x15, 0x40, // LDA #$01; STA $4015
            0xA9, 0xBF, 0x8D, 0x00, 0x40, // LDA #$BF; STA $4000
            0xA9, 0xFD, 0x8D, 0x02, 0x40, // LDA #$FD; STA $4002
            0x60, // RTS
        ];
        nsf[128..128 + init.len()].copy_from_slice(&init);
        // PLAY @ $8010: reload $4003 once then RTS
        nsf[128 + 16..128 + 22].copy_from_slice(&[0xA9, 0x00, 0x8D, 0x03, 0x40, 0x60]);

        let mut player = NsfPlayer::from_bytes(&nsf).expect("valid synthetic NSF");
        let mut buf = [[0i16; 2]; 2048];
        player.render_stereo_i16(48_000, &mut buf);
        assert!(buf.iter().any(|&[l, _]| l.abs() > 1_000));
    }
}
