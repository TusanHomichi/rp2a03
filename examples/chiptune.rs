//! Synthesizes a 3-second NES RP2A03 + Konami VRC6 chiptune phrase to WAV.

use rp2a03::{ExpansionFlags, OutputFilter, Region, Rp2a03};
use std::fs::OpenOptions;
use std::io::Write;

const SAMPLE_RATE: u32 = 48_000;

fn write_wav(path: &str, frames: &[[i16; 2]]) -> std::io::Result<()> {
    let mut file = OpenOptions::new().write(true).create_new(true).open(path)?;
    let data_bytes = (frames.len() * 4) as u32;
    file.write_all(b"RIFF")?;
    file.write_all(&(36 + data_bytes).to_le_bytes())?;
    file.write_all(b"WAVEfmt ")?;
    file.write_all(&16u32.to_le_bytes())?;
    file.write_all(&1u16.to_le_bytes())?;
    file.write_all(&2u16.to_le_bytes())?;
    file.write_all(&SAMPLE_RATE.to_le_bytes())?;
    file.write_all(&(SAMPLE_RATE * 4).to_le_bytes())?;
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

fn render_phrase() -> Vec<[i16; 2]> {
    let mut chip = Rp2a03::new(Region::Ntsc)
        .with_expansions(ExpansionFlags::VRC6)
        .with_output_filter(OutputFilter::NesAnalog);

    chip.write_register(0x4015, 0x0F); // Enable P1, P2, Tri, Noise
    chip.write_register(0x4000, 0xBA); // Pulse 1: 50% duty, vol 10
    chip.write_register(0x4004, 0x77); // Pulse 2: 25% duty, vol 7
    chip.write_register(0x4008, 0xFF); // Triangle linear counter max

    // Arpeggiated C-minor / Eb / F / G phrase + VRC6 sawtooth bass
    let lead_periods: [u16; 16] = [
        213, 179, 142, 106, 213, 179, 142, 106, 190, 159, 126, 95, 169, 142, 112, 84,
    ];
    let bass_periods: [u16; 4] = [427, 359, 319, 284];

    let step_frames = (SAMPLE_RATE / 8) as usize;
    let mut out = Vec::with_capacity(step_frames * lead_periods.len());
    let mut chunk = vec![[0i16; 2]; step_frames];

    for (i, &p1) in lead_periods.iter().enumerate() {
        chip.write_register(0x4002, (p1 & 0xFF) as u8);
        chip.write_register(0x4003, ((p1 >> 8) & 0x07) as u8);

        let p2 = (p1 * 3) / 2;
        chip.write_register(0x4006, (p2 & 0xFF) as u8);
        chip.write_register(0x4007, ((p2 >> 8) & 0x07) as u8);

        let tri = bass_periods[i / 4];
        chip.write_register(0x400A, (tri & 0xFF) as u8);
        chip.write_register(0x400B, ((tri >> 8) & 0x07) as u8);

        // VRC6 sawtooth bass harmonic
        let saw_p = (tri * 16) / 14;
        chip.write_register(0xB000, 0x1C);
        chip.write_register(0xB001, (saw_p & 0xFF) as u8);
        chip.write_register(0xB002, 0x80 | (((saw_p >> 8) & 0x0F) as u8));

        // Noise hi-hat on every even step
        if (i & 1) == 0 {
            chip.write_register(0x400C, 0x15);
            chip.write_register(0x400E, 0x03);
            chip.write_register(0x400F, 0x08);
        }

        chip.render_stereo_i16(SAMPLE_RATE, &mut chunk);
        out.extend_from_slice(&chunk);
    }
    out
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "chiptune.wav".to_owned());
    let frames = render_phrase();
    write_wav(&path, &frames)?;
    println!("Wrote {} stereo frames to {path}", frames.len());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chiptune_phrase_produces_audible_stereo_output() {
        let frames = render_phrase();
        assert!(frames.len() >= 48_000);
        let peak = frames
            .iter()
            .map(|&[l, r]| i32::from(l).abs().max(i32::from(r).abs()))
            .max()
            .unwrap_or(0);
        assert!(peak > 2_000, "peak too quiet: {peak}");
    }
}
