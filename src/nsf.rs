//! Zero-dependency `#![no_std]` `.nsf` (v1/v2) and `.nsfe` parser and
//! cycle-accurate [`NsfPlayer`].
//!
//! Borrows the PRG ROM payload directly from `&'a [u8]` with zero heap
//! allocation, supporting both bankswitched (`$5FF6..=$5FFF`) and linear
//! ROM layouts, NTSC/PAL/Dendy timing, DMC DMA fetches from mapped ROM/RAM,
//! and all 6 Famicom expansion audio chips (`$7B` header mask).

use crate::Rp2a03;
use crate::apu::Region;
use crate::cpu6502::{Bus6502, Cpu6502, FLAG_I, FLAG_U};
use crate::expansion::ExpansionFlags;
use crate::resample_blep::{BLIP_BLOCK, BlipBlock, ResampleMode};

/// Magic header for `.nsf` files (`"NESM\x1A"`).
pub const NSF_MAGIC: &[u8; 5] = b"NESM\x1A";

/// Magic header for `.nsfe` files (`"NSFE"`).
pub const NSFE_MAGIC: &[u8; 4] = b"NSFE";

/// Errors returned while parsing `.nsf` or `.nsfe` files.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NsfError {
    /// Input buffer is too short to hold a valid header or chunk.
    TooShort,
    /// Input does not begin with `"NESM\x1A"` or `"NSFE"`.
    InvalidMagic,
    /// Missing required `.nsfe` `INFO` or `DATA` chunk.
    MissingChunk,
    /// Header specifies zero songs or an out-of-range starting song.
    InvalidSongCount,
    /// Load address is outside valid NSF PRG space (`< $6000` for FDS or `< $8000` otherwise).
    InvalidLoadAddress,
}

impl core::fmt::Display for NsfError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::TooShort => f.write_str("NSF/NSFE input is truncated"),
            Self::InvalidMagic => f.write_str("invalid NSF/NSFE header magic"),
            Self::MissingChunk => f.write_str("NSFE is missing required INFO or DATA chunk"),
            Self::InvalidSongCount => f.write_str("NSF/NSFE reports zero songs"),
            Self::InvalidLoadAddress => f.write_str("invalid NSF load address"),
        }
    }
}

impl core::error::Error for NsfError {}

/// Parsed zero-copy `.nsf` / `.nsfe` header and PRG payload reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NsfFile<'a> {
    pub version: u8,
    pub total_songs: u8,
    pub starting_song: u8, // 1-based
    pub load_addr: u16,
    pub init_addr: u16,
    pub play_addr: u16,
    pub title: &'a [u8],
    pub artist: &'a [u8],
    pub copyright: &'a [u8],
    pub ntsc_speed_us: u16,
    pub pal_speed_us: u16,
    pub bank_init: [u8; 8],
    pub region: Region,
    pub expansions: ExpansionFlags,
    pub data: &'a [u8],
}

impl<'a> NsfFile<'a> {
    /// Parses either a standard `.nsf` (v1/v2) or `.nsfe` byte slice without
    /// allocating.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, NsfError> {
        if bytes.len() >= 5 && &bytes[..5] == NSF_MAGIC {
            Self::parse_nsf(bytes)
        } else if bytes.len() >= 4 && &bytes[..4] == NSFE_MAGIC {
            Self::parse_nsfe(bytes)
        } else if bytes.len() < 4 {
            Err(NsfError::TooShort)
        } else {
            Err(NsfError::InvalidMagic)
        }
    }

    fn parse_nsf(bytes: &'a [u8]) -> Result<Self, NsfError> {
        if bytes.len() < 128 {
            return Err(NsfError::TooShort);
        }
        let version = bytes[5];
        let total_songs = bytes[6];
        if total_songs == 0 {
            return Err(NsfError::InvalidSongCount);
        }
        let starting_song = bytes[7].clamp(1, total_songs);
        let load_addr = u16::from_le_bytes([bytes[8], bytes[9]]);
        let init_addr = u16::from_le_bytes([bytes[10], bytes[11]]);
        let play_addr = u16::from_le_bytes([bytes[12], bytes[13]]);
        let expansions = ExpansionFlags::from_bits(bytes[0x7B]);
        let min_load = if expansions.contains(ExpansionFlags::FDS) {
            0x6000
        } else {
            0x8000
        };
        if load_addr < min_load {
            return Err(NsfError::InvalidLoadAddress);
        }

        let ntsc_speed_us = u16::from_le_bytes([bytes[0x6E], bytes[0x6F]]);
        let pal_speed_us = u16::from_le_bytes([bytes[0x78], bytes[0x79]]);
        let mut bank_init = [0u8; 8];
        bank_init.copy_from_slice(&bytes[0x70..0x78]);
        let region_bits = bytes[0x7A];
        let region = if (region_bits & 0x03) == 0x01 {
            Region::Pal
        } else {
            Region::Ntsc
        };

        // Trim trailing NULs from 32-byte ASCII metadata fields.
        let trim_nul = |slice: &'a [u8]| -> &'a [u8] {
            let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
            &slice[..end]
        };

        Ok(Self {
            version,
            total_songs,
            starting_song,
            load_addr,
            init_addr,
            play_addr,
            title: trim_nul(&bytes[0x0E..0x2E]),
            artist: trim_nul(&bytes[0x2E..0x4E]),
            copyright: trim_nul(&bytes[0x4E..0x6E]),
            ntsc_speed_us: if ntsc_speed_us == 0 {
                16_639
            } else {
                ntsc_speed_us
            },
            pal_speed_us: if pal_speed_us == 0 {
                19_997
            } else {
                pal_speed_us
            },
            bank_init,
            region,
            expansions,
            data: &bytes[128..],
        })
    }

    fn parse_nsfe(bytes: &'a [u8]) -> Result<Self, NsfError> {
        let mut pos = 4usize;
        let mut info: Option<&'a [u8]> = None;
        let mut data: Option<&'a [u8]> = None;
        let mut bank_init = [0u8; 8];
        let mut ntsc_speed_us = 16_639u16;
        let mut pal_speed_us = 19_997u16;
        let mut title: &'a [u8] = b"";
        let mut artist: &'a [u8] = b"";
        let mut copyright: &'a [u8] = b"";

        while pos + 8 <= bytes.len() {
            let len =
                u32::from_le_bytes([bytes[pos], bytes[pos + 1], bytes[pos + 2], bytes[pos + 3]])
                    as usize;
            let tag = &bytes[pos + 4..pos + 8];
            pos += 8;
            if pos.saturating_add(len) > bytes.len() {
                return Err(NsfError::TooShort);
            }
            let chunk = &bytes[pos..pos + len];
            pos += len;

            match tag {
                b"INFO" => info = Some(chunk),
                b"DATA" => data = Some(chunk),
                b"BANK" => {
                    let n = chunk.len().min(8);
                    bank_init[..n].copy_from_slice(&chunk[..n]);
                }
                b"RATE" => {
                    if chunk.len() >= 2 {
                        ntsc_speed_us = u16::from_le_bytes([chunk[0], chunk[1]]);
                    }
                    if chunk.len() >= 4 {
                        pal_speed_us = u16::from_le_bytes([chunk[2], chunk[3]]);
                    }
                }
                b"auth" => {
                    let mut parts = chunk.split(|&b| b == 0);
                    title = parts.next().unwrap_or(b"");
                    artist = parts.next().unwrap_or(b"");
                    copyright = parts.next().unwrap_or(b"");
                }
                b"NEND" => break,
                _ => {}
            }
        }

        let info = info.ok_or(NsfError::MissingChunk)?;
        let data = data.ok_or(NsfError::MissingChunk)?;
        if info.len() < 8 {
            return Err(NsfError::TooShort);
        }
        let load_addr = u16::from_le_bytes([info[0], info[1]]);
        let init_addr = u16::from_le_bytes([info[2], info[3]]);
        let play_addr = u16::from_le_bytes([info[4], info[5]]);
        let region = if (info[6] & 0x03) == 0x01 {
            Region::Pal
        } else {
            Region::Ntsc
        };
        let expansions = ExpansionFlags::from_bits(info[7]);
        let total_songs = info.get(8).copied().unwrap_or(1);
        if total_songs == 0 {
            return Err(NsfError::InvalidSongCount);
        }
        let starting_song = info
            .get(9)
            .copied()
            .unwrap_or(0)
            .saturating_add(1)
            .min(total_songs);
        let min_load = if expansions.contains(ExpansionFlags::FDS) {
            0x6000
        } else {
            0x8000
        };
        if load_addr < min_load {
            return Err(NsfError::InvalidLoadAddress);
        }

        Ok(Self {
            version: 1,
            total_songs,
            starting_song,
            load_addr,
            init_addr,
            play_addr,
            title,
            artist,
            copyright,
            ntsc_speed_us: if ntsc_speed_us == 0 {
                16_639
            } else {
                ntsc_speed_us
            },
            pal_speed_us: if pal_speed_us == 0 {
                19_997
            } else {
                pal_speed_us
            },
            bank_init,
            region,
            expansions,
            data,
        })
    }

    /// Whether bankswitching is active (`bank_init != [0; 8]`).
    pub fn is_bankswitched(&self) -> bool {
        self.bank_init.iter().any(|&b| b != 0)
    }

    /// CPU cycles between `PLAY` calls for the selected region.
    pub fn play_period_cycles(&self) -> u32 {
        let clock = u64::from(self.region.cpu_clock_hz());
        let speed_us = match self.region {
            Region::Pal => u64::from(self.pal_speed_us),
            Region::Ntsc | Region::Dendy => u64::from(self.ntsc_speed_us),
        };
        ((clock * speed_us + 500_000) / 1_000_000).max(1000) as u32
    }
}

/// Memory map + APU bus owned by [`NsfPlayer`].
struct NsfBus<'a> {
    ram: [u8; 2048],
    wram: [u8; 8192],
    fds_ram: [u8; 32_768], // $6000..=$DFFF writable RAM when FDS is active
    banks: [u8; 8],        // 4 KiB banks for $8000..=$FFFF
    fds_banks: [u8; 2],    // 4 KiB banks for $6000..=$7FFF (FDS)
    bankswitched: bool,
    fds_enabled: bool,
    load_addr: u16,
    rom: &'a [u8],
    trampoline: [u8; 8], // $3F00: JSR init; KIL | $3F04: JSR play; KIL
    open_bus: u8,
    apu: Rp2a03,
}

impl<'a> NsfBus<'a> {
    #[inline]
    fn read_prg_byte(&self, addr: u16) -> u8 {
        if self.fds_enabled && (0x6000..=0xDFFF).contains(&addr) {
            return self.fds_ram[usize::from(addr - 0x6000)];
        }
        if self.bankswitched {
            if addr >= 0x8000 {
                let bank = usize::from(self.banks[usize::from((addr - 0x8000) >> 12)]);
                let padding = usize::from(self.load_addr & 0x0FFF);
                let rom_off = bank * 4096 + usize::from(addr & 0x0FFF);
                if rom_off < padding {
                    0
                } else {
                    self.rom.get(rom_off - padding).copied().unwrap_or(0)
                }
            } else {
                0
            }
        } else if addr >= self.load_addr {
            let off = usize::from(addr - self.load_addr);
            self.rom.get(off).copied().unwrap_or(0)
        } else {
            0
        }
    }

    fn load_fds_bank(&mut self, slot: usize, bank: u8) {
        let padding = usize::from(self.load_addr & 0x0FFF);
        let dst_base = slot * 4096;
        for i in 0..4096usize {
            let rom_off = usize::from(bank) * 4096 + i;
            let b = if rom_off < padding {
                0
            } else {
                self.rom.get(rom_off - padding).copied().unwrap_or(0)
            };
            self.fds_ram[dst_base + i] = b;
        }
    }

    #[inline]
    fn render_span_into_blip(&mut self, cycles: u32, cyc_off: u32, block: &mut BlipBlock) {
        let fds_enabled = self.fds_enabled;
        let bankswitched = self.bankswitched;
        let load_addr = self.load_addr;
        let banks = self.banks;
        let rom = self.rom;
        let fds_ram = &self.fds_ram;
        let mut dma_read = |dma_addr: u16| -> u8 {
            if fds_enabled && (0x6000..=0xDFFF).contains(&dma_addr) {
                fds_ram[usize::from(dma_addr - 0x6000)]
            } else if bankswitched && dma_addr >= 0x8000 {
                let bank = usize::from(banks[usize::from((dma_addr - 0x8000) >> 12)]);
                let padding = usize::from(load_addr & 0x0FFF);
                let rom_off = bank * 4096 + usize::from(dma_addr & 0x0FFF);
                if rom_off < padding {
                    0
                } else {
                    rom.get(rom_off - padding).copied().unwrap_or(0)
                }
            } else if dma_addr >= load_addr {
                rom.get(usize::from(dma_addr - load_addr))
                    .copied()
                    .unwrap_or(0)
            } else {
                0
            }
        };
        self.apu
            .render_span_into_blip(cycles, cyc_off, block, &mut dma_read);
    }
}

/// Lazy-syncing 6502 bus wrapper used during `PLAY` execution: accumulates CPU
/// cycles and flushes the APU + expansion chips to the exact CPU cycle right
/// before any APU/expansion register access or bankswitch.
struct NsfBlockBus<'b, 'a> {
    bus: &'b mut NsfBus<'a>,
    block: &'b mut BlipBlock,
    cyc_off: u32,
    pending: u32,
}

impl NsfBlockBus<'_, '_> {
    #[inline(always)]
    fn flush(&mut self) {
        if self.pending > 0 {
            self.bus
                .render_span_into_blip(self.pending, self.cyc_off, self.block);
            self.cyc_off += self.pending;
            self.pending = 0;
        }
    }
}

impl Bus6502 for NsfBlockBus<'_, '_> {
    #[inline(always)]
    fn read(&mut self, addr: u16) -> u8 {
        if (0x4000..=0x5FFF).contains(&addr) {
            self.flush();
        }
        self.bus.read(addr)
    }

    #[inline(always)]
    fn write(&mut self, addr: u16, val: u8) {
        if (0x4000..=0x4017).contains(&addr)
            || (0x5FF6..=0x5FFF).contains(&addr)
            || (!self.bus.apu.expansions.flags.is_empty() && addr >= 0x4000)
        {
            self.flush();
        }
        self.bus.write(addr, val);
    }
}

impl Bus6502 for NsfBus<'_> {
    #[inline]
    fn read(&mut self, addr: u16) -> u8 {
        let val = match addr {
            0x0000..=0x1FFF => self.ram[usize::from(addr & 0x07FF)],
            0x3F00..=0x3F07 => self.trampoline[usize::from(addr - 0x3F00)],
            0x4015 => self.apu.read_status(self.open_bus),
            0x4000..=0x5FFF => {
                if let Some(v) = self.apu.read_expansion(addr) {
                    v
                } else {
                    self.open_bus
                }
            }
            0x6000..=0x7FFF => {
                if self.fds_enabled {
                    self.fds_ram[usize::from(addr - 0x6000)]
                } else {
                    self.wram[usize::from(addr - 0x6000)]
                }
            }
            0x8000..=0xFFFF => self.read_prg_byte(addr),
            _ => self.open_bus,
        };
        self.open_bus = val;
        val
    }

    #[inline]
    fn write(&mut self, addr: u16, val: u8) {
        self.open_bus = val;
        match addr {
            0x0000..=0x1FFF => self.ram[usize::from(addr & 0x07FF)] = val,
            0x4000..=0x4017 => {
                // DMC DMA reads must see the bankswitched PRG / FDS RAM map!
                let fds_enabled = self.fds_enabled;
                let bankswitched = self.bankswitched;
                let load_addr = self.load_addr;
                let banks = self.banks;
                let rom = self.rom;
                let fds_ram = &self.fds_ram;
                let mut dma_read = |dma_addr: u16| -> u8 {
                    if fds_enabled && (0x6000..=0xDFFF).contains(&dma_addr) {
                        fds_ram[usize::from(dma_addr - 0x6000)]
                    } else if bankswitched && dma_addr >= 0x8000 {
                        let bank = usize::from(banks[usize::from((dma_addr - 0x8000) >> 12)]);
                        let padding = usize::from(load_addr & 0x0FFF);
                        let rom_off = bank * 4096 + usize::from(dma_addr & 0x0FFF);
                        if rom_off < padding {
                            0
                        } else {
                            rom.get(rom_off - padding).copied().unwrap_or(0)
                        }
                    } else if dma_addr >= load_addr {
                        rom.get(usize::from(dma_addr - load_addr))
                            .copied()
                            .unwrap_or(0)
                    } else {
                        0
                    }
                };
                self.apu.write_register_with_dma(addr, val, &mut dma_read);
            }
            0x5FF6 | 0x5FF7 => {
                if self.fds_enabled {
                    let slot = usize::from(addr - 0x5FF6);
                    self.fds_banks[slot] = val;
                    if self.bankswitched {
                        self.load_fds_bank(slot, val);
                    }
                }
            }
            0x5FF8..=0x5FFF => {
                let slot = usize::from(addr - 0x5FF8);
                self.banks[slot] = val;
                if self.fds_enabled && slot < 6 && self.bankswitched {
                    self.load_fds_bank(slot + 2, val);
                }
            }
            0x6000..=0x7FFF => {
                if self.fds_enabled {
                    self.fds_ram[usize::from(addr - 0x6000)] = val;
                } else {
                    self.wram[usize::from(addr - 0x6000)] = val;
                }
            }
            0x8000..=0xDFFF if self.fds_enabled => {
                self.fds_ram[usize::from(addr - 0x6000)] = val;
                let _ = self.apu.write_expansion(addr, val);
            }
            _ => {
                let _ = self.apu.write_expansion(addr, val);
            }
        }
    }
}

/// Complete `#![no_std]` zero-allocation `.nsf` / `.nsfe` player combining
/// [`Cpu6502`] and [`Rp2a03`] (with all 6 Famicom expansion audio chips).
pub struct NsfPlayer<'a> {
    file: NsfFile<'a>,
    cpu: Cpu6502,
    bus: NsfBus<'a>,
    play_period_cycles: u32,
    cycles_until_play: u32,
    current_track: u8, // 0-based
}

impl<'a> NsfPlayer<'a> {
    /// Parses `bytes` (`.nsf` or `.nsfe`) and initializes the starting track.
    pub fn from_bytes(bytes: &'a [u8]) -> Result<Self, NsfError> {
        let file = NsfFile::parse(bytes)?;
        Ok(Self::from_file(file))
    }

    /// Creates a player from a pre-parsed [`NsfFile`] and initializes its starting track.
    pub fn from_file(file: NsfFile<'a>) -> Self {
        let fds_enabled = file.expansions.contains(ExpansionFlags::FDS);
        let bankswitched = file.is_bankswitched();
        let [ilo, ihi] = file.init_addr.to_le_bytes();
        let [plo, phi] = file.play_addr.to_le_bytes();
        let trampoline = [0x20, ilo, ihi, 0x02, 0x20, plo, phi, 0x02];
        let apu = Rp2a03::new(file.region).with_expansions(file.expansions);
        let play_period_cycles = file.play_period_cycles();

        let mut player = Self {
            file,
            cpu: Cpu6502::new(),
            bus: NsfBus {
                ram: [0; 2048],
                wram: [0; 8192],
                fds_ram: [0; 32_768],
                banks: file.bank_init,
                fds_banks: [file.bank_init[6], file.bank_init[7]],
                bankswitched,
                fds_enabled,
                load_addr: file.load_addr,
                rom: file.data,
                trampoline,
                open_bus: 0,
                apu,
            },
            play_period_cycles,
            cycles_until_play: play_period_cycles,
            current_track: file.starting_song.saturating_sub(1),
        };
        player.select_track(player.current_track);
        player
    }

    /// Parsed `.nsf` / `.nsfe` metadata header.
    pub fn file(&self) -> &NsfFile<'a> {
        &self.file
    }

    /// Active 0-based track index.
    pub fn current_track(&self) -> u8 {
        self.current_track
    }

    /// Immutable reference to the underlying [`Rp2a03`] synthesizer.
    pub fn apu(&self) -> &Rp2a03 {
        &self.bus.apu
    }

    /// Mutable reference to the underlying [`Rp2a03`] synthesizer (for filters,
    /// resampling mode, mute masks, etc.).
    pub fn apu_mut(&mut self) -> &mut Rp2a03 {
        &mut self.bus.apu
    }

    /// Selects and initializes 0-based `track` (clamped to `0..total_songs`).
    pub fn select_track(&mut self, track: u8) {
        let idx = track.min(self.file.total_songs.saturating_sub(1));
        self.current_track = idx;

        // Clear RAM & WRAM, reset banks, FDS RAM, CPU, and APU per NSF spec.
        self.bus.ram.fill(0);
        self.bus.wram.fill(0);
        self.bus.fds_ram.fill(0);
        self.bus.banks = self.file.bank_init;
        self.bus.fds_banks = [self.file.bank_init[6], self.file.bank_init[7]];
        if self.bus.fds_enabled {
            if self.bus.bankswitched {
                self.bus.load_fds_bank(0, self.bus.fds_banks[0]);
                self.bus.load_fds_bank(1, self.bus.fds_banks[1]);
                for slot in 0..6 {
                    self.bus.load_fds_bank(slot + 2, self.bus.banks[slot]);
                }
            } else {
                let start = usize::from(self.file.load_addr.saturating_sub(0x6000));
                let copy_len = self.file.data.len().min(32_768usize.saturating_sub(start));
                self.bus.fds_ram[start..start + copy_len]
                    .copy_from_slice(&self.file.data[..copy_len]);
            }
        }

        self.bus.apu.reset();
        let mut zero_dma = |_: u16| 0u8;
        for reg in 0x4000..=0x4013u16 {
            self.bus.apu.write_register_with_dma(reg, 0, &mut zero_dma);
        }
        self.bus
            .apu
            .write_register_with_dma(0x4015, 0x00, &mut zero_dma);
        self.bus
            .apu
            .write_register_with_dma(0x4015, 0x0F, &mut zero_dma);
        self.bus
            .apu
            .write_register_with_dma(0x4017, 0x40, &mut zero_dma);

        // Execute INIT routine (bounded to 1,000,000 cycles for safety).
        self.cpu = Cpu6502::new();
        self.cpu.a = idx;
        self.cpu.x = if self.file.region == Region::Pal {
            1
        } else {
            0
        };
        self.cpu.y = 0;
        self.cpu.sp = 0xFD;
        self.cpu.p = FLAG_U | FLAG_I;
        self.cpu.pc = 0x3F00;
        self.cpu.jammed = false;

        let mut budget = 1_000_000u32;
        while !self.cpu.jammed && budget > 0 {
            let cyc = self.cpu.step(&mut self.bus);
            budget = budget.saturating_sub(cyc);
        }
        self.cycles_until_play = self.play_period_cycles;
    }

    #[inline]
    fn start_play_frame(&mut self) {
        self.cpu.sp = 0xFD;
        self.cpu.pc = 0x3F04;
        self.cpu.jammed = false;
    }

    /// Runs the 6502 + APU + expansion chips for `cycles` CPU cycles, feeding
    /// the resampler cleanly and emitting host samples whenever ready.
    fn run_cycles_for_sample<F: FnMut(f32)>(
        &mut self,
        mut cycles: u32,
        rate_hz: u32,
        emit: &mut F,
    ) {
        while cycles > 0 {
            if self.cycles_until_play == 0 {
                self.cycles_until_play = self.play_period_cycles;
                self.start_play_frame();
            }

            let step = if !self.cpu.jammed {
                let c = self.cpu.step(&mut self.bus);
                let stall = self.bus.apu.take_dmc_stall_cycles();
                (c + stall).min(cycles)
            } else {
                // CPU returned from PLAY (`RTS` -> `KIL`): fast-forward straight
                // to the next PLAY boundary or requested cycle count!
                cycles.min(self.cycles_until_play)
            };

            self.cycles_until_play = self.cycles_until_play.saturating_sub(step);
            cycles -= step;

            // Step APU + expansions + BLEP with DMC DMA wired to our bankswitched map!
            let fds_enabled = self.bus.fds_enabled;
            let bankswitched = self.bus.bankswitched;
            let load_addr = self.bus.load_addr;
            let banks = self.bus.banks;
            let rom = self.bus.rom;
            let fds_ram = &self.bus.fds_ram;
            let mut dma_read = |dma_addr: u16| -> u8 {
                if fds_enabled && (0x6000..=0xDFFF).contains(&dma_addr) {
                    fds_ram[usize::from(dma_addr - 0x6000)]
                } else if bankswitched && dma_addr >= 0x8000 {
                    let bank = usize::from(banks[usize::from((dma_addr - 0x8000) >> 12)]);
                    let padding = usize::from(load_addr & 0x0FFF);
                    let rom_off = bank * 4096 + usize::from(dma_addr & 0x0FFF);
                    if rom_off < padding {
                        0
                    } else {
                        rom.get(rom_off - padding).copied().unwrap_or(0)
                    }
                } else if dma_addr >= load_addr {
                    rom.get(usize::from(dma_addr - load_addr))
                        .copied()
                        .unwrap_or(0)
                } else {
                    0
                }
            };
            self.bus
                .apu
                .advance_and_emit(step, rate_hz, &mut dma_read, emit);
        }
    }

    /// Runs 6502 + APU + expansions across a full `BlipBlock` of `block_cycles`
    /// CPU cycles with lazy-synced `PLAY` execution and O(1) idle jumps.
    fn run_block_blip(&mut self, block_cycles: u32, block: &mut BlipBlock) {
        let mut rem = block_cycles;
        let mut cyc_off = 0u32;
        while rem > 0 {
            if self.cycles_until_play == 0 {
                self.cycles_until_play = self.play_period_cycles;
                self.start_play_frame();
            }
            let limit = rem.min(self.cycles_until_play);
            if self.cpu.jammed {
                self.bus.render_span_into_blip(limit, cyc_off, block);
                self.cycles_until_play -= limit;
                cyc_off += limit;
                rem -= limit;
            } else {
                let mut active = NsfBlockBus {
                    bus: &mut self.bus,
                    block,
                    cyc_off,
                    pending: 0,
                };
                let mut ran = 0u32;
                while !self.cpu.jammed && ran < limit {
                    let c = self.cpu.step(&mut active);
                    let stall = active.bus.apu.take_dmc_stall_cycles();
                    let step = (c + stall).min(limit - ran);
                    active.pending += step;
                    ran += step;
                }
                active.flush();
                cyc_off = active.cyc_off;
                self.cycles_until_play -= ran;
                rem -= ran;
            }
        }
    }

    /// Renders `out.len()` mono `f32` audio samples at `sample_rate_hz`.
    pub fn render_mono_f32(&mut self, sample_rate_hz: u32, out: &mut [f32]) {
        let rate = sample_rate_hz.max(1);
        self.bus.apu.prepare_filter(rate);
        let clock_hz = self.bus.apu.clock_hz;
        if self.bus.apu.resampler.mode == ResampleMode::BandLimited && rate <= clock_hz {
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let (block_cycles, mut block) =
                    self.bus.apu.resampler.begin_blip_block(n, clock_hz, rate);
                self.run_block_blip(block_cycles, &mut block);
                self.bus
                    .apu
                    .resampler
                    .finish_blip_block(&block, block_cycles, clock_hz, rate);
                self.bus.apu.filter.drain_blip_mono_f32(
                    &block.buf,
                    block.has_deltas,
                    &mut self.bus.apu.resampler.integrator,
                    &mut out[pos..pos + n],
                );
                pos += n;
            }
            return;
        }

        let mut idx = 0usize;
        while idx < out.len() {
            let need = self.bus.apu.cycles_until_host_sample(rate).max(1);
            let mut emit = |sample: f32| {
                if idx < out.len() {
                    out[idx] = sample;
                    idx += 1;
                }
            };
            self.run_cycles_for_sample(need, rate, &mut emit);
        }
    }

    /// Renders `out.len()` stereo `f32` frames at `sample_rate_hz`.
    pub fn render_stereo_f32(&mut self, sample_rate_hz: u32, out: &mut [[f32; 2]]) {
        let rate = sample_rate_hz.max(1);
        self.bus.apu.prepare_filter(rate);
        let clock_hz = self.bus.apu.clock_hz;
        if self.bus.apu.resampler.mode == ResampleMode::BandLimited && rate <= clock_hz {
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let (block_cycles, mut block) =
                    self.bus.apu.resampler.begin_blip_block(n, clock_hz, rate);
                self.run_block_blip(block_cycles, &mut block);
                self.bus
                    .apu
                    .resampler
                    .finish_blip_block(&block, block_cycles, clock_hz, rate);
                self.bus.apu.filter.drain_blip_stereo_f32(
                    &block.buf,
                    block.has_deltas,
                    &mut self.bus.apu.resampler.integrator,
                    &mut out[pos..pos + n],
                );
                pos += n;
            }
            return;
        }

        let mut idx = 0usize;
        while idx < out.len() {
            let need = self.bus.apu.cycles_until_host_sample(rate).max(1);
            let mut emit = |sample: f32| {
                if idx < out.len() {
                    out[idx] = [sample, sample];
                    idx += 1;
                }
            };
            self.run_cycles_for_sample(need, rate, &mut emit);
        }
    }

    /// Renders `out.len()` stereo `i16` PCM frames at `sample_rate_hz`.
    pub fn render_stereo_i16(&mut self, sample_rate_hz: u32, out: &mut [[i16; 2]]) {
        let rate = sample_rate_hz.max(1);
        self.bus.apu.prepare_filter(rate);
        let clock_hz = self.bus.apu.clock_hz;
        if self.bus.apu.resampler.mode == ResampleMode::BandLimited && rate <= clock_hz {
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let (block_cycles, mut block) =
                    self.bus.apu.resampler.begin_blip_block(n, clock_hz, rate);
                self.run_block_blip(block_cycles, &mut block);
                self.bus
                    .apu
                    .resampler
                    .finish_blip_block(&block, block_cycles, clock_hz, rate);
                self.bus.apu.filter.drain_blip_stereo_i16(
                    &block.buf,
                    block.has_deltas,
                    &mut self.bus.apu.resampler.integrator,
                    &mut out[pos..pos + n],
                );
                pos += n;
            }
            return;
        }

        let mut idx = 0usize;
        while idx < out.len() {
            let need = self.bus.apu.cycles_until_host_sample(rate).max(1);
            let mut emit = |sample: f32| {
                if idx < out.len() {
                    let s = (sample * 32_767.0).clamp(-32_768.0, 32_767.0) as i16;
                    out[idx] = [s, s];
                    idx += 1;
                }
            };
            self.run_cycles_for_sample(need, rate, &mut emit);
        }
    }
}
