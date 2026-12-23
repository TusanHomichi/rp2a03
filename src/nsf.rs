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

/// A single CPU write to an RP2A03 APU register (`$4000..=$4013`, `$4015`, or
/// `$4017`) recorded during an NSF `INIT` or `PLAY` routine.
///
/// Controller/OAM DMA registers (`$4014`, `$4016`) are excluded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ApuRegisterWrite {
    /// CPU register address (`$4000..=$4013`, `$4015`, or `$4017`).
    pub addr: u16,
    /// Byte value written to `addr`.
    pub value: u8,
    /// Instruction-start 6502 CPU cycle offset within the current `INIT` or
    /// `PLAY` call (including trampoline JSR and any preceding DMC DMA stalls).
    pub cycle: u32,
}

/// Execution summary returned by [`NsfPlayer::select_track_traced`] and
/// [`NsfPlayer::step_play_frame_traced`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NsfRoutineStats {
    /// Total 6502 CPU cycles executed (including trampoline JSR/RTS/sentinel
    /// cycles and any active DMC DMA stall cycles incurred during the routine).
    pub cycles: u32,
    /// Number of NSF bank-switch writes (`$5FF6..=$5FFF`) executed by the
    /// routine.
    pub bank_switches: u32,
    /// `true` only if the routine returned cleanly via `RTS` to the expected
    /// NSF trampoline sentinel within the inclusive `max_cycles` budget.
    /// Unexpected `KIL`/`JAM` opcodes inside driver code report `false`.
    pub returned: bool,
}

/// PC immediately after the `$3F03` `INIT` trampoline sentinel (`KIL` opcode `0x02`).
const INIT_RETURN_PC: u16 = 0x3F04;
/// PC immediately after the `$3F07` `PLAY` trampoline sentinel (`KIL` opcode `0x02`).
const PLAY_RETURN_PC: u16 = 0x3F08;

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
    ///
    /// Per the NESdev NSF specification, the historical sentinel rates
    /// `16_666` / `16_667` µs (`$411A` / `$411B`, NTSC) and `20_000` µs
    /// (`$4E20`, PAL) represent standard PPU NMI frame timing (`60.0988 Hz` =
    /// `29_781` NTSC CPU cycles; `50.0070 Hz` = `33_248` PAL CPU cycles), while
    /// non-standard driver rates (e.g. 120 Hz / 240 Hz) are honored verbatim.
    pub fn play_period_cycles(&self) -> u32 {
        match self.region {
            Region::Pal if matches!(self.pal_speed_us, 19_997 | 20_000) => 33_248,
            Region::Ntsc if matches!(self.ntsc_speed_us, 16_639 | 16_640 | 16_666 | 16_667) => {
                29_781
            }
            _ => {
                let clock = u64::from(self.region.cpu_clock_hz());
                let speed_us = match self.region {
                    Region::Pal => u64::from(self.pal_speed_us),
                    Region::Ntsc | Region::Dendy => u64::from(self.ntsc_speed_us),
                };
                ((clock * speed_us + 500_000) / 1_000_000).max(1000) as u32
            }
        }
    }
}

static ZERO_BANK: [u8; 4096] = [0u8; 4096];

#[inline]
fn copy_bank_bytes(rom: &[u8], load_addr: u16, dst: &mut [u8; 4096], bank: u8) {
    let padding = usize::from(load_addr & 0x0FFF);
    let bank_start = usize::from(bank) * 4096;
    if bank_start >= padding {
        let rom_start = bank_start - padding;
        if rom_start < rom.len() {
            let avail = (rom.len() - rom_start).min(4096);
            dst[..avail].copy_from_slice(&rom[rom_start..rom_start + avail]);
            if avail < 4096 {
                dst[avail..4096].fill(0);
            }
        } else {
            dst.fill(0);
        }
    } else {
        let lead_zeros = (padding - bank_start).min(4096);
        dst[..lead_zeros].fill(0);
        let rem = 4096 - lead_zeros;
        let avail = rom.len().min(rem);
        dst[lead_zeros..lead_zeros + avail].copy_from_slice(&rom[..avail]);
        if lead_zeros + avail < 4096 {
            dst[lead_zeros + avail..4096].fill(0);
        }
    }
}

/// Memory map + APU bus owned by [`NsfPlayer`].
///
/// Maps `$6000..=$7FFF` into `wram` (both regular WRAM and FDS `$6000..=$7FFF`)
/// and `$8000..=$FFFF` via zero-copy 4 KiB ROM bank pointers (`prg_banks`) for
/// O(1) bankswitches with fallback to `prg_mem` for partial edge banks and
/// writable FDS `$8000..=$DFFF`.
struct NsfBus<'a> {
    ram: [u8; 2048],
    wram: [u8; 8192], // $6000..=$7FFF (regular WRAM or FDS RAM)
    prg_banks: [Option<&'a [u8; 4096]>; 8], // zero-copy 4 KiB PRG views ($8000..=$FFFF)
    prg_mem: [[u8; 4096]; 8], // fallback for edge banks & FDS writable $8000..=$DFFF
    banks: [u8; 8],   // 4 KiB banks for $8000..=$FFFF
    fds_banks: [u8; 2], // 4 KiB banks for $6000..=$7FFF (FDS)
    bankswitched: bool,
    fds_enabled: bool,
    load_addr: u16,
    rom: &'a [u8],
    trampoline: [u8; 8], // $3F00: JSR init; KIL | $3F04: JSR play; KIL
    open_bus: u8,
    apu: Rp2a03,
}

impl<'a> NsfBus<'a> {
    #[cold]
    #[inline(never)]
    fn read_prg_fallback(&self, slot: usize, off: usize) -> u8 {
        self.prg_mem[slot][off]
    }

    #[inline(always)]
    fn read_prg(&self, addr: u16) -> u8 {
        let slot = usize::from((addr >> 12) & 7);
        let off = usize::from(addr & 0x0FFF);
        if let Some(bank) = self.prg_banks[slot] {
            bank[off]
        } else {
            self.read_prg_fallback(slot, off)
        }
    }

    #[inline]
    fn map_prg_bank(&mut self, slot: usize, bank: u8) {
        let padding = usize::from(self.load_addr & 0x0FFF);
        let bank_start = usize::from(bank) * 4096;
        if bank_start >= padding {
            let rom_start = bank_start - padding;
            if let Some(slice) = self.rom.get(rom_start..rom_start + 4096) {
                if let Ok(arr) = <&[u8; 4096]>::try_from(slice) {
                    self.prg_banks[slot] = Some(arr);
                    return;
                }
            } else if rom_start >= self.rom.len() {
                self.prg_banks[slot] = Some(&ZERO_BANK);
                return;
            }
        }
        copy_bank_bytes(self.rom, self.load_addr, &mut self.prg_mem[slot], bank);
        self.prg_banks[slot] = None;
    }

    #[inline]
    fn load_wram_bank(&mut self, slot: usize, bank: u8) {
        let dst: &mut [u8; 4096] = (&mut self.wram[slot * 4096..(slot + 1) * 4096])
            .try_into()
            .expect("4 KiB WRAM bank");
        copy_bank_bytes(self.rom, self.load_addr, dst, bank);
    }

    #[inline]
    fn render_apu_only_into_blip(&mut self, cycles: u32, cyc_off: u32, block: &mut BlipBlock) {
        let prg_banks = self.prg_banks;
        let prg_mem = &self.prg_mem;
        let mut dma_read = |dma_addr: u16| -> u8 {
            let slot = usize::from((dma_addr >> 12) & 7);
            let off = usize::from(dma_addr & 0x0FFF);
            if let Some(bank) = prg_banks[slot] {
                bank[off]
            } else {
                prg_mem[slot][off]
            }
        };
        self.apu
            .render_apu_only_into_blip(cycles, cyc_off, block, &mut dma_read);
    }

    #[inline]
    fn render_exp_only_into_blip(&mut self, cycles: u32, cyc_off: u32, block: &mut BlipBlock) {
        self.apu.render_exp_only_into_blip(cycles, cyc_off, block);
    }

    #[inline]
    fn render_span_into_blip(&mut self, cycles: u32, cyc_off: u32, block: &mut BlipBlock) {
        self.render_apu_only_into_blip(cycles, cyc_off, block);
        self.render_exp_only_into_blip(cycles, cyc_off, block);
    }
}

/// Per-chip lazy-syncing 6502 bus wrapper used during `PLAY` execution:
/// maintains independent sync cursors for the core 2A03 APU and enabled
/// expansion chips, skipping flushes completely on register-address latches
/// (`$9010`, `$C000..=$DFFF`, `$F800..=$FFFF`) and flushing only the touched
/// subsystem right before a register read/write.
struct NsfBlockBus<'b, 'a> {
    bus: &'b mut NsfBus<'a>,
    block: &'b mut BlipBlock,
    code_bank: &'a [u8; 4096],
    code_base: u16, // 4 KiB aligned PC base ($8000..=$F000), or NO_CODE_BANK
    apu_cyc: u32,
    exp_cyc: u32,
    cpu_cyc: u32,
    end_cyc: u32,
    exp_bits: u8,
}

/// "No bank cached". It can't be 0: that is the base of the RAM page, so a driver running from
/// RAM would match it and fetch `ZERO_BANK`. Nothing runs from the I/O page.
const NO_CODE_BANK: u16 = 0x4000;

impl NsfBlockBus<'_, '_> {
    #[cold]
    #[inline(never)]
    fn flush_apu(&mut self) {
        let target = self.cpu_cyc.min(self.end_cyc);
        let dt = target.saturating_sub(self.apu_cyc);
        if dt > 0 {
            self.bus
                .render_apu_only_into_blip(dt, self.apu_cyc, self.block);
            self.apu_cyc = target;
            let stall = self.bus.apu.take_dmc_stall_cycles();
            if stall != 0 {
                self.cpu_cyc = (self.cpu_cyc + stall).min(self.end_cyc);
            }
        }
    }

    #[cold]
    #[inline(never)]
    fn flush_exp(&mut self) {
        let target = self.cpu_cyc.min(self.end_cyc);
        let dt = target.saturating_sub(self.exp_cyc);
        if dt > 0 {
            self.bus
                .render_exp_only_into_blip(dt, self.exp_cyc, self.block);
            self.exp_cyc = target;
        }
    }

    #[inline(always)]
    fn flush_all(&mut self) {
        if self.cpu_cyc > self.apu_cyc {
            self.flush_apu();
        }
        if self.cpu_cyc > self.exp_cyc {
            self.flush_exp();
        }
    }

    #[cold]
    #[inline(never)]
    fn read_io(&mut self, addr: u16) -> u8 {
        if addr == 0x4015 {
            self.flush_apu();
        } else if self.exp_bits != 0 && (0x4000..=0x5FFF).contains(&addr) {
            self.flush_exp();
        }
        self.bus.read(addr)
    }

    #[cold]
    #[inline(never)]
    fn write_io(&mut self, addr: u16, val: u8) {
        if (0x4000..=0x4017).contains(&addr) {
            self.flush_apu();
            self.bus.write(addr, val);
            if addr == 0x4015 {
                let stall = self.bus.apu.take_dmc_stall_cycles();
                if stall != 0 {
                    self.cpu_cyc = (self.cpu_cyc + stall).min(self.end_cyc);
                }
            }
            return;
        }
        if (0x5FF6..=0x5FFF).contains(&addr) {
            // Bankswitch can only affect APU if DMC DMA is actively reading PRG!
            if !self.bus.apu.apu.dmc_dma_idle() {
                self.flush_apu();
            }
            self.bus.write(addr, val);
            // Invalidate cached 4 KiB code bank pointer so next fetch re-binds.
            self.code_base = NO_CODE_BANK;
            return;
        }
        if self.exp_bits != 0 && addr >= 0x4040 {
            let needs_exp_flush = ((self.exp_bits & ExpansionFlags::FDS.bits()) != 0
                && (0x4040..=0x408A).contains(&addr))
                || ((self.exp_bits & ExpansionFlags::N163.bits()) != 0
                    && (0x4800..=0x4FFF).contains(&addr))
                || ((self.exp_bits & ExpansionFlags::MMC5.bits()) != 0
                    && (0x5000..=0x5015).contains(&addr))
                || ((self.exp_bits & ExpansionFlags::VRC6.bits()) != 0
                    && (0x9000..=0xB002).contains(&addr))
                || ((self.exp_bits & ExpansionFlags::VRC7.bits()) != 0
                    && (addr == 0x9028 || addr == 0x9030))
                || ((self.exp_bits & ExpansionFlags::SUNSOFT_5B.bits()) != 0 && addr >= 0xE000);
            if needs_exp_flush {
                self.flush_exp();
            }
        }
        if self.bus.fds_enabled && (0x8000..=0xDFFF).contains(&addr) {
            self.code_base = NO_CODE_BANK;
        }
        self.bus.write(addr, val);
    }

    #[cold]
    #[inline(never)]
    fn fetch_code_miss(&mut self, pc: u16) -> u8 {
        if pc >= 0x8000 {
            let slot = usize::from((pc >> 12) & 7);
            if let Some(bank) = self.bus.prg_banks[slot] {
                self.code_bank = bank;
                self.code_base = pc & 0xF000;
                return bank[usize::from(pc & 0x0FFF)];
            }
            return self.bus.prg_mem[slot][usize::from(pc & 0x0FFF)];
        }
        if pc < 0x2000 {
            self.bus.ram[usize::from(pc & 0x07FF)]
        } else if pc >= 0x6000 {
            self.bus.wram[usize::from(pc & 0x1FFF)]
        } else {
            self.read_io(pc)
        }
    }

    #[cold]
    #[inline(never)]
    fn fetch_code_u16_miss(&mut self, pc: u16) -> u16 {
        let lo = self.fetch_code(pc);
        let hi = self.fetch_code(pc.wrapping_add(1));
        u16::from_le_bytes([lo, hi])
    }
}

impl Bus6502 for NsfBlockBus<'_, '_> {
    #[inline(always)]
    fn fetch_code(&mut self, pc: u16) -> u8 {
        let off = pc ^ self.code_base;
        if off < 0x1000 {
            self.code_bank[usize::from(off)]
        } else {
            self.fetch_code_miss(pc)
        }
    }

    #[inline(always)]
    fn fetch_code_u16(&mut self, pc: u16) -> u16 {
        let off = pc ^ self.code_base;
        if off < 0x0FFF {
            let idx = usize::from(off);
            u16::from_le_bytes([self.code_bank[idx], self.code_bank[idx + 1]])
        } else {
            self.fetch_code_u16_miss(pc)
        }
    }

    #[inline(always)]
    fn read_zp(&mut self, zp: u8) -> u8 {
        self.bus.ram[usize::from(zp)]
    }

    #[inline(always)]
    fn write_zp(&mut self, zp: u8, val: u8) {
        self.bus.ram[usize::from(zp)] = val;
    }

    #[inline(always)]
    fn read_stack(&mut self, sp: u8) -> u8 {
        self.bus.ram[0x0100 | usize::from(sp)]
    }

    #[inline(always)]
    fn write_stack(&mut self, sp: u8, val: u8) {
        self.bus.ram[0x0100 | usize::from(sp)] = val;
    }

    #[inline(always)]
    fn on_cycles(&mut self, cycles: u32) -> u32 {
        self.cpu_cyc += cycles;
        cycles
    }

    #[inline(always)]
    fn read(&mut self, addr: u16) -> u8 {
        if addr >= 0x8000 {
            self.bus.read_prg(addr)
        } else if addr < 0x2000 {
            self.bus.ram[usize::from(addr & 0x07FF)]
        } else if addr >= 0x6000 {
            self.bus.wram[usize::from(addr & 0x1FFF)]
        } else {
            self.read_io(addr)
        }
    }

    #[inline(always)]
    fn write(&mut self, addr: u16, val: u8) {
        if addr < 0x2000 {
            self.bus.ram[usize::from(addr & 0x07FF)] = val;
        } else if (0x6000..=0x7FFF).contains(&addr) {
            self.bus.wram[usize::from(addr & 0x1FFF)] = val;
        } else {
            self.write_io(addr, val);
        }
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
            0x6000..=0x7FFF => self.wram[usize::from(addr & 0x1FFF)],
            0x8000..=0xFFFF => self.read_prg(addr),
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
                if addr == 0x4015 {
                    let prg_banks = self.prg_banks;
                    let prg_mem = &self.prg_mem;
                    let mut dma_read = |dma_addr: u16| -> u8 {
                        let slot = usize::from((dma_addr >> 12) & 7);
                        let off = usize::from(dma_addr & 0x0FFF);
                        if let Some(bank) = prg_banks[slot] {
                            bank[off]
                        } else {
                            prg_mem[slot][off]
                        }
                    };
                    self.apu.write_register_with_dma(addr, val, &mut dma_read);
                } else {
                    let mut no_dma = |_: u16| 0u8;
                    self.apu.write_register_with_dma(addr, val, &mut no_dma);
                }
            }
            0x5FF6 | 0x5FF7 => {
                if self.fds_enabled {
                    let slot = usize::from(addr - 0x5FF6);
                    self.fds_banks[slot] = val;
                    if self.bankswitched {
                        self.load_wram_bank(slot, val);
                    }
                }
            }
            0x5FF8..=0x5FFF => {
                let slot = usize::from(addr - 0x5FF8);
                if self.bankswitched && (self.fds_enabled || self.banks[slot] != val) {
                    self.banks[slot] = val;
                    self.map_prg_bank(slot, val);
                } else {
                    self.banks[slot] = val;
                }
            }
            0x6000..=0x7FFF => self.wram[usize::from(addr & 0x1FFF)] = val,
            0x8000..=0xDFFF if self.fds_enabled => {
                let slot = usize::from((addr >> 12) & 7);
                if let Some(bank) = self.prg_banks[slot].take() {
                    // Copy-on-write: materialize ROM slot into writable FDS RAM on first write.
                    self.prg_mem[slot].copy_from_slice(bank);
                }
                self.prg_mem[slot][usize::from(addr & 0x0FFF)] = val;
                let _ = self.apu.write_expansion(addr, val);
            }
            _ => {
                let _ = self.apu.write_expansion(addr, val);
            }
        }
    }
}

impl<'a> NsfBus<'a> {
    #[inline]
    fn step_apu_cycles(&mut self, cycles: u32) {
        if cycles == 0 {
            return;
        }
        let prg_banks = self.prg_banks;
        let prg_mem = &self.prg_mem;
        let mut dma_read = |dma_addr: u16| -> u8 {
            let slot = usize::from((dma_addr >> 12) & 7);
            let off = usize::from(dma_addr & 0x0FFF);
            if let Some(bank) = prg_banks[slot] {
                bank[off]
            } else {
                prg_mem[slot][off]
            }
        };
        self.apu.step_cycles(cycles, &mut dma_read);
    }
}

struct TracingNsfBus<'a, 'b, F> {
    bus: &'b mut NsfBus<'a>,
    cycle: u32,
    bank_switches: u32,
    on_write: F,
}

impl<F: FnMut(ApuRegisterWrite)> Bus6502 for TracingNsfBus<'_, '_, F> {
    #[inline]
    fn read(&mut self, addr: u16) -> u8 {
        self.bus.read(addr)
    }

    #[inline]
    fn write(&mut self, addr: u16, val: u8) {
        match addr {
            0x4000..=0x4013 | 0x4015 | 0x4017 => {
                (self.on_write)(ApuRegisterWrite {
                    addr,
                    value: val,
                    cycle: self.cycle,
                });
            }
            0x5FF6 | 0x5FF7 if self.bus.fds_enabled && self.bus.bankswitched => {
                self.bank_switches = self.bank_switches.saturating_add(1);
            }
            0x5FF8..=0x5FFF if self.bus.bankswitched => {
                self.bank_switches = self.bank_switches.saturating_add(1);
            }
            _ => {}
        }
        self.bus.write(addr, val);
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

    /// Parses `bytes` (`.nsf` or `.nsfe`) without running `INIT`.
    ///
    /// Call [`Self::select_track`] or [`Self::select_track_traced`] before
    /// stepping `PLAY` or rendering audio. Useful for deterministic tracing
    /// harnesses that want to observe or enforce a cycle budget on `INIT`.
    pub fn from_bytes_uninit(bytes: &'a [u8]) -> Result<Self, NsfError> {
        let file = NsfFile::parse(bytes)?;
        Ok(Self::from_file_uninit(file))
    }

    /// Creates a player from a pre-parsed [`NsfFile`] without running `INIT`.
    ///
    /// Call [`Self::select_track`] or [`Self::select_track_traced`] before
    /// stepping `PLAY` or rendering audio.
    pub fn from_file_uninit(file: NsfFile<'a>) -> Self {
        let fds_enabled = file.expansions.contains(ExpansionFlags::FDS);
        let bankswitched = file.is_bankswitched();
        let [ilo, ihi] = file.init_addr.to_le_bytes();
        let [plo, phi] = file.play_addr.to_le_bytes();
        let trampoline = [0x20, ilo, ihi, 0x02, 0x20, plo, phi, 0x02];
        let apu = Rp2a03::new(file.region).with_expansions(file.expansions);
        let play_period_cycles = file.play_period_cycles();

        Self {
            file,
            cpu: Cpu6502::new(),
            bus: NsfBus {
                ram: [0; 2048],
                wram: [0; 8192],
                prg_banks: [None; 8],
                prg_mem: [[0; 4096]; 8],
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
        }
    }

    /// Creates a player from a pre-parsed [`NsfFile`] and initializes its starting track.
    pub fn from_file(file: NsfFile<'a>) -> Self {
        let mut player = Self::from_file_uninit(file);
        player.select_track(player.current_track);
        player
    }

    /// Parsed `.nsf` / `.nsfe` metadata header.
    pub const fn file(&self) -> &NsfFile<'a> {
        &self.file
    }

    /// Active 0-based track index.
    pub const fn current_track(&self) -> u8 {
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
        let _ = self.select_track_traced(track, 1_000_000, |_| {});
    }

    /// Selects and initializes 0-based `track` (clamped to `0..total_songs`),
    /// invoking `on_write` for every RP2A03 APU register write (`$4000..=$4013`,
    /// `$4015`, `$4017`) emitted by the soundtrack's `INIT` routine.
    ///
    /// Pre-`INIT` NSF specification register clearing (`$4000..=$4013 = 0`,
    /// `$4015 = $0F`, `$4017 = $40`) is not reported to `on_write`.
    pub fn select_track_traced<F: FnMut(ApuRegisterWrite)>(
        &mut self,
        track: u8,
        max_cycles: u32,
        on_write: F,
    ) -> NsfRoutineStats {
        let idx = track.min(self.file.total_songs.saturating_sub(1));
        self.current_track = idx;

        // Clear RAM & WRAM, reset banks, PRG view, CPU, and APU per NSF spec.
        self.bus.ram.fill(0);
        self.bus.wram.fill(0);
        self.bus.prg_banks = [None; 8];
        self.bus.banks = self.file.bank_init;
        self.bus.fds_banks = [self.file.bank_init[6], self.file.bank_init[7]];
        if self.bus.bankswitched {
            for slot in 0..8 {
                self.bus.map_prg_bank(slot, self.bus.banks[slot]);
            }
            if self.bus.fds_enabled {
                self.bus.load_wram_bank(0, self.bus.fds_banks[0]);
                self.bus.load_wram_bank(1, self.bus.fds_banks[1]);
            }
        } else {
            for bank in &mut self.bus.prg_mem {
                bank.fill(0);
            }
            if self.file.load_addr < 0x8000 {
                let start = usize::from(self.file.load_addr.saturating_sub(0x6000));
                let wram_len = self.file.data.len().min(8192usize.saturating_sub(start));
                self.bus.wram[start..start + wram_len].copy_from_slice(&self.file.data[..wram_len]);
                let rest = &self.file.data[wram_len..];
                let mut copied = 0usize;
                for dst_bank in &mut self.bus.prg_mem {
                    if copied >= rest.len() {
                        break;
                    }
                    let n = (rest.len() - copied).min(4096);
                    dst_bank[..n].copy_from_slice(&rest[copied..copied + n]);
                    copied += n;
                }
            } else {
                let start = usize::from(self.file.load_addr - 0x8000);
                let mut src_off = 0usize;
                for slot in 0..8 {
                    let slot_start = slot * 4096;
                    let slot_end = slot_start + 4096;
                    if slot_end <= start {
                        self.bus.prg_banks[slot] = Some(&ZERO_BANK);
                        continue;
                    }
                    let dst_off = start.saturating_sub(slot_start);
                    if src_off >= self.file.data.len() {
                        self.bus.prg_banks[slot] = Some(&ZERO_BANK);
                        continue;
                    }
                    let avail = (self.file.data.len() - src_off).min(4096 - dst_off);
                    if dst_off == 0
                        && avail == 4096
                        && let Ok(arr) =
                            <&[u8; 4096]>::try_from(&self.file.data[src_off..src_off + 4096])
                    {
                        self.bus.prg_banks[slot] = Some(arr);
                        src_off += 4096;
                        continue;
                    }
                    self.bus.prg_mem[slot][dst_off..dst_off + avail]
                        .copy_from_slice(&self.file.data[src_off..src_off + avail]);
                    src_off += avail;
                }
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

        // Execute INIT routine (bounded to `max_cycles` for safety).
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

        let stats = self.run_routine_traced(INIT_RETURN_PC, max_cycles, on_write);

        // An INIT that never returns is cut at the budget, and PLAY takes over.
        self.cpu.jammed = true;

        // Baseline resampler levels to the post-INIT resting DAC outputs so the
        // power-on Triangle step (15) does not produce a startup DC pop.
        self.bus.apu.sync_resampler_baseline();
        self.cycles_until_play = self.play_period_cycles;
        stats
    }

    /// Executes one NSF `PLAY` frame without rendering audio samples, invoking
    /// `on_write` for every RP2A03 APU register write (`$4000..=$4013`, `$4015`,
    /// `$4017`) and keeping exact frame-period alignment with live audio
    /// rendering (`NsfFile::play_period_cycles` elapses between `INIT` and the
    /// first `PLAY`, and between consecutive `PLAY` starts).
    pub fn step_play_frame_traced<F: FnMut(ApuRegisterWrite)>(
        &mut self,
        max_cycles: u32,
        on_write: F,
    ) -> NsfRoutineStats {
        // Advance idle cycles remaining until the next PLAY boundary, consuming
        // any idle-period DMC DMA stalls so they never leak into PLAY.
        if self.cycles_until_play > 0 {
            self.bus.step_apu_cycles(self.cycles_until_play);
            let _ = self.bus.apu.take_dmc_stall_cycles();
        }

        self.start_play_frame();
        let stats = self.run_routine_traced(PLAY_RETURN_PC, max_cycles, on_write);
        self.cycles_until_play = self.play_period_cycles.saturating_sub(stats.cycles);
        stats
    }

    fn run_routine_traced<F: FnMut(ApuRegisterWrite)>(
        &mut self,
        expected_return_pc: u16,
        max_cycles: u32,
        on_write: F,
    ) -> NsfRoutineStats {
        // Ensure no stale DMA stalls from reset or idle periods leak into this routine.
        let _ = self.bus.apu.take_dmc_stall_cycles();
        let mut tracing = TracingNsfBus {
            bus: &mut self.bus,
            cycle: 0,
            bank_switches: 0,
            on_write,
        };
        while !self.cpu.jammed && tracing.cycle < max_cycles {
            let cyc = self.cpu.step(&mut tracing);
            let mut step = cyc.saturating_add(tracing.bus.apu.take_dmc_stall_cycles());
            tracing.bus.step_apu_cycles(step);
            // Immediately account for any DMC DMA stalls triggered while stepping the APU.
            loop {
                let extra = tracing.bus.apu.take_dmc_stall_cycles();
                if extra == 0 {
                    break;
                }
                step = step.saturating_add(extra);
                tracing.bus.step_apu_cycles(extra);
            }
            tracing.cycle = tracing.cycle.saturating_add(step);
        }
        NsfRoutineStats {
            cycles: tracing.cycle,
            bank_switches: tracing.bank_switches,
            returned: self.cpu.jammed
                && self.cpu.pc == expected_return_pc
                && tracing.cycle <= max_cycles,
        }
    }

    #[inline]
    fn start_play_frame(&mut self) {
        // A PLAY call that outlasts its period keeps going; the next one waits for its RTS.
        if !self.cpu.jammed {
            return;
        }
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

            // Step APU + expansions + BLEP with DMC DMA wired to our mapped PRG view!
            let prg_banks = self.bus.prg_banks;
            let prg_mem = &self.bus.prg_mem;
            let mut dma_read = |dma_addr: u16| -> u8 {
                let slot = usize::from((dma_addr >> 12) & 7);
                let off = usize::from(dma_addr & 0x0FFF);
                if let Some(bank) = prg_banks[slot] {
                    bank[off]
                } else {
                    prg_mem[slot][off]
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
                let exp_bits = self.bus.apu.expansions.flags.bits();
                let end_cyc = cyc_off + limit;
                let mut active = NsfBlockBus {
                    bus: &mut self.bus,
                    block,
                    code_bank: &ZERO_BANK,
                    code_base: NO_CODE_BANK,
                    apu_cyc: cyc_off,
                    exp_cyc: cyc_off,
                    cpu_cyc: cyc_off,
                    end_cyc,
                    exp_bits,
                };
                let _ = self.cpu.run_for_cycles(&mut active, limit);
                let ran = active.cpu_cyc.saturating_sub(cyc_off).min(limit);
                active.cpu_cyc = cyc_off + ran;
                active.flush_all();
                cyc_off = active.cpu_cyc;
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
            let mut block = BlipBlock::empty();
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let block_cycles = self
                    .bus
                    .apu
                    .resampler
                    .begin_blip_block_into(n, clock_hz, rate, &mut block);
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
            let mut block = BlipBlock::empty();
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let block_cycles = self
                    .bus
                    .apu
                    .resampler
                    .begin_blip_block_into(n, clock_hz, rate, &mut block);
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
            let mut block = BlipBlock::empty();
            let mut pos = 0usize;
            while pos < out.len() {
                let n = (out.len() - pos).min(BLIP_BLOCK);
                let block_cycles = self
                    .bus
                    .apu
                    .resampler
                    .begin_blip_block_into(n, clock_hz, rate, &mut block);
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
