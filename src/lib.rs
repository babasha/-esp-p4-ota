//! A/B-slot OTA state with automatic rollback for ESP32-P4 firmware.
//!
//! # Concept
//!
//! The chip has two app partitions, slot **A** (`ota_0`) and slot **B**
//! (`ota_1`). A small `otadata` partition (4 KB sector) holds the
//! decision state:
//!
//! ```text
//! active        — slot we want to boot now
//! stable        — last slot known to work (rollback target)
//! boot_attempts — failed attempts of `active` since it became pending
//! pending       — true ⇒ `active` was just OTA'd and has not yet
//!                 marked itself succeeded
//! ```
//!
//! On every boot the bootloader runs [`select_slot`]:
//!
//! 1. `pending = false` ⇒ boot `active`. No flash write.
//! 2. `pending = true` and `boot_attempts < MAX_ATTEMPTS` ⇒ increment the
//!    attempt counter, persist, then boot `active`.
//! 3. `pending = true` and `boot_attempts >= MAX_ATTEMPTS` ⇒ revert
//!    `active` to `stable`, clear `pending`, persist, then boot the
//!    rolled-back slot.
//!
//! The app, once it reaches a known-healthy state (e.g. successful MQTT
//! connect or the first watchdog kick after init), calls
//! [`OtaData::mark_succeeded`] and persists. That promotes `active` to
//! `stable` and clears `pending` — subsequent boots become free of the
//! attempt-counter dance.
//!
//! After downloading a new image into the inactive slot, the OTA client
//! calls [`OtaData::stage`] with that slot. Persisting the result and
//! rebooting puts us back into the `pending` flow.
//!
//! [`MAX_ATTEMPTS`] defaults to 3 — apps can pick a different limit by
//! passing it explicitly to [`select_slot`].
//!
//! # Crash semantics
//!
//! "Crash" here is anything that prevents the app from reaching its
//! `mark_succeeded` call: a panic, a reset by the watchdog, brown-out,
//! infinite loop in init, etc. The bootloader's increment is the
//! authoritative crash counter — it happens before control jumps to the
//! app, so the increment is guaranteed to land even if the app itself
//! never runs a single instruction.
//!
//! # Format on flash (24 bytes)
//!
//! ```text
//! 0x00  4   magic         = b"OTAd"
//! 0x04  1   version       = 1
//! 0x05  1   reserved      = 0
//! 0x06  2   payload_len   LE u16, must equal PAYLOAD_LEN (16)
//! 0x08  1   active_slot   0 = A, 1 = B
//! 0x09  1   stable_slot   0 = A, 1 = B
//! 0x0A  1   boot_attempts 0..255 (saturating)
//! 0x0B  1   flags         bit0 = pending
//! 0x0C  12  reserved      zeros
//! 0x18  4   crc32         LE, IEEE 802.3 / zlib over [0x00..0x18]
//! ```
//!
//! Total 28 bytes (`BLOB_LEN`). The remainder of the 4 KB sector after
//! a write stays `0xFF` and is ignored.

#![cfg_attr(not(test), no_std)]

use core::fmt;

// ── Slot ─────────────────────────────────────────────────────────────────────

/// Which OTA app partition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Slot {
    /// `ota_0`.
    A = 0,
    /// `ota_1`.
    B = 1,
}

impl Slot {
    /// The other slot.
    pub const fn other(self) -> Slot {
        match self {
            Slot::A => Slot::B,
            Slot::B => Slot::A,
        }
    }
    pub const fn as_u8(self) -> u8 {
        self as u8
    }
    pub const fn from_u8(v: u8) -> Option<Slot> {
        match v {
            0 => Some(Slot::A),
            1 => Some(Slot::B),
            _ => None,
        }
    }
    /// Conventional partition label for this slot in the canonical CSV.
    pub const fn label(self) -> &'static str {
        match self {
            Slot::A => "ota_0",
            Slot::B => "ota_1",
        }
    }
}

impl fmt::Display for Slot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.label())
    }
}

// ── OtaData state ────────────────────────────────────────────────────────────

/// Default boot-attempt limit. Apps that need more or fewer chances
/// (e.g. for slow self-tests) can pass their own limit to
/// [`select_slot`]; the on-flash representation does not encode this
/// number, only the running counter.
pub const MAX_ATTEMPTS: u8 = 3;

/// Decoded otadata state. All fields are public so apps can construct
/// pre-OTA states in tests, but normal flow goes through the methods
/// below to keep the invariants ((a) `active` and `stable` are valid
/// `Slot` values; (b) `boot_attempts` doesn't wrap).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OtaData {
    pub active: Slot,
    pub stable: Slot,
    pub boot_attempts: u8,
    pub pending: bool,
}

impl OtaData {
    /// State to use when the otadata partition is blank (`0xFF`-filled)
    /// or fails to decode. Boots slot A, no pending image, no rollback.
    pub const fn fresh() -> Self {
        Self {
            active: Slot::A,
            stable: Slot::A,
            boot_attempts: 0,
            pending: false,
        }
    }

    /// Apps call this once they have observed a healthy state. Returns
    /// the new state to persist; subsequent boots will not increment
    /// the attempt counter.
    pub const fn mark_succeeded(self) -> Self {
        Self {
            active: self.active,
            stable: self.active,
            boot_attempts: 0,
            pending: false,
        }
    }

    /// OTA client calls this after writing a fresh image to the inactive
    /// slot. The returned state, persisted and followed by a reboot, puts
    /// the bootloader into the `pending` flow for `next` while keeping
    /// the previous slot as the rollback target.
    pub const fn stage(self, next: Slot) -> Self {
        Self {
            active: next,
            stable: self.stable,
            boot_attempts: 0,
            pending: true,
        }
    }

    /// Bump the attempt counter. Saturates at `u8::MAX` so a stuck
    /// counter (e.g. provisioning-time corruption) doesn't wrap.
    pub const fn increment_attempt(self) -> Self {
        Self {
            active: self.active,
            stable: self.stable,
            boot_attempts: self.boot_attempts.saturating_add(1),
            pending: self.pending,
        }
    }

    /// Revert to `stable` and clear pending — what happens after the
    /// configured number of failed attempts.
    pub const fn rollback(self) -> Self {
        Self {
            active: self.stable,
            stable: self.stable,
            boot_attempts: 0,
            pending: false,
        }
    }
}

impl Default for OtaData {
    fn default() -> Self {
        Self::fresh()
    }
}

// ── Boot decision ────────────────────────────────────────────────────────────

/// Result of [`select_slot`]: tells the bootloader which slot to boot
/// and whether the otadata partition needs to be rewritten before that
/// boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootAction {
    /// Active slot is verified-stable. Boot it; otadata unchanged.
    Stable(Slot),
    /// Active slot is on probation. Counter has been bumped; persist
    /// `new_state` to flash before booting `slot`.
    Pending {
        slot: Slot,
        attempt: u8,
        new_state: OtaData,
    },
    /// Active slot used up its attempts. Reverting to stable; persist
    /// `new_state` then boot `to`.
    Rollback {
        from: Slot,
        to: Slot,
        new_state: OtaData,
    },
}

/// Pure decision function. Bootloader passes the just-decoded otadata
/// and the attempt limit; the result encodes both the slot to boot and
/// the persistence requirement.
pub fn select_slot(state: &OtaData, max_attempts: u8) -> BootAction {
    if !state.pending {
        return BootAction::Stable(state.active);
    }
    if state.boot_attempts >= max_attempts {
        let new_state = state.rollback();
        return BootAction::Rollback {
            from: state.active,
            to: new_state.active,
            new_state,
        };
    }
    let new_state = state.increment_attempt();
    BootAction::Pending {
        slot: new_state.active,
        attempt: new_state.boot_attempts,
        new_state,
    }
}

// ── Format ───────────────────────────────────────────────────────────────────

pub const MAGIC: [u8; 4] = *b"OTAd";
pub const VERSION: u8 = 1;
pub const PAYLOAD_LEN: usize = 16;
pub const HEADER_LEN: usize = 8;
pub const BLOB_LEN: usize = HEADER_LEN + PAYLOAD_LEN + 4; // 28
/// Aligned to the next 4-byte boundary so the ROM SPI-flash read
/// (which requires word-aligned dest + word-multiple length) can target
/// it directly.
pub const BLOB_LEN_ALIGNED: usize = (BLOB_LEN + 3) & !3;

const FLAG_PENDING: u8 = 1 << 0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    TooShort,
    BadMagic,
    UnsupportedVersion(u8),
    BadReserved(u8),
    BadPayloadLen(u16),
    BadCrc { expected: u32, computed: u32 },
    InvalidSlot { which: &'static str, value: u8 },
    UnknownFlags(u8),
}

impl fmt::Display for DecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooShort => f.write_str("otadata blob shorter than BLOB_LEN"),
            Self::BadMagic => f.write_str("otadata magic mismatch (partition blank or corrupt)"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported otadata version {}", v),
            Self::BadReserved(b) => write!(f, "reserved byte = 0x{:02X}, expected 0x00", b),
            Self::BadPayloadLen(n) => write!(f, "payload_len = {}, expected {}", n, PAYLOAD_LEN),
            Self::BadCrc { expected, computed } => write!(
                f,
                "crc mismatch: expected 0x{:08X}, computed 0x{:08X}",
                expected, computed
            ),
            Self::InvalidSlot { which, value } => write!(f, "invalid {} = {}", which, value),
            Self::UnknownFlags(b) => write!(f, "unknown flag bits set: 0x{:02X}", b),
        }
    }
}

pub fn decode(bytes: &[u8]) -> Result<OtaData, DecodeError> {
    if bytes.len() < BLOB_LEN {
        return Err(DecodeError::TooShort);
    }
    let buf = &bytes[..BLOB_LEN];

    if buf[..4] != MAGIC {
        return Err(DecodeError::BadMagic);
    }
    if buf[4] != VERSION {
        return Err(DecodeError::UnsupportedVersion(buf[4]));
    }
    if buf[5] != 0 {
        return Err(DecodeError::BadReserved(buf[5]));
    }
    let payload_len = u16::from_le_bytes([buf[6], buf[7]]);
    if usize::from(payload_len) != PAYLOAD_LEN {
        return Err(DecodeError::BadPayloadLen(payload_len));
    }

    let stored_crc = u32::from_le_bytes([
        buf[BLOB_LEN - 4],
        buf[BLOB_LEN - 3],
        buf[BLOB_LEN - 2],
        buf[BLOB_LEN - 1],
    ]);
    let computed = crc32(&buf[..BLOB_LEN - 4]);
    if stored_crc != computed {
        return Err(DecodeError::BadCrc {
            expected: stored_crc,
            computed,
        });
    }

    let active_byte = buf[8];
    let active = Slot::from_u8(active_byte).ok_or(DecodeError::InvalidSlot {
        which: "active_slot",
        value: active_byte,
    })?;
    let stable_byte = buf[9];
    let stable = Slot::from_u8(stable_byte).ok_or(DecodeError::InvalidSlot {
        which: "stable_slot",
        value: stable_byte,
    })?;
    let boot_attempts = buf[10];
    let flags = buf[11];
    if flags & !FLAG_PENDING != 0 {
        return Err(DecodeError::UnknownFlags(flags & !FLAG_PENDING));
    }
    let pending = flags & FLAG_PENDING != 0;

    Ok(OtaData {
        active,
        stable,
        boot_attempts,
        pending,
    })
}

pub fn encode(state: &OtaData) -> [u8; BLOB_LEN] {
    let mut blob = [0u8; BLOB_LEN];
    blob[..4].copy_from_slice(&MAGIC);
    blob[4] = VERSION;
    blob[5] = 0;
    blob[6..8].copy_from_slice(&(PAYLOAD_LEN as u16).to_le_bytes());
    blob[8] = state.active.as_u8();
    blob[9] = state.stable.as_u8();
    blob[10] = state.boot_attempts;
    blob[11] = if state.pending { FLAG_PENDING } else { 0 };
    // bytes 12..20 are reserved zeros (already zeroed by initial fill).
    let crc = crc32(&blob[..BLOB_LEN - 4]);
    blob[BLOB_LEN - 4..].copy_from_slice(&crc.to_le_bytes());
    blob
}

// ── CRC32 (IEEE 802.3 / zlib) ────────────────────────────────────────────────

/// Standard CRC32 (polynomial 0xEDB88320, reflected, init 0xFFFFFFFF,
/// final XOR 0xFFFFFFFF). Same byte-by-byte impl as the sister
/// persistence crates (`esp-p4-bootstat`, `esp-p4-boot-history`,
/// `esp-p4-crashdump`), so a single host CRC matches every blob type.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= u32::from(byte);
        let mut i = 0;
        while i < 8 {
            crc = (crc >> 1) ^ (0xEDB8_8320 & (0u32.wrapping_sub(crc & 1)));
            i += 1;
        }
    }
    crc ^ 0xFFFF_FFFF
}

// ── On-target flash I/O ──────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashError {
    Rom(i32),
    Decode(DecodeError),
    /// `partition_offset` is not 4 KB (sector) aligned.
    BadAlignment,
}

impl From<DecodeError> for FlashError {
    fn from(e: DecodeError) -> Self {
        Self::Decode(e)
    }
}

impl fmt::Display for FlashError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rom(s) => write!(f, "rom spiflash op returned {}", s),
            Self::Decode(d) => write!(f, "otadata decode failed: {}", d),
            Self::BadAlignment => f.write_str("partition offset is not 4096-aligned"),
        }
    }
}

#[cfg(target_arch = "riscv32")]
pub use riscv32::*;

#[cfg(target_arch = "riscv32")]
mod riscv32 {
    use super::*;

    /// `esp_rom_spiflash_erase_sector(uint32_t sector_idx)`.
    /// Source: `esp32p4.rom.ld` in IDF v5.3 (`esp_rom/esp32p4/ld/`).
    const ROM_SPIFLASH_ERASE_SECTOR: usize = 0x4FC0_014C;
    /// `esp_rom_spiflash_write(uint32_t target, const uint32_t *src, int32_t len)`.
    const ROM_SPIFLASH_WRITE: usize = 0x4FC0_0154;
    /// `esp_rom_spiflash_read(uint32_t target, uint32_t *dest, int32_t len)`.
    const ROM_SPIFLASH_READ: usize = 0x4FC0_0158;

    type RomEraseSector = unsafe extern "C" fn(sector_idx: u32) -> i32;
    type RomWrite = unsafe extern "C" fn(target: u32, src: *const u32, len: i32) -> i32;
    type RomRead = unsafe extern "C" fn(target: u32, dest: *mut u32, len: i32) -> i32;

    /// Sector size on every P4 SPI flash part we ship — 4 KB.
    pub const SECTOR_SIZE: u32 = 4096;

    /// Read [`BLOB_LEN_ALIGNED`] bytes at `partition_offset` and decode.
    /// Use this in the bootloader; on any error pretend the partition is
    /// fresh ([`OtaData::fresh`]) — that's the correct conservative
    /// recovery (boot slot A, no rollback).
    ///
    /// # Safety
    ///
    /// - Single-hart at boot.
    /// - `partition_offset` must point at the otadata partition.
    pub unsafe fn load_from_flash(partition_offset: u32) -> Result<OtaData, FlashError> {
        let mut buf = [0u32; BLOB_LEN_ALIGNED / 4];
        let status = unsafe {
            let f: RomRead = core::mem::transmute(ROM_SPIFLASH_READ);
            f(
                partition_offset,
                buf.as_mut_ptr(),
                BLOB_LEN_ALIGNED as i32,
            )
        };
        if status != 0 {
            return Err(FlashError::Rom(status));
        }
        // SAFETY: same buffer, reinterpret as bytes for the decoder.
        let bytes: &[u8] =
            unsafe { core::slice::from_raw_parts(buf.as_ptr() as *const u8, BLOB_LEN_ALIGNED) };
        Ok(decode(&bytes[..BLOB_LEN])?)
    }

    /// Same as [`load_from_flash`] but returns [`OtaData::fresh`] on any
    /// error — convenient for the bootloader's "first ever boot" path
    /// where the partition might still be `0xFF`.
    ///
    /// # Safety
    ///
    /// Same as [`load_from_flash`].
    pub unsafe fn load_from_flash_or_fresh(partition_offset: u32) -> OtaData {
        unsafe { load_from_flash(partition_offset) }.unwrap_or_else(|_| OtaData::fresh())
    }

    /// Erase the sector at `partition_offset` and write the encoded
    /// state to its first [`BLOB_LEN`] bytes. The remainder of the
    /// 4 KB sector stays `0xFF`.
    ///
    /// # Safety
    ///
    /// - Single-hart at boot or holding any concurrent flash users at bay.
    /// - `partition_offset` must be sector-aligned (multiple of 4096).
    pub unsafe fn store_to_flash(
        partition_offset: u32,
        state: &OtaData,
    ) -> Result<(), FlashError> {
        if partition_offset % SECTOR_SIZE != 0 {
            return Err(FlashError::BadAlignment);
        }

        // Erase first.
        let sector_idx = partition_offset / SECTOR_SIZE;
        let r = unsafe {
            let f: RomEraseSector = core::mem::transmute(ROM_SPIFLASH_ERASE_SECTOR);
            f(sector_idx)
        };
        if r != 0 {
            return Err(FlashError::Rom(r));
        }

        // Write encoded blob into the freshly-erased sector. Copy to a
        // word-aligned buffer first because the ROM write requires
        // 4-byte aligned data + word-multiple length.
        let blob = encode(state);
        let mut padded = [0u32; BLOB_LEN_ALIGNED / 4];
        // SAFETY: padded has exactly BLOB_LEN_ALIGNED bytes, blob has BLOB_LEN
        // (≤ BLOB_LEN_ALIGNED) bytes; copy into the front.
        unsafe {
            core::ptr::copy_nonoverlapping(
                blob.as_ptr(),
                padded.as_mut_ptr() as *mut u8,
                BLOB_LEN,
            );
        }
        let r = unsafe {
            let f: RomWrite = core::mem::transmute(ROM_SPIFLASH_WRITE);
            f(
                partition_offset,
                padded.as_ptr(),
                BLOB_LEN_ALIGNED as i32,
            )
        };
        if r != 0 {
            return Err(FlashError::Rom(r));
        }
        Ok(())
    }
}

// ── Tests ────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    // -- format / CRC -----------------------------------------------------

    #[test]
    fn crc32_matches_zlib_check_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn blob_length_constants() {
        assert_eq!(BLOB_LEN, 28);
        assert_eq!(BLOB_LEN_ALIGNED, 28);
        assert_eq!(PAYLOAD_LEN, 16);
    }

    #[test]
    fn round_trip_fresh() {
        let state = OtaData::fresh();
        let blob = encode(&state);
        let decoded = decode(&blob).unwrap();
        assert_eq!(state, decoded);
    }

    #[test]
    fn round_trip_pending_b_with_attempts() {
        let state = OtaData {
            active: Slot::B,
            stable: Slot::A,
            boot_attempts: 2,
            pending: true,
        };
        let blob = encode(&state);
        let decoded = decode(&blob).unwrap();
        assert_eq!(state, decoded);
    }

    #[test]
    fn decode_rejects_blank_partition() {
        let blank = [0xFFu8; BLOB_LEN];
        assert_eq!(decode(&blank), Err(DecodeError::BadMagic));
    }

    #[test]
    fn decode_rejects_too_short() {
        let short = [0u8; BLOB_LEN - 1];
        assert_eq!(decode(&short), Err(DecodeError::TooShort));
    }

    #[test]
    fn decode_rejects_invalid_slot_byte() {
        let mut blob = encode(&OtaData::fresh());
        blob[8] = 7; // active_slot bogus
        let crc = crc32(&blob[..BLOB_LEN - 4]);
        blob[BLOB_LEN - 4..].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(
            decode(&blob),
            Err(DecodeError::InvalidSlot {
                which: "active_slot",
                value: 7
            })
        );
    }

    #[test]
    fn decode_rejects_unknown_flags() {
        let mut blob = encode(&OtaData::fresh());
        blob[11] = 0x80; // top bit, not pending
        let crc = crc32(&blob[..BLOB_LEN - 4]);
        blob[BLOB_LEN - 4..].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(decode(&blob), Err(DecodeError::UnknownFlags(0x80)));
    }

    #[test]
    fn decode_rejects_corrupt_crc() {
        let mut blob = encode(&OtaData {
            active: Slot::B,
            stable: Slot::A,
            boot_attempts: 1,
            pending: true,
        });
        blob[10] ^= 0xFF; // flip attempt counter without updating CRC
        match decode(&blob) {
            Err(DecodeError::BadCrc { .. }) => {}
            other => panic!("expected BadCrc, got {:?}", other),
        }
    }

    // -- slot semantics ---------------------------------------------------

    #[test]
    fn slot_other_inverts() {
        assert_eq!(Slot::A.other(), Slot::B);
        assert_eq!(Slot::B.other(), Slot::A);
    }

    #[test]
    fn slot_label_strings() {
        assert_eq!(Slot::A.label(), "ota_0");
        assert_eq!(Slot::B.label(), "ota_1");
    }

    // -- state transitions -----------------------------------------------

    #[test]
    fn mark_succeeded_promotes_active_to_stable() {
        let s = OtaData {
            active: Slot::B,
            stable: Slot::A,
            boot_attempts: 2,
            pending: true,
        };
        let after = s.mark_succeeded();
        assert_eq!(after.active, Slot::B);
        assert_eq!(after.stable, Slot::B);
        assert!(!after.pending);
        assert_eq!(after.boot_attempts, 0);
    }

    #[test]
    fn stage_sets_pending_keeps_stable() {
        let s = OtaData {
            active: Slot::A,
            stable: Slot::A,
            boot_attempts: 0,
            pending: false,
        };
        let after = s.stage(Slot::B);
        assert_eq!(after.active, Slot::B);
        assert_eq!(after.stable, Slot::A);
        assert!(after.pending);
        assert_eq!(after.boot_attempts, 0);
    }

    #[test]
    fn rollback_reverts_active_and_clears_pending() {
        let s = OtaData {
            active: Slot::B,
            stable: Slot::A,
            boot_attempts: 3,
            pending: true,
        };
        let after = s.rollback();
        assert_eq!(after.active, Slot::A);
        assert_eq!(after.stable, Slot::A);
        assert!(!after.pending);
        assert_eq!(after.boot_attempts, 0);
    }

    #[test]
    fn increment_attempt_saturates() {
        let s = OtaData {
            active: Slot::A,
            stable: Slot::A,
            boot_attempts: 255,
            pending: true,
        };
        assert_eq!(s.increment_attempt().boot_attempts, 255);
    }

    // -- select_slot -----------------------------------------------------

    #[test]
    fn select_slot_stable_when_not_pending() {
        let s = OtaData {
            active: Slot::B,
            stable: Slot::B,
            boot_attempts: 0,
            pending: false,
        };
        assert_eq!(select_slot(&s, MAX_ATTEMPTS), BootAction::Stable(Slot::B));
    }

    #[test]
    fn select_slot_increments_when_pending_and_under_limit() {
        let s = OtaData {
            active: Slot::B,
            stable: Slot::A,
            boot_attempts: 1,
            pending: true,
        };
        match select_slot(&s, 3) {
            BootAction::Pending {
                slot,
                attempt,
                new_state,
            } => {
                assert_eq!(slot, Slot::B);
                assert_eq!(attempt, 2);
                assert_eq!(new_state.boot_attempts, 2);
                assert!(new_state.pending);
            }
            other => panic!("expected Pending, got {:?}", other),
        }
    }

    #[test]
    fn select_slot_rolls_back_when_attempts_exhausted() {
        let s = OtaData {
            active: Slot::B,
            stable: Slot::A,
            boot_attempts: 3,
            pending: true,
        };
        match select_slot(&s, 3) {
            BootAction::Rollback {
                from,
                to,
                new_state,
            } => {
                assert_eq!(from, Slot::B);
                assert_eq!(to, Slot::A);
                assert_eq!(new_state.active, Slot::A);
                assert!(!new_state.pending);
                assert_eq!(new_state.boot_attempts, 0);
            }
            other => panic!("expected Rollback, got {:?}", other),
        }
    }

    /// End-to-end state machine: stage B, three failed boots, rollback
    /// to A, mark_succeeded promotes A back to stable. Reflects exactly
    /// the production flow.
    #[test]
    fn full_lifecycle_3_failures_then_rollback_then_succeed() {
        // After OTA: stage slot B.
        let s0 = OtaData::fresh().stage(Slot::B);
        assert!(s0.pending);
        assert_eq!(s0.active, Slot::B);
        assert_eq!(s0.stable, Slot::A);
        assert_eq!(s0.boot_attempts, 0);

        // Boot 1: pending, attempts 0 < 3 → increment, boot B.
        let s1 = match select_slot(&s0, 3) {
            BootAction::Pending {
                slot,
                attempt,
                new_state,
            } => {
                assert_eq!(slot, Slot::B);
                assert_eq!(attempt, 1);
                new_state
            }
            other => panic!("boot 1: expected Pending, got {:?}", other),
        };
        // Boot 2: attempts 1 < 3 → increment.
        let s2 = match select_slot(&s1, 3) {
            BootAction::Pending {
                attempt, new_state, ..
            } => {
                assert_eq!(attempt, 2);
                new_state
            }
            other => panic!("boot 2: expected Pending, got {:?}", other),
        };
        // Boot 3: attempts 2 < 3 → increment to 3.
        let s3 = match select_slot(&s2, 3) {
            BootAction::Pending {
                attempt, new_state, ..
            } => {
                assert_eq!(attempt, 3);
                new_state
            }
            other => panic!("boot 3: expected Pending, got {:?}", other),
        };
        // Boot 4: attempts 3 >= 3 → ROLLBACK.
        let s4 = match select_slot(&s3, 3) {
            BootAction::Rollback {
                from,
                to,
                new_state,
            } => {
                assert_eq!(from, Slot::B);
                assert_eq!(to, Slot::A);
                new_state
            }
            other => panic!("boot 4: expected Rollback, got {:?}", other),
        };
        // After rollback: stable boot of A.
        match select_slot(&s4, 3) {
            BootAction::Stable(Slot::A) => {}
            other => panic!("post-rollback: expected Stable(A), got {:?}", other),
        }
        // App on slot A reaches steady state and confirms.
        let s5 = s4.mark_succeeded();
        assert_eq!(s5.active, Slot::A);
        assert_eq!(s5.stable, Slot::A);
        assert!(!s5.pending);
        assert_eq!(s5.boot_attempts, 0);
    }

    /// Successful OTA path: stage B, first boot succeeds, B becomes
    /// stable. No rollback ever happens.
    #[test]
    fn happy_path_first_boot_succeeds() {
        let staged = OtaData::fresh().stage(Slot::B);
        let after_attempt_increment = match select_slot(&staged, 3) {
            BootAction::Pending { new_state, .. } => new_state,
            other => panic!("expected Pending, got {:?}", other),
        };
        // App reports success on first try.
        let confirmed = after_attempt_increment.mark_succeeded();
        assert_eq!(confirmed.active, Slot::B);
        assert_eq!(confirmed.stable, Slot::B);
        assert!(!confirmed.pending);
        // Subsequent boot is stable, no counter dance.
        assert_eq!(select_slot(&confirmed, 3), BootAction::Stable(Slot::B));
    }

    /// `max_attempts = 1` path — useful for very strict deployments.
    #[test]
    fn one_attempt_limit_rolls_back_on_second_boot() {
        let s = OtaData::fresh().stage(Slot::B);
        // Boot 1: attempts 0 < 1 → increment to 1.
        let s1 = match select_slot(&s, 1) {
            BootAction::Pending { new_state, .. } => new_state,
            other => panic!("boot 1: expected Pending, got {:?}", other),
        };
        assert_eq!(s1.boot_attempts, 1);
        // Boot 2: attempts 1 >= 1 → rollback.
        match select_slot(&s1, 1) {
            BootAction::Rollback { from: Slot::B, to: Slot::A, .. } => {}
            other => panic!("boot 2: expected Rollback, got {:?}", other),
        }
    }
}
