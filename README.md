# esp-p4-ota

A/B-slot OTA state machine with automatic rollback for ESP32-P4
firmware. Pure Rust, `no_std`, host-testable decision logic plus
ROM-flash helpers (read / erase / write) on `riscv32`.

> **Status (2026-05-06):** library + state machine end-to-end verified
> on Waveshare ESP32-P4-ETH (COM5). 21 host tests green. Hardware test
> walked through stage→pending(1)→pending(2)→pending(3)→**rollback**
> →stable in real flash.

## What it does

The chip has two app partitions (slot **A** = `ota_0`, slot **B** =
`ota_1`) and a small `otadata` partition (4 KB sector at 0xF000) that
holds:

```
active        — slot we want to boot now
stable        — last slot known to work (rollback target)
boot_attempts — failed attempts of `active` since it became pending
pending       — true ⇒ `active` was just OTA'd and has not yet
                marked itself succeeded
```

On every boot the bootloader runs `select_slot`:

| State                                          | Action                                                              |
|------------------------------------------------|---------------------------------------------------------------------|
| `pending = false`                              | Boot `active`. No flash write.                                      |
| `pending = true && attempts < MAX_ATTEMPTS`    | Increment counter, persist, boot `active`.                          |
| `pending = true && attempts >= MAX_ATTEMPTS`   | Revert `active` to `stable`, clear `pending`, persist, boot `stable`. |

`MAX_ATTEMPTS` defaults to **3** — i.e. three full attempts at the new
slot before rollback. The app, once it has reached a healthy state,
calls `OtaData::mark_succeeded()` and persists, which promotes `active`
to `stable` and stops the counter dance.

## Format on flash (28 bytes)

```
0x00  4   magic         = b"OTAd"
0x04  1   version       = 1
0x05  1   reserved      = 0
0x06  2   payload_len   LE u16 = 16
0x08  1   active_slot   0 = A, 1 = B
0x09  1   stable_slot   0 = A, 1 = B
0x0A  1   boot_attempts 0..255 (saturating)
0x0B  1   flags         bit0 = pending
0x0C  12  reserved      zeros
0x18  4   crc32         LE, IEEE 802.3 / zlib over [0x00..0x18]
```

CRC32 matches `zlib.crc32` byte-for-byte (verified by host test
`crc32_matches_zlib_check_value`), so `tools/otadata-gen.py` and the
on-target reader agree.

## Bootloader integration

```rust
use p4_ota::{select_slot, BootAction, OtaData, MAX_ATTEMPTS};

const OTADATA_OFFSET: u32 = 0xF000;

// In your bootloader's main, after init_phase2_full() and before
// loading the app's segments:
let state = unsafe { p4_ota::load_from_flash_or_fresh(OTADATA_OFFSET) };
let action = select_slot(&state, MAX_ATTEMPTS);

let (slot, persist) = match action {
    BootAction::Stable(s) => (s, None),
    BootAction::Pending { slot, attempt, new_state } => {
        log!("ota: pending slot {} attempt {}/{}", slot, attempt, MAX_ATTEMPTS);
        (slot, Some(new_state))
    }
    BootAction::Rollback { from, to, new_state } => {
        log!("ota: ROLLBACK {} -> {}", from, to);
        (to, Some(new_state))
    }
};
if let Some(new_state) = persist {
    // SAFETY: 0xF000 is sector-aligned; single-hart at boot.
    unsafe { p4_ota::store_to_flash(OTADATA_OFFSET, &new_state).unwrap() };
}

// Find the right partition entry by label and load its segments.
let app = partition::find_by_label(slot.label())?;
unsafe { app::load_segments(app.offset, &header, …)? };
unsafe { app::jump_to_entry(header.entry_addr) }
```

## App integration

```rust
use p4_ota::{OtaData, Slot};

const OTADATA_OFFSET: u32 = 0xF000;

// After successful boot (e.g. MQTT connected, sensors reading):
fn confirm_boot() {
    // SAFETY: single-hart in init.
    let s = unsafe { p4_ota::load_from_flash_or_fresh(OTADATA_OFFSET) };
    let new = s.mark_succeeded();
    unsafe { p4_ota::store_to_flash(OTADATA_OFFSET, &new).unwrap() };
}

// After downloading an OTA image into the inactive slot:
fn finish_ota_download(other: Slot) {
    let s = unsafe { p4_ota::load_from_flash_or_fresh(OTADATA_OFFSET) };
    let staged = s.stage(other);
    unsafe { p4_ota::store_to_flash(OTADATA_OFFSET, &staged).unwrap() };
    // … then reboot. On the next boot the bootloader sees pending=true
    // and starts the verification countdown.
}
```

## Provisioning / debugging tool

`tools/otadata-gen.py` emits a 28-byte blob in the on-flash format.
Useful for:

* Seeding a known-good initial state on a brand-new board:

  ```sh
  python tools/otadata-gen.py --active A --stable A --out otadata.bin
  espflash write-bin --chip esp32p4 -p COM5 0xF000 otadata.bin
  ```

* Reproducing the rollback path on bench without crashing the chip
  yourself N times:

  ```sh
  python tools/otadata-gen.py --active B --stable A --pending \
      --boot-attempts 3 --out otadata.bin
  espflash write-bin --chip esp32p4 -p COM5 0xF000 otadata.bin
  # Next boot: bootloader sees attempts >= 3 and rolls back to A.
  ```

## Hardware verification

The standalone `ota-test` crate (sibling directory) walks the state
machine on real flash without modifying the bootloader. Re-flashing
the test app counts as a "failed boot" since it never calls
`mark_succeeded`. Observed sequence with `--active B --pending
--boot-attempts 0` seeded:

```
boot 1: would_boot=ota_1   (attempts 0 → 1, persisted)
boot 2: would_boot=ota_1   (attempts 1 → 2, persisted)
boot 3: would_boot=ota_1   (attempts 2 → 3, persisted)
boot 4: would_boot=ota_0   ← ROLLBACK; active reset to stable
boot 5: would_boot=ota_0   (Stable; no flash write)
```

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
