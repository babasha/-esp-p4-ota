"""
otadata-gen.py — produce a 28-byte otadata blob in the on-flash format
defined by `esp-p4-ota/src/lib.rs`. Used to seed the otadata partition
during provisioning (or to inject a specific A/B state for testing
rollback behaviour).

Usage:

    # Brand-new board: boot slot A, no pending image.
    python tools/otadata-gen.py --active A --stable A --out otadata.bin

    # Stage slot B for first boot (simulates "OTA finished, reboot to
    # try the new image"):
    python tools/otadata-gen.py --active B --stable A --pending --out otadata.bin

    # Already-attempted twice — bootloader will increment to 3 next
    # boot, then rollback after that. Useful for verifying the rollback
    # path on hardware without crashing the chip three times yourself.
    python tools/otadata-gen.py --active B --stable A --pending \\
        --boot-attempts 2 --out otadata.bin

Then write to flash @ 0xF000 (the canonical otadata partition offset):

    espflash write-bin --chip esp32p4 -p COM5 0xF000 otadata.bin
"""
import argparse
import struct
import sys
import zlib

MAGIC: bytes = b"OTAd"
VERSION: int = 1
PAYLOAD_LEN: int = 16
HEADER_LEN: int = 8
BLOB_LEN: int = HEADER_LEN + PAYLOAD_LEN + 4  # 28
FLAG_PENDING: int = 1


def slot_to_byte(name: str) -> int:
    if name in ("A", "a", "0", "ota_0"):
        return 0
    if name in ("B", "b", "1", "ota_1"):
        return 1
    sys.exit(f"error: invalid slot {name!r}; expected A/B")


def main() -> None:
    ap = argparse.ArgumentParser(description="ESP32-P4 otadata partition blob generator")
    ap.add_argument("--active", required=True, help="active slot: A or B")
    ap.add_argument("--stable", required=True, help="stable (rollback target) slot: A or B")
    ap.add_argument("--pending", action="store_true", help="set the pending flag")
    ap.add_argument(
        "--boot-attempts",
        type=int,
        default=0,
        help="failed-attempt counter (0..255). Bootloader increments before booting.",
    )
    ap.add_argument("--out", required=True, help="output path for the binary blob")
    args = ap.parse_args()

    if not (0 <= args.boot_attempts <= 255):
        sys.exit("error: --boot-attempts must fit in u8 (0..255)")

    active = slot_to_byte(args.active)
    stable = slot_to_byte(args.stable)
    flags = FLAG_PENDING if args.pending else 0

    payload = struct.pack(
        "<BBBB12s",
        active,
        stable,
        args.boot_attempts,
        flags,
        b"\x00" * 12,  # reserved (12 bytes — see BLOB_LEN/PAYLOAD_LEN in lib.rs)
    )
    assert len(payload) == PAYLOAD_LEN, f"payload {len(payload)} != {PAYLOAD_LEN}"

    header = MAGIC + bytes([VERSION, 0]) + struct.pack("<H", PAYLOAD_LEN)
    body = header + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    blob = body + struct.pack("<I", crc)
    assert len(blob) == BLOB_LEN, f"blob {len(blob)} != {BLOB_LEN}"

    with open(args.out, "wb") as f:
        f.write(blob)

    pending_str = "pending" if args.pending else "stable"
    print(f"wrote {args.out} ({len(blob)} bytes, crc=0x{crc:08X})")
    print(f"  active        = {args.active.upper()} ({Slot.name(active)})")
    print(f"  stable        = {args.stable.upper()} ({Slot.name(stable)})")
    print(f"  boot_attempts = {args.boot_attempts}")
    print(f"  flags         = 0x{flags:02X} ({pending_str})")


class Slot:
    @staticmethod
    def name(b: int) -> str:
        return "ota_0" if b == 0 else "ota_1"


if __name__ == "__main__":
    main()
