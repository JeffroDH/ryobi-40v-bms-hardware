#!/usr/bin/env python3
"""
Post-build script for NXP LPC824 binaries:
1. Computes and embeds the NXP Cortex-M0+ vector table checksum at 0x0000001C
   such that sum(words[0..7]) == 0 (mod 2^32).
2. Verifies CRP word at 0x000002FC == 0xFFFFFFFF (never brick the MCU).
3. Verifies binary size <= 31744 bytes (leaves Sector 31 0x7C00-0x7FFF free).
"""

import struct
import sys
from pathlib import Path

MAX_FW_SIZE = 0x7C00  # 31,744 bytes
CRP_OFFSET = 0x02FC
CRP_UNLOCKED = 0xFFFFFFFF


def main() -> int:
    if len(sys.argv) != 2:
        print(f"Usage: {sys.argv[0]} <firmware.bin>", file=sys.stderr)
        return 2

    bin_path = Path(sys.argv[1])
    data = bytearray(bin_path.read_bytes())

    if len(data) < CRP_OFFSET + 4:
        print(f"ERROR: Binary too small ({len(data)} bytes)", file=sys.stderr)
        return 1

    if len(data) > MAX_FW_SIZE:
        print(
            f"ERROR: Binary size {len(data)} exceeds Sector 31 boundary ({MAX_FW_SIZE} bytes)",
            file=sys.stderr,
        )
        return 1

    crp = struct.unpack_from("<I", data, CRP_OFFSET)[0]
    if crp != CRP_UNLOCKED:
        print(
            f"ERROR: CRP word at 0x{CRP_OFFSET:04X} is 0x{crp:08X}, expected 0x{CRP_UNLOCKED:08X}!",
            file=sys.stderr,
        )
        return 1

    vectors = struct.unpack_from("<7I", data, 0)
    checksum = (-sum(vectors)) & 0xFFFFFFFF
    struct.pack_into("<I", data, 0x1C, checksum)

    # Double-check
    check_words = struct.unpack_from("<8I", data, 0)
    total = sum(check_words) & 0xFFFFFFFF
    if total != 0:
        print(f"ERROR: Checksum verification failed (sum=0x{total:08X})", file=sys.stderr)
        return 1

    bin_path.write_bytes(data)
    print(
        f"OK: {bin_path} | size={len(data)} / {MAX_FW_SIZE} bytes | "
        f"vec_cksum=0x{checksum:08X} (sum=0) | CRP=0x{crp:08X} (UNLOCKED)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
