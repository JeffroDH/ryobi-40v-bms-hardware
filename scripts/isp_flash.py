#!/usr/bin/env python3
"""
Safe UART ISP flasher for the Ryobi 40V OP40605 V1.4 open BMS (NXP LPC824M201JHI33).

Python 3 standard library only (no pyserial). Works on macOS and Linux.

Safety checks performed BEFORE any flash erase/write:
  1. Image size <= 31,744 bytes (0x7C00): never touches Sector 31 (0x7C00-0x7FFF),
     which holds the persistent fault log.
  2. CRP word at 0x02FC must be 0xFFFFFFFF (unlocked), otherwise ISP could be locked out.
  3. NXP Cortex-M0+ vector checksum: sum(vector words 0..7) == 0 (mod 2^32).
  4. Optional --expected-sha256 must match the image file.
  5. Target Part ID must be an LPC824 (33345 / 0x8241) before unlocking/erasing.

Features:
  - CP2102 FIFO-clear workaround on open (9600 baud for 50 ms -> target baud + tcflush).
  - Wake-from-Power-Down <newline> + 0.15 s pause before the paced "\n!ISP\n" request,
    so a sleeping pack enters the ROM bootloader on the first try.
  - Sector-by-sector erase/program of only the sectors the image occupies,
    followed by full read-back verification (must be diff = 0).
  - Hands-free auto-boot: a 16-byte Thumb SYSRESETREQ stub is written to SRAM
    0x10000300 and executed, resetting the MCU into the new firmware.
  - --verify-only reads and compares flash without erasing or writing anything,
    then auto-boots the application (unless --no-boot) so the MCU leaves ROM ISP.

Examples:
  python3 scripts/isp_flash.py --port /dev/cu.usbserial-0001
  python3 scripts/isp_flash.py --port /dev/ttyUSB0 --verify-only
  python3 scripts/isp_flash.py --port /dev/cu.usbserial-0001 --enter-isp hardware   # first-time / hardware ISP entry
"""

import argparse
import hashlib
import os
import select
import struct
import sys
import termios
import time
from pathlib import Path

MAX_FW_SIZE = 0x7C00          # 31,744 bytes; Sector 31 starts at 0x7C00
SECTOR_SIZE = 1024
CRP_OFFSET = 0x02FC
CRP_UNLOCKED = 0xFFFFFFFF
RAM_ADDR = 0x10000400         # SRAM staging buffer for one sector
STUB_ADDR = 0x10000300        # 268435456 + 768 = 268436224
LPC824_PART_IDS = {33345}      # 0x8241

# Thumb SYSRESETREQ stub (16 bytes):
#   ldr r0, =0xE000ED0C (SCB->AIRCR); ldr r1, =0x05FA0004 (VECTKEY|SYSRESETREQ); str r1,[r0]; b .
STUB = bytes([0x01, 0x48, 0x02, 0x49, 0x01, 0x60, 0xFE, 0xE7,
              0x0C, 0xED, 0x00, 0xE0, 0x04, 0x00, 0xFA, 0x05])

DEFAULT_BIN = Path(__file__).resolve().parent.parent / "build" / "ryobi_40v_open_bms.bin"


def die(msg, code=2):
    print(f"ABORT: {msg}")
    sys.exit(code)


def baud_const(baud):
    const = getattr(termios, f"B{baud}", None)
    if const is None:
        die(f"unsupported baud rate {baud}")
    return const


class Serial:
    def __init__(self, port, baud):
        self.baud = baud
        try:
            self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            die(f"cannot open {port}: {e}")
        try:
            self.cp2102_fifo_clear()
        except termios.error as e:
            os.close(self.fd)
            die(f"{port} is not a serial port: {e}")

    def set_baud(self, baud):
        attr = termios.tcgetattr(self.fd)
        attr[0] = 0
        attr[1] = 0
        attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attr[3] = 0
        attr[4] = attr[5] = baud_const(baud)
        termios.tcsetattr(self.fd, termios.TCSANOW, attr)

    def cp2102_fifo_clear(self):
        # Known macOS CP2102 quirk: stale bytes can replay from the adapter FIFO.
        # Dropping to 9600 briefly, returning to the working baud and flushing clears it.
        self.set_baud(9600)
        time.sleep(0.05)
        self.set_baud(self.baud)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            try:
                os.read(self.fd, 4096)
            except BlockingIOError:
                pass
            time.sleep(0.005)
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def flush_input(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def read(self, max_sec=0.6, idle_sec=0.12, want_bytes=None):
        buf = bytearray()
        hard_end = time.monotonic() + max_sec
        last_rx = time.monotonic()
        while True:
            now = time.monotonic()
            if now >= hard_end:
                break
            if buf and want_bytes is None and (now - last_rx) >= idle_sec:
                break
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                chunk = b""
            if chunk:
                buf.extend(chunk)
                last_rx = time.monotonic()
                if len(buf) > 20000:
                    die("runaway serial input (>20 KB): RX floating, or adapter TX/RX looped", 7)
                if want_bytes is not None and len(buf) >= want_bytes:
                    break
            else:
                select.select([self.fd], [], [], 0.005)
        return bytes(buf)

    def write(self, data):
        if isinstance(data, str):
            data = data.encode("ascii")
        sent = 0
        deadline = time.monotonic() + 3.0
        while sent < len(data):
            if time.monotonic() > deadline:
                die("serial write timeout", 8)
            try:
                sent += os.write(self.fd, data[sent:])
            except BlockingIOError:
                time.sleep(0.005)

    def write_paced(self, data, gap=0.02):
        for b in data:
            self.write(bytes([b]))
            time.sleep(gap)

    def cmd(self, s, max_sec=0.8):
        self.write(s + "\r\n")
        return self.read(max_sec=max_sec).strip()

    def close(self):
        os.close(self.fd)


def expect_ok(tag, resp):
    if resp != b"0":
        die(f"at {tag}: expected ISP status '0', got {resp!r}", 3)


def uu_decode(payload):
    out = bytearray()
    for line in payload.split(b"\n"):
        line = line.rstrip(b"\r")
        if not line:
            continue
        n = (line[0] - 0x20) & 0x3F
        if n == 0:
            break
        data = line[1:]
        dec = bytearray()
        for i in range(0, len(data) - len(data) % 4, 4):
            c = [(x - 0x20) & 0x3F for x in data[i:i + 4]]
            dec.append(((c[0] << 2) | (c[1] >> 4)) & 0xFF)
            dec.append(((c[1] << 4) | (c[2] >> 2)) & 0xFF)
            dec.append(((c[2] << 6) | c[3]) & 0xFF)
        out.extend(dec[:n])
    return bytes(out)


def read_memory(ser, addr, length):
    """ISP 'R' read. Handles both raw and UU-encoded replies."""
    ser.write(f"R {addr} {length}\r\n")
    raw = ser.read(max_sec=2.5, idle_sec=0.25, want_bytes=length + 3)
    idx = raw.find(b"0\r\n")
    if idx < 0:
        die(f"read at 0x{addr:08X} failed, got {raw[:32]!r}", 6)
    data = raw[idx + 3:]
    if len(data) >= length and not all(0x20 <= b <= 0x60 or b in (10, 13) for b in data[:length]):
        return data[:length]
    # UU-encoded: keep reading until decoded length is enough
    deadline = time.monotonic() + 3.0
    while len(uu_decode(data)) < length and time.monotonic() < deadline:
        more = ser.read(max_sec=0.5, idle_sec=0.2)
        if not more:
            break
        data += more
    dec = uu_decode(data)
    if len(dec) >= length:
        return dec[:length]
    if len(data) < length:
        data += ser.read(max_sec=1.5, idle_sec=0.2, want_bytes=length - len(data))
    if len(data) >= length:
        return data[:length]
    die(f"short read at 0x{addr:08X}: {len(data)} bytes", 6)


def looks_like_app_output(buf):
    if b"Synchronized" in buf:
        return False
    for ln in (l.strip() for l in buf.split(b"\n")):
        if ln.startswith(b"#") or (ln.count(b",") >= 5 and ln[:1].isdigit()):
            return True
    return False


def check_image(path, expected_sha):
    try:
        img = Path(path).read_bytes()
    except OSError as e:
        die(f"cannot read image {path}: {e}")
    sha = hashlib.sha256(img).hexdigest()
    print(f"Image: {path} ({len(img)} bytes, SHA-256 {sha})")
    if expected_sha and sha.lower() != expected_sha.lower():
        die(f"SHA-256 mismatch: expected {expected_sha}")
    if len(img) < CRP_OFFSET + 4:
        die(f"image too small ({len(img)} bytes)")
    if len(img) > MAX_FW_SIZE:
        die(f"image is {len(img)} bytes; limit is {MAX_FW_SIZE} to protect Sector 31 (fault log)")
    crp = struct.unpack_from("<I", img, CRP_OFFSET)[0]
    if crp != CRP_UNLOCKED:
        die(f"CRP word at 0x02FC is 0x{crp:08X}, not 0xFFFFFFFF; refusing (could lock out ISP)")
    if (sum(struct.unpack_from("<8I", img, 0)) & 0xFFFFFFFF) != 0:
        die("invalid NXP vector checksum (sum of first 8 words != 0)")
    n = (len(img) + SECTOR_SIZE - 1) // SECTOR_SIZE
    padded = img + b"\xFF" * (n * SECTOR_SIZE - len(img))
    print(f"Image checks OK: sectors 0..{n - 1}, CRP=0xFFFFFFFF, vector checksum valid")
    return img, padded, list(range(n))


def enter_isp(ser, mode):
    listen = ser.read(max_sec=1.3, idle_sec=1.3)
    streaming = looks_like_app_output(listen)
    print(f"Pre-listen: {len(listen)} bytes, application output={'yes' if streaming else 'no'}")

    if mode == "hardware":
        print("Hardware ISP mode: expecting the ROM bootloader (U1 Pin 2 ISP held LOW during reset).")
        return
    if not listen and not streaming:
        print("Silent: board may be in Power-Down. Waking with <newline> + 0.15 s...")
        ser.write(b"\n")
        time.sleep(0.15)
        listen2 = ser.read(max_sec=1.3, idle_sec=1.3)
        streaming = looks_like_app_output(listen2)
        if streaming:
            print(f"Woke up: application output resumed ({len(listen2)} bytes)")
        elif mode == "auto" and listen2 and b"Synchronized" not in listen2:
            print(f"Non-telemetry data after wake: {listen2[:60]!r}")

    if mode == "uart" or streaming or not listen:
        ser.write(b"\n")
        time.sleep(0.15)
        print("Sending paced <newline>!ISP<newline> ...")
        ser.write_paced(b"\n!ISP\n", gap=0.02)
        time.sleep(0.3)
        ser.flush_input()


def sync(ser):
    r = ser.cmd("?", max_sec=0.8)
    print("Sync:", r)
    if r.count(b"Synchronized") > 1:
        die("Synchronized replay loop detected (clear adapter FIFO / check wiring)", 9)
    if b"Synchronized" not in r:
        die("no ISP sync. For a first flash, enter hardware ISP: hold U1 Pin 2 (ISP) to GND, "
            "pulse U1 Pin 3 (RESET) to GND, release Pin 2, then retry with --enter-isp hardware", 9)
    s = ser.cmd("Synchronized", max_sec=0.8)
    print("Sync confirm:", s)
    if s.count(b"Synchronized") > 1 or b"OK" not in s:
        die("Synchronized handshake failed", 9)
    print("Clock:", ser.cmd("12000", max_sec=0.8))
    print("Echo off:", ser.cmd("A 0", max_sec=0.6))

    j = ser.cmd("J", max_sec=0.6)
    print("Part ID:", j)
    ids = set()
    for tok in j.replace(b"\r", b" ").replace(b"\n", b" ").split():
        if tok.isdigit():
            ids.add(int(tok))
    if not (ids & LPC824_PART_IDS):
        die(f"unexpected/missing part ID {j!r}; expected LPC824 (33345)", 4)


def auto_boot(ser):
    """Load the 16-byte SYSRESETREQ stub into SRAM as RAW bytes and run it."""
    expect_ok("U_stub", ser.cmd("U 23130", max_sec=0.6))
    expect_ok("W_stub", ser.cmd(f"W {STUB_ADDR} 16", max_sec=0.6))
    ser.write(STUB)  # raw binary, no UU encoding
    ser.read(max_sec=0.4, idle_sec=0.15)
    if read_memory(ser, STUB_ADDR, 16) != STUB:
        ser.close()
        die("reset stub readback mismatch; briefly short U1 Pin 3 (RESET) to GND to boot", 11)
    print("Reset stub loaded at 0x10000300 and verified")
    ser.write(f"G {STUB_ADDR} T\r\n")
    time.sleep(0.2)
    resp = ser.read(max_sec=1.5, idle_sec=0.4)
    ser.close()
    if b"RYOBI-40V-OPEN-BMS" in resp or b"," in resp:
        print("AUTO-BOOT OK: firmware is running (telemetry seen)")
    else:
        print("SYSRESETREQ issued. If no telemetry appears, briefly short U1 Pin 3 (RESET) to GND.")


def finish(ser, args, code):
    """Leave ROM ISP by auto-booting the application, unless --no-boot was given."""
    if args.no_boot:
        ser.close()
        print("Skipping auto-boot (--no-boot). Briefly short U1 Pin 3 (RESET) to GND to boot the firmware.")
        return code
    auto_boot(ser)
    return code


def main():
    ap = argparse.ArgumentParser(description="Safe UART ISP flasher for the Ryobi 40V OP40605 open BMS (LPC824)")
    ap.add_argument("--port", required=True, help="serial device, e.g. /dev/cu.usbserial-0001 or /dev/ttyUSB0")
    ap.add_argument("--bin", default=str(DEFAULT_BIN), help="firmware .bin (default: build/ryobi_40v_open_bms.bin)")
    ap.add_argument("--baud", type=int, default=115200, help="baud rate (default 115200)")
    ap.add_argument("--enter-isp", choices=["auto", "uart", "hardware"], default="auto",
                    help="auto: detect running/sleeping app and send !ISP; uart: always send !ISP; "
                         "hardware: never send !ISP (board put into ROM ISP with Pin 2 + Pin 3)")
    ap.add_argument("--verify-only", action="store_true", help="read back and compare flash; never erase or write")
    ap.add_argument("--no-boot", action="store_true", help="skip the SRAM SYSRESETREQ auto-boot after verification")
    ap.add_argument("--expected-sha256", help="abort unless the image SHA-256 matches")
    args = ap.parse_args()

    img, padded, sectors = check_image(args.bin, args.expected_sha256)
    ser = Serial(args.port, args.baud)
    enter_isp(ser, args.enter_isp)
    sync(ser)

    if args.verify_only:
        ok = True
        for k in sectors:
            rb = read_memory(ser, k * SECTOR_SIZE, SECTOR_SIZE)
            diffs = sum(a != b for a, b in zip(rb, padded[k * SECTOR_SIZE:(k + 1) * SECTOR_SIZE]))
            print(f"Verify sector {k}: diff={diffs} bytes")
            ok &= diffs == 0
        print("VERIFY OK (read-only)" if ok else "VERIFY MISMATCH")
        # Do not leave the LPC824 sitting in ROM ISP: boot the application again.
        return finish(ser, args, 0 if ok else 10)

    expect_ok("U", ser.cmd("U 23130", max_sec=0.6))
    t0 = time.monotonic()
    for k in sectors:
        print(f"Flashing sector {k} (0x{k * SECTOR_SIZE:04X}..0x{(k + 1) * SECTOR_SIZE - 1:04X})...")
        expect_ok(f"P{k}", ser.cmd(f"P {k} {k}", max_sec=0.6))
        expect_ok(f"E{k}", ser.cmd(f"E {k} {k}", max_sec=2.0))
        expect_ok(f"W{k}", ser.cmd(f"W {RAM_ADDR} {SECTOR_SIZE}", max_sec=0.6))
        ser.write(padded[k * SECTOR_SIZE:(k + 1) * SECTOR_SIZE])  # raw binary, no status reply
        ser.read(max_sec=0.4, idle_sec=0.15)
        expect_ok(f"P{k}_copy", ser.cmd(f"P {k} {k}", max_sec=0.6))
        expect_ok(f"C{k}", ser.cmd(f"C {k * SECTOR_SIZE} {RAM_ADDR} {SECTOR_SIZE}", max_sec=1.5))

    ok = True
    for k in sectors:
        rb = read_memory(ser, k * SECTOR_SIZE, SECTOR_SIZE)
        diffs = sum(a != b for a, b in zip(rb, padded[k * SECTOR_SIZE:(k + 1) * SECTOR_SIZE]))
        print(f"Verify sector {k}: diff={diffs} bytes")
        ok &= diffs == 0
    if not ok:
        ser.close()
        print("VERIFY MISMATCH: do not power-cycle onto this image; re-run the flasher.")
        return 10
    print(f"VERIFY OK ({len(sectors)}/{len(sectors)} sectors flashed & verified in {time.monotonic() - t0:.2f}s)")

    return finish(ser, args, 0)


if __name__ == "__main__":
    raise SystemExit(main())
