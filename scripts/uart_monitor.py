#!/usr/bin/env python3
"""
UART telemetry monitor for the Ryobi 40V OP40605 V1.4 open BMS (v0.8).

Python 3 standard library only (no pyserial). Works on macOS and Linux.

Reads 115200 8N1 CSV telemetry from the BMS over a 3.3 V TTL USB-UART adapter
and prints a human-readable summary of each frame, plus boot banners and
# SLEEP / # WAKE events. Optionally logs raw lines to a file.

CSV frame (unchanged since v0.5):
  ms,ST,FLT,LATCH,CHG,DSG,Q12,I_mA,Vpack_mV,C1..C10,RT3_dC,RT1_dC,BAL,S0,C2,A3,A2,SENSE,PKT

Examples:
  python3 scripts/uart_monitor.py --port /dev/cu.usbserial-0001
  python3 scripts/uart_monitor.py --port /dev/ttyUSB0 --wake --log run.csv
  python3 scripts/uart_monitor.py --port /dev/cu.usbserial-0001 --raw
"""

import argparse
import os
import select
import sys
import termios
import time

STATES = {0: "INIT", 1: "IDLE", 2: "ACTIVE", 3: "FAULT_RECOVERABLE", 4: "FAULT_LATCHED"}

FAULTS = [
    (0, "OV"), (1, "UV"), (2, "OT_DSG"), (3, "OT_CHG"), (4, "UT_CHG"), (5, "UT_DSG"),
    (6, "IMBALANCE"), (7, "NTC_CELL"), (8, "NTC_FET"), (9, "AFE_COMM"), (10, "AFE_HW"),
    (11, "OC_CHG"), (12, "OC_DSG"),
]

WAKE_NAMES = {"BTN": "button", "CHG": "charger", "TOOL": "tool", "ALERT": "BQ76930 ALERT",
              "UART": "UART RX", "WKT": "30 s timer"}


def baud_const(baud):
    c = getattr(termios, f"B{baud}", None)
    if c is None:
        sys.exit(f"unsupported baud rate {baud}")
    return c


def open_port(port, baud):
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as e:
        sys.exit(f"cannot open {port}: {e}")

    def set_baud(b):
        attr = termios.tcgetattr(fd)
        attr[0] = 0
        attr[1] = 0
        attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attr[3] = 0
        attr[4] = attr[5] = baud_const(b)
        termios.tcsetattr(fd, termios.TCSANOW, attr)

    # CP2102 FIFO-clear workaround: on macOS (AppleUSBCP210x) tcflush alone does
    # not purge stale bytes from the adapter's USB RX FIFO, which otherwise shows
    # up as a burst of stale lines at startup. Drop to 9600 briefly, return to the
    # working baud, flush, then drain whatever is still buffered for 0.3 s.
    set_baud(9600)
    time.sleep(0.05)
    set_baud(baud)
    termios.tcflush(fd, termios.TCIOFLUSH)
    end = time.monotonic() + 0.3
    while time.monotonic() < end:
        try:
            os.read(fd, 4096)
        except BlockingIOError:
            pass
        time.sleep(0.005)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def fault_names(mask):
    if mask == 0:
        return "none"
    names = [n for bit, n in FAULTS if mask & (1 << bit)]
    known = 0
    for bit, _ in FAULTS:
        known |= 1 << bit
    if mask & ~known:
        names.append(f"unknown(0x{mask & ~known:X})")
    return "|".join(names)


def balance_cells(mask):
    cells = [f"C{i + 1}" for i in range(10) if mask & (1 << i)]
    return "+".join(cells) if cells else "none"


def sense_names(n):
    bits = [(0, "PIO0_1"), (1, "PIO0_8(chg)"), (2, "PIO0_25(tool)"), (3, "PIO0_19(ALERT)")]
    on = [name for b, name in bits if n & (1 << b)]
    return ",".join(on) if on else "-"


def decode(line):
    parts = line.split(",")
    if len(parts) != 28 or not parts[0].isdigit():
        return None
    try:
        ms = int(parts[0])
        st = int(parts[1])
        flt = int(parts[2], 16)
        latch = int(parts[3], 16)
        chg, dsg, q12 = parts[4], parts[5], parts[6]
        cur = int(parts[7])
        pack = int(parts[8])
        cells = [int(x) for x in parts[9:19]]
        rt3 = int(parts[19])
        rt1 = int(parts[20])
        bal = int(parts[21], 16)
        s0 = int(parts[22], 16)
        c2 = int(parts[23], 16)
        sense = int(parts[26], 16)
        pkt = parts[27].strip()
    except ValueError:
        return None
    cmin, cmax = min(cells), max(cells)
    lo = cells.index(cmin) + 1
    hi = cells.index(cmax) + 1
    return (f"t={ms / 1000:9.1f}s {STATES.get(st, str(st)):<17} "
            f"pack={pack / 1000:6.3f}V cells {cmin}-{cmax} mV (spread {cmax - cmin} mV, min C{lo}, max C{hi}) "
            f"I={cur:+6d} mA cell={rt3 / 10:5.1f}C fet={rt1 / 10:5.1f}C "
            f"CHG={chg} DSG={dsg} Q12clamp={q12} "
            f"bal=0x{bal:03X}[{balance_cells(bal)}] "
            f"FLT=0x{flt:08X}({fault_names(flt)}) LATCH=0x{latch:08X}({fault_names(latch)}) "
            f"BQ_STAT=0x{s0:02X} CTRL2=0x{c2:02X} sense[{sense_names(sense)}] PKT={pkt}")


def decode_event(line):
    s = line.strip()
    if s == "# SLEEP":
        return "EVENT: entering Power-Down sleep"
    if s.startswith("# WAKE"):
        src = s[len("# WAKE"):].split()
        return "EVENT: woke from sleep, source(s): " + (", ".join(WAKE_NAMES.get(x, x) for x in src) or "unknown")
    return s


def main():
    ap = argparse.ArgumentParser(description="UART telemetry monitor for the Ryobi 40V open BMS")
    ap.add_argument("--port", required=True, help="serial device, e.g. /dev/cu.usbserial-0001 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200, help="baud rate (default 115200)")
    ap.add_argument("--raw", action="store_true", help="print raw lines instead of decoded summaries")
    ap.add_argument("--log", help="append every raw line received to this file")
    ap.add_argument("--wake", action="store_true", help="send a <newline> on start to wake a pack in Power-Down")
    args = ap.parse_args()

    fd = open_port(args.port, args.baud)
    logf = open(args.log, "a", buffering=1) if args.log else None
    if args.wake:
        os.write(fd, b"\n")
        time.sleep(0.15)

    buf = b""
    try:
        while True:
            r, _, _ = select.select([fd], [], [], 1.0)
            if not r:
                continue
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", errors="replace").strip("\r").strip()
                if not line:
                    continue
                if logf:
                    logf.write(time.strftime("%Y-%m-%d %H:%M:%S ") + line + "\n")
                if args.raw:
                    print(line, flush=True)
                elif line.startswith("#"):
                    print(decode_event(line), flush=True)
                else:
                    d = decode(line)
                    print(d if d else f"(unparsed) {line}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)
        if logf:
            logf.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
