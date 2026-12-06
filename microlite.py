#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = []
# ///
"""Linux CLI for the Fourier Systems / Fourtec MicroLite (I) USB temperature logger.

Protocol reverse-engineered from MicroLab Lite / DataSuite (MicroLabAPI.dll, ML1 classes)
and USB captures. The logger is a CP2102 USB-UART bridge (10c4:ea60) at 38400 8N1.

  microlite.py status
  microlite.py download -o readings.csv [--raw dump.bin]
  microlite.py decode dump.bin -o readings.csv          # offline, from a saved raw dump
  microlite.py stop | run
  microlite.py setup --interval 600 --comment "Fridge" --start now --yes   # ERASES MEMORY
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import fcntl
import math
import os
import select
import struct
import sys
import termios
import time

# ---------------------------------------------------------------- protocol constants
OP_STATUS, OP_DOWNLOAD, OP_RUN, OP_STOP = 0xF0, 0x55, 0xAA, 0x44
OP_WAKE, OP_SETUP = 0x56, 0x0F
ACK_STATUS = b"\xe5\xa5\x5a"
ACK_DATA = b"\xe5\x04\x6b"
ACK_WAKE = b"\xe5\x04\x7c"
ERR_WRONG_DATA, ERR_CHECKSUM = b"\xeb\x90\x10", b"\xeb\x90\x11"
STATUS_LEN = 67            # e5 a5 5a + len(0x40) + 62 bytes + checksum
PACKET_LEN = 245           # e5 04 6b seq + 240 data + checksum
SAMPLES_PER_PACKET = 80    # 20 records x (4-byte time + 4 x 2-byte samples)
SETUP_LEN = 60
COMMENT_LEN = 32

# ADC -> temperature tables (index i = -40 + i degC), from MicroLabAPI.Definitions.ML1.Conversions
T_FW200 = [1945, 2052, 2164, 2281, 2402, 2529, 2661, 2798, 2941, 3089, 3243, 3402, 3568, 3739, 3917, 4100, 4290, 4486, 4689, 4898, 5113, 5334, 5562, 5796, 6037, 6285, 6539, 6799, 7066, 7339, 7618, 7905, 8199, 8498, 8803, 9114, 9430, 9752, 10079, 10411, 10748, 11088, 11433, 11782, 12135, 12492, 12853, 13216, 13583, 13952, 14324, 14699, 15075, 15453, 15832, 16212, 16593, 16974, 17355, 17736, 18116, 18495, 18873, 19250, 19626, 20001, 20373, 20744, 21112, 21478, 21841, 22201, 22557, 22909, 23258, 23602, 23943, 24280, 24612, 24940, 25264, 25583, 25898, 26209, 26515, 26816, 27112, 27404, 27690, 27971, 28248, 28519, 28785, 29047, 29303, 29554, 29800, 30042, 30278, 30510, 30736, 30955, 31169, 31378, 31582, 31782, 31977, 32168, 32354, 32536, 32714, 32888, 33059, 33225, 33387, 33545, 33700, 33851, 33998, 34141, 34281, 34417, 34550, 34680, 34806, 34929]
T_FW201 = [997, 1053, 1112, 1174, 1238, 1306, 1376, 1450, 1527, 1607, 1690, 1777, 1867, 1961, 2059, 2161, 2267, 2376, 2490, 2608, 2731, 2858, 2989, 3125, 3265, 3410, 3560, 3715, 3875, 4040, 4210, 4386, 4567, 4754, 4946, 5143, 5345, 5553, 5766, 5984, 6208, 6436, 6670, 6908, 7153, 7402, 7656, 7916, 8180, 8450, 8724, 9004, 9288, 9576, 9869, 10166, 10467, 10772, 11081, 11394, 11710, 12028, 12350, 12675, 13003, 13334, 13667, 14003, 14340, 14680, 15022, 15364, 15707, 16051, 16395, 16740, 17085, 17430, 17774, 18118, 18462, 18805, 19148, 19489, 19829, 20168, 20505, 20840, 21173, 21504, 21833, 22158, 22482, 22802, 23119, 23434, 23745, 24053, 24357, 24659, 24956, 25246, 25531, 25813, 26091, 26365, 26634, 26900, 27162, 27420, 27673, 27923, 28169, 28412, 28650, 28884, 29114, 29339, 29561, 29779, 29993, 30201, 30407, 30608, 30805, 30999]


def _diff(d: int) -> int:  # Table_ADC_DIFF_VAL_16BIT: 10000/d rounded half-up
    return int(10000 / d + 0.5) if d else 0


def cmd(op: int) -> bytes:
    return bytes([0xEB, 0x92, op, (0xEB + 0x92 + op) & 0xFF])


def csum(b: bytes) -> int:
    return sum(b) & 0xFF


# ---------------------------------------------------------------- decoding
def adc_to_celsius(adc: int, fw: float, ntc_offset: float = 0.0) -> float | None:
    """Port of ML1 Conversions.ConvertMicroLiteSampleToTrueValue (firmware >= 2.0)."""
    tab = T_FW200 if fw < 2.01 else T_FW201
    for i, hi in enumerate(tab):
        if adc < hi:
            break
    else:
        return None  # above +85 degC: out of sensor range
    if i == 0:
        return -40.0
    lo = tab[i - 1]
    d = hi - lo
    if i <= 40:  # below 0 degC: interpolate down from tab[i]
        if d <= hi - adc:
            ip, fr = 40 - i + 1, 0
        else:
            ip, fr = 40 - i, min(999, int((hi - adc) * _diff(d) / 10))
        val = -(ip + fr / 1000)
    else:
        val = (i - 41) + min(999, int((adc - lo) * _diff(d) / 10)) / 1000
    return round(val + ntc_offset, 3)


def decode_value(b0: int, b1: int) -> float:
    """ConvertTools.DecodeMicroLiteValue: integer byte + (256-b1) hundredths, bit7 = negative."""
    frac = (256 - b1) & 0xFF
    if frac & 0x80:
        return -(b0 + (frac & 0x7F) / 100)
    return b0 + frac / 100


def encode_alarm(v: float) -> bytes:
    """ConvertTools.PopulateAlarm: |int|, hundredths | 0x80 if negative."""
    a = abs(v)
    ip, fp = int(a), int(round((a - int(a)) * 100))
    return bytes([ip & 0xFF, (fp | (0x80 if v < 0 else 0)) & 0xFF])


def unpack_time(b: bytes) -> dt.datetime | None:
    """Data-record timestamp: YYYYYYMM MMDDDDDH HHHHmmmm mmSSSSSS (big-endian)."""
    v = int.from_bytes(b, "big")
    try:
        return dt.datetime(2000 + (v >> 26), (v >> 22) & 15, (v >> 17) & 31,
                           (v >> 12) & 31, (v >> 6) & 63, v & 63)
    except ValueError:
        return None


def parse_status(r: bytes) -> dict:
    if len(r) < STATUS_LEN or r[:3] != ACK_STATUS:
        raise IOError(f"bad status reply: {r[:8].hex(' ')}")
    if csum(r[:66]) != r[66]:
        raise IOError("status checksum mismatch")
    fwb = r[5]
    fw = (fwb >> 4) + (fwb & 15) / 100
    y, mo, d, h, mi, s = r[8:14]
    try:
        clock = dt.datetime(2000 + y, mo & 15, d, h, mi, s)
    except ValueError:
        clock = None
    flags = r[14]
    return {
        "firmware": fw,
        "sample_count": r[6] << 8 | r[7],
        "clock": clock,
        "flags": flags,
        "fahrenheit_display": bool(flags & 2),
        "cyclic": bool(flags & 8),
        "timer_run": bool(flags & 16),
        "push_to_run": bool(flags & 32),
        "test_mode": bool(flags & 64),
        "interval_s": r[15] << 8 | r[16],
        "alarm_high": decode_value(r[17], r[18]),
        "alarm_low": decode_value(r[19], r[20]),
        "comment": r[21:53].split(b"\0")[0].decode("ascii", "replace").rstrip(),
        "serial": str(int.from_bytes(r[53:57], "big")),
        "ntc_offset": decode_value(r[57], r[58]),
        "battery_pct": min(100, r[59] if fw >= 2.01 else int(r[59] * 1.33)),
        "capacity_k": r[60],
        "average_control": r[61] & 15,
        "spike_elimination": bool(r[61] & 16),
    }


def parse_download(raw: bytes, drop_outliers: float | None = None):
    """Return (status, rows, warnings); rows = [(datetime, celsius|None, adc)]."""
    st = parse_status(raw[:STATUS_LEN])
    count, iv, fw = st["sample_count"], st["interval_s"], st["firmware"]
    npk = math.ceil(count / SAMPLES_PER_PACKET)
    warn = []
    body = bytearray()
    for i in range(npk):
        p = raw[STATUS_LEN + i * PACKET_LEN: STATUS_LEN + (i + 1) * PACKET_LEN]
        if len(p) < PACKET_LEN:
            warn.append(f"download truncated at packet {i}/{npk}")
            break
        if p[:3] != ACK_DATA or p[3] != i & 0xFF:
            warn.append(f"packet {i}: bad header {p[:4].hex(' ')}")
        if csum(p[:-1]) != p[-1]:
            warn.append(f"packet {i}: checksum mismatch")
        body += p[4:244]
    rows = []
    first = prev = None
    span = dt.timedelta(seconds=iv * max(1, st["capacity_k"]) * 1000)
    for r in range(math.ceil(count / 4)):
        rec = body[r * 12: r * 12 + 12]
        if len(rec) < 12:
            break
        t = unpack_time(rec[:4])
        if first is None:
            first = t
        # same sanity rule MicroLab applies: times must increase and stay within capacity
        if t is None or (prev and t <= prev) or (first and t > first + span):
            warn.append(f"record {r}: timestamp {t} breaks the sequence - stopping here "
                        f"({len(rows)} of {count} samples kept; the rest looks corrupt)")
            break
        prev = t
        for k in range(4):
            if len(rows) >= count:
                break
            adc = rec[4 + 2 * k] << 8 | rec[5 + 2 * k]
            rows.append((t + dt.timedelta(seconds=iv * k), adc_to_celsius(adc, fw, st["ntc_offset"]), adc))
    if drop_outliers:
        kept = []
        for i, (t, c, a) in enumerate(rows):
            nb = [rows[j][1] for j in (i - 1, i + 1) if 0 <= j < len(rows) and rows[j][1] is not None]
            if c is None or (nb and all(abs(c - n) > drop_outliers for n in nb)):
                warn.append(f"dropped outlier {t} {c} (adc {a})")
                continue
            kept.append((t, c, a))
        rows = kept
    return st, rows, warn


def build_setup(*, interval: int, comment: str, high: float, low: float, fahrenheit: bool,
                cyclic: bool, push_to_run: bool, timer_at: dt.datetime | None,
                keep_flag0: bool, now: dt.datetime | None = None) -> bytes:
    """ML1.Setup.PopulateReport (60 bytes, checksum at 59)."""
    now = now or dt.datetime.now()
    b = bytearray(SETUP_LEN)
    b[0:3] = b"\xeb\x92" + bytes([OP_SETUP])
    b[3:9] = bytes([now.year % 100, now.month, now.day, now.hour, now.minute, now.second])
    b[9] = (int(keep_flag0) | int(fahrenheit) << 1 | 1 << 2 | int(cyclic) << 3
            | int(timer_at is not None) << 4 | int(push_to_run) << 5)
    b[10:12] = struct.pack(">H", interval)
    b[12:14] = encode_alarm(high)
    b[14:16] = encode_alarm(low)
    c = comment.encode("ascii")
    if len(c) > COMMENT_LEN - 1:
        raise ValueError(f"comment exceeds {COMMENT_LEN - 1} chars")
    b[16:16 + len(c)] = c
    if timer_at:
        b[48:54] = bytes([timer_at.year % 100, timer_at.month, timer_at.day,
                          timer_at.hour, timer_at.minute, timer_at.second])
    b[54] = 0  # average control 0, spike elimination off (vendor default)
    b[59] = csum(b[:59])
    return bytes(b)


# ---------------------------------------------------------------- serial I/O
class Logger:
    def __init__(self, dev: str, verbose: bool = False):
        self.verbose = verbose
        self.fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.fcntl(self.fd, fcntl.F_SETFL, 0)
        self._baud(38400)
        tiocm_dtr, tiocm_rts = 0x002, 0x004
        fcntl.ioctl(self.fd, termios.TIOCMBIS, struct.pack("I", tiocm_dtr))
        fcntl.ioctl(self.fd, termios.TIOCMBIC, struct.pack("I", tiocm_rts))
        time.sleep(0.05)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def close(self):
        os.close(self.fd)

    def _baud(self, baud: int):
        a = termios.tcgetattr(self.fd)
        a[0] = 0                                   # iflag: raw
        a[1] = 0                                   # oflag
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[3] = 0                                   # lflag
        a[4] = a[5] = getattr(termios, f"B{baud}")
        a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
        termios.tcsetattr(self.fd, termios.TCSADRAIN, a)

    def _log(self, *m):
        if self.verbose:
            print("[serial]", *m, file=sys.stderr)

    def send(self, data: bytes):
        self._log("TX", data.hex(" "))
        os.write(self.fd, data)
        termios.tcdrain(self.fd)

    def read(self, n: int | None = None, first_timeout=1.0, idle=0.6, progress=None) -> bytes:
        buf = bytearray()
        timeout = first_timeout
        while n is None or len(buf) < n:
            r, _, _ = select.select([self.fd], [], [], timeout)
            if not r:
                break
            buf += os.read(self.fd, 65536)
            timeout = idle
            if progress:
                progress(len(buf))
        self._log("RX", len(buf), "bytes", bytes(buf[:16]).hex(" "))
        return bytes(buf)

    def xfer(self, op: int, n: int | None = None, **kw) -> bytes:
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.send(cmd(op))
        return self.read(n, **kw)

    def wake(self) -> bytes:
        """Return a status reply, waking the logger at 600 baud first if it is asleep."""
        for _ in range(2):
            r = self.xfer(OP_STATUS, STATUS_LEN, first_timeout=0.4)
            if r.startswith(ACK_STATUS) and len(r) >= STATUS_LEN:
                return r
        for _ in range(5):
            self._baud(600)
            r = self.xfer(OP_WAKE, 4, first_timeout=1.0)
            self._baud(38400)
            if r.startswith(ACK_WAKE):
                break
        r = self.xfer(OP_STATUS, STATUS_LEN, first_timeout=1.0)
        if not r.startswith(ACK_STATUS):
            raise IOError("logger did not answer (try unplugging and replugging it)")
        return r

    def status(self) -> dict:
        return parse_status(self.wake())

    def download(self, progress=None) -> bytes:
        st = self.status()
        npk = math.ceil(st["sample_count"] / SAMPLES_PER_PACKET)
        total = STATUS_LEN + npk * PACKET_LEN
        raw = self.xfer(OP_DOWNLOAD, total, first_timeout=3.0, idle=2.0,
                        progress=(lambda n: progress(n, total)) if progress else None)
        if raw[:3] in (ERR_WRONG_DATA, ERR_CHECKSUM):
            raise IOError(f"logger rejected download: {raw[:3].hex(' ')}")
        return raw


# ---------------------------------------------------------------- CLI
def fmt_status(st: dict) -> str:
    lines = [
        f"serial            {st['serial']}",
        f"firmware          {st['firmware']:.2f}",
        f"comment           {st['comment']!r}",
        f"logger clock      {st['clock']}",
        f"samples stored    {st['sample_count']} (capacity {st['capacity_k']}K)",
        f"interval          {st['interval_s']} s",
        f"alarms            low {st['alarm_low']}  high {st['alarm_high']}",
        f"battery           {st['battery_pct']}%",
        f"display unit      {'F' if st['fahrenheit_display'] else 'C'}",
        f"modes             cyclic={st['cyclic']} push-to-run={st['push_to_run']} "
        f"timer-run={st['timer_run']} test={st['test_mode']}",
        f"NTC offset        {st['ntc_offset']}",
        f"flags byte        0x{st['flags']:02x}",
    ]
    return "\n".join(lines)


def write_csv(rows, out, fahrenheit: bool):
    w = csv.writer(out)
    w.writerow(["timestamp", "temperature_f" if fahrenheit else "temperature_c", "raw_adc"])
    for t, c, a in rows:
        v = "" if c is None else (round(c * 9 / 5 + 32, 3) if fahrenheit else c)
        w.writerow([t.isoformat(sep=" "), v, a])


def emit(st, rows, warn, args):
    for m in warn:
        print("warning:", m, file=sys.stderr)
    if args.output and args.output != "-":
        with open(args.output, "w", newline="") as f:
            write_csv(rows, f, args.fahrenheit)
        span = f"{rows[0][0]} .. {rows[-1][0]}" if rows else "no data"
        print(f"wrote {len(rows)} readings ({span}) to {args.output}", file=sys.stderr)
    else:
        write_csv(rows, sys.stdout, args.fahrenheit)


def wait_for_plug(dev: str):
    """The logger only answers for a while after it is plugged in; wait for a fresh plug."""
    def ident():
        try:
            st = os.stat(dev)
            return (st.st_ino, st.st_ctime_ns)
        except FileNotFoundError:
            return None
    before = ident()
    print(f"waiting for the logger: plug it in{' (unplug it first)' if before else ''}...",
          file=sys.stderr)
    while (now := ident()) is None or now == before:
        time.sleep(0.2)
    for _ in range(50):  # udev may still be applying permissions
        try:
            os.close(os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
            return
        except PermissionError:
            time.sleep(0.1)
    sys.exit(f"no permission on {dev}: see the udev rule in README.md")


def parse_when(s: str) -> dt.datetime:
    return dt.datetime.fromisoformat(s)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="microlite", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--device", default=os.environ.get("MICROLITE_DEV", "/dev/ttyUSB0"))
    ap.add_argument("-v", "--verbose", action="store_true", help="hex-dump serial traffic")
    ap.add_argument("-w", "--wait", action="store_true",
                    help="wait for the logger to be (re)plugged, then talk to it straight away")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="show logger status")

    def add_out(p):
        p.add_argument("-o", "--output", help="CSV file (default: stdout)")
        p.add_argument("-F", "--fahrenheit", action="store_true", help="CSV in degF")
        p.add_argument("--drop-outliers", type=float, metavar="DEG",
                       help="drop single samples that differ from both neighbours by > DEG")

    p = sub.add_parser("download", help="download readings to CSV (non-destructive)")
    add_out(p)
    p.add_argument("--raw", help="also save the raw download bytes here")

    p = sub.add_parser("decode", help="decode a saved raw download (no device needed)")
    p.add_argument("rawfile")
    add_out(p)

    sub.add_parser("run", help="start logging (after setup)")
    sub.add_parser("stop", help="stop logging")

    p = sub.add_parser("setup", help="configure a NEW session - erases stored readings")
    p.add_argument("--interval", type=int, required=True, help="seconds between samples (1-65535)")
    p.add_argument("--comment", default="")
    p.add_argument("--high", type=float, default=80.0, help="high alarm degC (default 80)")
    p.add_argument("--low", type=float, default=-40.0, help="low alarm degC (default -40)")
    p.add_argument("--display-fahrenheit", action="store_true")
    p.add_argument("--cyclic", action="store_true", help="overwrite oldest data when full")
    p.add_argument("--start", default="now",
                   help="'now' (send Run), 'button' (push-to-run), or ISO time e.g. 2026-12-07T08:00")
    p.add_argument("--yes", action="store_true", help="confirm erasing the logger's memory")

    args = ap.parse_args(argv)

    if args.cmd == "decode":
        st, rows, warn = parse_download(open(args.rawfile, "rb").read(), args.drop_outliers)
        return emit(st, rows, warn, args)

    if args.wait:
        wait_for_plug(args.device)
    lg = Logger(args.device, args.verbose)
    try:
        if args.cmd == "status":
            print(fmt_status(lg.status()))
        elif args.cmd == "download":
            def prog(n, total):
                print(f"\rdownloading {n}/{total} bytes", end="", file=sys.stderr)
            raw = lg.download(progress=prog if sys.stderr.isatty() else None)
            print(file=sys.stderr)
            if args.raw:
                open(args.raw, "wb").write(raw)
            st, rows, warn = parse_download(raw, args.drop_outliers)
            emit(st, rows, warn, args)
        elif args.cmd in ("run", "stop"):
            lg.wake()
            lg.send(cmd(OP_RUN if args.cmd == "run" else OP_STOP))
            time.sleep(0.5)
            print(fmt_status(lg.status()))
        elif args.cmd == "setup":
            if not args.yes:
                sys.exit("setup starts a new session and ERASES the readings stored on the logger.\n"
                         "Download them first, then re-run with --yes.")
            if not 1 <= args.interval <= 65535:
                sys.exit("--interval must be 1..65535 seconds")
            st = lg.status()
            timer_at = None if args.start in ("now", "button") else parse_when(args.start)
            pkt = build_setup(interval=args.interval, comment=args.comment, high=args.high,
                              low=args.low, fahrenheit=args.display_fahrenheit, cyclic=args.cyclic,
                              push_to_run=args.start == "button", timer_at=timer_at,
                              keep_flag0=bool(st["flags"] & 1))
            lg.send(pkt)
            r = lg.read(4, first_timeout=1.0)
            if r[:3] in (ERR_WRONG_DATA, ERR_CHECKSUM):
                sys.exit(f"logger rejected setup: {r.hex(' ')}")
            time.sleep(0.5)
            if args.start == "now":
                lg.wake()
                lg.send(cmd(OP_RUN))
                time.sleep(0.5)
            print(fmt_status(lg.status()))
    finally:
        lg.close()


if __name__ == "__main__":
    main()
