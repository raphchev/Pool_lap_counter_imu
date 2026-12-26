#!/usr/bin/env python3
"""Download IMU recordings from the pool logger over USB and convert them to CSV.

  download.py                 fetch every new recording, then exit
  download.py --watch         keep waiting, and fetch each recording as it becomes available
  download.py --list          show what is on the board
  download.py --start/--stop  control a recording from the laptop
  download.py --decode F.bin  convert an already downloaded file again
Add --erase to free each slot once its files are safely saved.
"""
import argparse
import csv
import glob
import os
import struct
import sys
import time
import zlib
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports

PAGE = 256
CHUNK = 4096
FILE_HEADER = struct.Struct("<8sIHHHH6sHI")
PAGE_HEADER = struct.Struct("<HBBHhII")
PAGE_MAGIC = 0x4C50
NO_TEMP = -32768  # temperature is only logged once a minute
DEFAULT_OUT = Path(__file__).resolve().parent.parent / "data"


class DeviceError(Exception):
    pass


# ---- Decoding ----
def parse_header(raw):
    if len(raw) < FILE_HEADER.size:
        raise ValueError("file is too short")
    magic, rec, odr, afs, gfs, spp, mac, mhz, crc = FILE_HEADER.unpack_from(raw)
    if magic != b"LAPLOG01" or crc != zlib.crc32(raw[:FILE_HEADER.size - 4]):
        raise ValueError("not a valid recording (bad header)")
    return dict(rec=rec, odr=odr, accel_g=afs, gyro_dps=gfs, spp=spp, mac=mac.hex(), mhz=mhz)


def decode(raw):
    """Return (header, rows, warnings). Row: t_s, ax, ay, az [g], gx, gy, gz [dps], temp_c.

    temp_c is blank except on the sample where it was measured."""
    hdr = parse_header(raw)
    pages, warnings = [], []
    for off in range(PAGE, len(raw) - PAGE + 1, PAGE):
        pg = raw[off:off + PAGE]
        magic, count, turns, seq, temp, t_us, crc = PAGE_HEADER.unpack_from(pg)
        if (magic != PAGE_MAGIC or not 1 <= count <= hdr["spp"]
                or crc != zlib.crc32(pg[PAGE_HEADER.size:], zlib.crc32(pg[:12]))):
            warnings.append(f"page {off // PAGE} is corrupt, skipped")
            continue
        if turns != 0xFF:  # older firmware did not count turns
            hdr["turns"] = turns
        pages.append((seq, t_us, temp, struct.unpack_from(f"<{count * 6}h", pg, PAGE_HEADER.size)))

    nominal = 1e6 / hdr["odr"]
    ka, kg = hdr["accel_g"] / 32768, hdr["gyro_dps"] / 32768
    rows, period = [], nominal
    for i, (seq, t_us, temp, vals) in enumerate(pages):
        n = len(vals) // 6
        # The IMU clock isn't exactly 50 Hz: spread samples between page timestamps.
        if i + 1 < len(pages) and pages[i + 1][0] == seq + 1:
            p = (pages[i + 1][1] - t_us) / n
            if abs(p / nominal - 1) > 0.1:
                warnings.append(f"timing gap near {t_us / 1e6:.1f} s, samples may be missing")
            else:
                period = p
        for k in range(n):
            v = vals[k * 6:k * 6 + 6]
            rows.append([round((t_us + k * period) / 1e6, 5),
                         *(round(x * ka, 5) for x in v[:3]),
                         *(round(x * kg, 3) for x in v[3:]),
                         round(temp / 128 + 25, 2) if k == 0 and temp != NO_TEMP else ""])
    return hdr, rows, warnings


def write_atomic(path, write, **kw):
    tmp = path.with_name(path.name + ".part")
    with open(tmp, **kw) as f:
        write(f)
        f.flush()
        os.fsync(f.fileno())
    tmp.replace(path)


def write_csv(path, rows):
    def body(f):
        w = csv.writer(f)
        w.writerow(["t_s", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "temp_c"])
        w.writerows(rows)
    write_atomic(path, body, mode="w", newline="")


def convert(raw, csv_path):
    hdr, rows, warnings = decode(raw)
    write_csv(csv_path, rows)
    secs = rows[-1][0] - rows[0][0] if len(rows) > 1 else 0
    rate = f", {(len(rows) - 1) / secs:.2f} Hz" if secs else ""
    print(f"  {csv_path}: {len(rows)} samples, {secs:.1f} s{rate}, CPU {hdr['mhz']} MHz"
          + (f", {hdr['turns']} turns counted on the board" if "turns" in hdr else ""))
    for w in warnings[:10]:
        print(f"  warning: {w}")
    if len(warnings) > 10:
        print(f"  ... and {len(warnings) - 10} more warnings")


# ---- Device ----
class Logger:
    def __init__(self, port):
        # Leave DTR/RTS at their defaults: toggling them can reset an ESP32-C3.
        self.ser = serial.Serial(port, 115200, timeout=3, write_timeout=3)
        time.sleep(0.2)
        self.ser.reset_input_buffer()
        self.ser.write(b"\n")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.ser.close()

    def send(self, cmd):
        self.ser.write(cmd.encode() + b"\n")

    def line(self):
        raw = self.ser.readline()
        if not raw.endswith(b"\n"):
            raise DeviceError("no reply from the board")
        text = raw.decode("ascii", "replace").strip()
        if text.startswith("ERR"):
            raise DeviceError(text[4:])
        return text

    def command(self, cmd, timeout=3):
        self.ser.timeout = timeout
        try:
            self.send(cmd)
            return self.line()
        finally:
            self.ser.timeout = 3

    def list(self):
        self.send("LIST")
        slots = []
        while not (text := self.line()).startswith("OK"):
            f = text.split()
            if len(f) == 5 and f[0] == "SLOT":
                slots.append(dict(slot=int(f[1]), state=f[2], rec=int(f[3]), bytes=int(f[4])))
        return slots

    def read_chunk(self, slot, off, n):
        for attempt in range(4):
            try:
                self.send(f"READ {slot} {off} {n}")
                f = self.line().split()
                if len(f) == 3 and f[0] == "DATA" and int(f[1]) == n:
                    data = self.ser.read(n)
                    if len(data) == n and zlib.crc32(data) == int(f[2], 16):
                        return data
            except (DeviceError, ValueError):
                if attempt == 3:
                    raise
            time.sleep(0.3)
            self.ser.reset_input_buffer()
        raise DeviceError(f"transfer keeps failing at byte {off}")

    def fetch(self, s):
        out = bytearray()
        while len(out) < s["bytes"]:
            out += self.read_chunk(s["slot"], len(out), min(CHUNK, s["bytes"] - len(out)))
            if sys.stdout.isatty():
                print(f"\r  {100 * len(out) // s['bytes']:3d}%", end="", flush=True)
        if sys.stdout.isatty():
            print("\r", end="")
        return bytes(out)


def find_port():
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x303A, 0x1001)]
    if len(ports) > 1:
        raise DeviceError(f"several ESP32 boards found, pick one with --port: {', '.join(ports)}")
    return ports[0] if ports else None


def download_new(dev, out, erase):
    for s in dev.list():
        if s["state"] != "READY":
            continue
        mac = parse_header(dev.read_chunk(s["slot"], 0, PAGE))["mac"]
        stem = f"rec_{mac[-6:]}_{s['rec']:04d}"
        # Compare contents before trusting an old file: ids restart if the board is fully erased.
        have = glob.glob(str(out / f"{glob.escape(stem)}_*.bin"))
        if have and not erase and any(os.path.getsize(p) == s["bytes"] for p in have):
            continue
        print(f"Recording {s['rec']} (slot {s['slot']}, {s['bytes'] / 1024:.0f} KB)")
        raw = dev.fetch(s)
        if not any(Path(p).read_bytes() == raw for p in have):
            out.mkdir(parents=True, exist_ok=True)
            path = out / f"{stem}_{datetime.now():%Y%m%d-%H%M%S}.bin"
            write_atomic(path, lambda f: f.write(raw), mode="wb")
            convert(raw, path.with_suffix(".csv"))
        if erase:
            dev.command(f"ERASE {s['slot']} {s['rec']}", timeout=60)
            print(f"  slot {s['slot']} erased")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group()
    for name in ("watch", "list", "start", "stop"):
        mode.add_argument(f"--{name}", action="store_true")
    mode.add_argument("--decode", type=Path, metavar="F.bin")
    ap.add_argument("--erase", action="store_true", help="free each slot after saving it")
    ap.add_argument("--port", help="serial port (default: find the board)")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output folder (default: %(default)s)")
    a = ap.parse_args()

    if a.decode:
        convert(a.decode.read_bytes(), a.decode.with_suffix(".csv"))
        return
    if a.watch:
        print("Waiting for recordings, Ctrl+C to quit")
        last = None
        while True:
            try:
                port = a.port or find_port()
                if port:
                    with Logger(port) as dev:
                        while True:
                            download_new(dev, a.out, a.erase)
                            last = None
                            time.sleep(2)
            except (DeviceError, serial.SerialException) as e:
                if str(e) != last:
                    print(f"  {e}; retrying")
                    last = str(e)
            time.sleep(1)

    port = a.port or find_port()
    if not port:
        raise DeviceError("board not found. Is it plugged in? If the green LED is on, hold the button to stop recording first.")
    with Logger(port) as dev:
        if a.list:
            for s in dev.list():
                secs = max(0, s["bytes"] // PAGE - 1) * 0.4
                print(f"slot {s['slot']}: {s['state'].lower()}"
                      + (f", recording {s['rec']}, about {secs:.0f} s" if s["rec"] else ""))
        elif a.start or a.stop:
            print(dev.command("START" if a.start else "STOP"))
        else:
            download_new(dev, a.out, a.erase)
            print("Done")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print()
    except (DeviceError, serial.SerialException, ValueError, OSError) as e:
        sys.exit(f"error: {e}")
