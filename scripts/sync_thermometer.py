#!/usr/bin/env python3
"""
Incremental, low-energy SwitchBot temperature history sync for Xteink X4 Classic.

Syncs /thermometer/history.csv from the X4 Classic into a local CSV file using
only newly appended bytes (O(1) seek):
  1. USB Drive mode (preferred, 0 mA battery drain — charges while syncing)
  2. CrossPoint Wi-Fi File Transfer (/api/thermometer/history?offset=<bytes>)

Usage:
  sync_thermometer.py                        # auto-detect USB mount, else http://crosspoint.local
  sync_thermometer.py --host 10.0.0.42       # sync over Wi-Fi from specific IP
  sync_thermometer.py --out ~/my_temps.csv   # custom output CSV path
"""

import argparse
import csv
import glob
import os
import sys
import urllib.error
import urllib.request
from pathlib import Path

DEFAULT_OUT = Path.home() / "Documents" / "thermometer" / "history.csv"


def find_usb_history() -> Path | None:
    user = os.environ.get("USER", "")
    patterns = [
        f"/run/media/{user}/*/thermometer/history.csv",
        "/run/media/*/*/thermometer/history.csv",
        "/mnt/*/thermometer/history.csv",
    ]
    for pat in patterns:
        for match in sorted(glob.glob(pat)):
            p = Path(match)
            if p.is_file():
                return p
    return None


def sync_from_usb(src: Path, dst: Path) -> int:
    dst.parent.mkdir(parents=True, exist_ok=True)
    local_size = dst.stat().st_size if dst.exists() else 0
    remote_size = src.stat().st_size

    if remote_size < local_size:
        # Device file was reset/rotated; pull cleanly from 0.
        local_size = 0

    if remote_size == local_size:
        return 0

    with src.open("rb") as f_in:
        f_in.seek(local_size)
        chunk = f_in.read()

    mode = "ab" if local_size > 0 else "wb"
    with dst.open(mode) as f_out:
        f_out.write(chunk)
    return len(chunk)


def sync_from_wifi(host: str, dst: Path, timeout: float = 8.0) -> int:
    dst.parent.mkdir(parents=True, exist_ok=True)
    local_size = dst.stat().st_size if dst.exists() else 0

    url = f"http://{host}/api/thermometer/history?offset={local_size}"
    req = urllib.request.Request(url, headers={"User-Agent": "x4-sync-temp/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        remote_size_hdr = resp.headers.get("X-File-Size")
        remote_size = int(remote_size_hdr) if remote_size_hdr and remote_size_hdr.isdigit() else None
        data = resp.read()

    # If the remote file was truncated/recreated smaller than our offset, re-fetch from 0.
    if remote_size is not None and remote_size < local_size:
        url = f"http://{host}/api/thermometer/history?offset=0"
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            data = resp.read()
        with dst.open("wb") as f_out:
            f_out.write(data)
        return len(data)

    if not data:
        return 0

    mode = "ab" if local_size > 0 else "wb"
    with dst.open(mode) as f_out:
        f_out.write(data)
    return len(data)


def print_summary(dst: Path, added_bytes: int, source_label: str) -> None:
    if not dst.exists() or dst.stat().st_size == 0:
        print(f"[{source_label}] No thermometer history recorded yet.")
        return

    rows = []
    with dst.open("r", newline="", encoding="utf-8", errors="replace") as f:
        reader = csv.DictReader(f)
        for row in reader:
            if row.get("temp_f"):
                rows.append(row)

    print(f"[{source_label}] Synced +{added_bytes} bytes -> {dst}")
    print(f"  Total readings : {len(rows)}")
    if rows:
        last = rows[-1]
        temps_f = [float(r["temp_f"]) for r in rows]
        ts = last.get("timestamp_iso") or "(clock unsynced)"
        print(
            f"  Latest         : {last['temp_f']} °F ({last['temp_c']} °C), "
            f"{last['humidity_pct']}% RH, bat {last.get('battery_pct') or '?'}% @ {ts}"
        )
        print(f"  Range (all)    : min {min(temps_f):.1f} °F / max {max(temps_f):.1f} °F")


def main() -> int:
    ap = argparse.ArgumentParser(description="Incremental SwitchBot temperature history sync from Xteink X4 Classic")
    ap.add_argument("--host", default=None, help="Wi-Fi hostname/IP (default: crosspoint.local)")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help=f"Local CSV path (default: {DEFAULT_OUT})")
    args = ap.parse_args()

    if args.host is None:
        usb_src = find_usb_history()
        if usb_src is not None:
            added = sync_from_usb(usb_src, args.out)
            print_summary(args.out, added, f"USB {usb_src}")
            return 0

    host = args.host or "crosspoint.local"
    try:
        added = sync_from_wifi(host, args.out)
        print_summary(args.out, added, f"Wi-Fi {host}")
        return 0
    except urllib.error.URLError as e:
        print(
            f"Could not reach X4 Classic via USB mount or http://{host}: {e}\n"
            "Tip: Put the X4 Classic into File Transfer -> USB Drive (0 mA battery) "
            "or File Transfer -> Join Network, then run again.",
            file=sys.stderr,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
