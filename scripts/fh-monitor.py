#!/usr/bin/env python3
"""Live VR Flight-Recorder & Telemetry Inspector for FrameHands Virtual Controllers."""
import argparse
import os
from pathlib import Path
import struct
import sys
import time


def data_dir() -> Path:
    if sys.platform == "win32":
        return Path(os.environ.get("LOCALAPPDATA", "C:/Users/Public")) / "FrameHands"
    return Path.home() / ".config/framehands"


def runtime_dir() -> Path:
    if sys.platform == "win32":
        return data_dir()
    xdg = os.environ.get("XDG_RUNTIME_DIR")
    return (Path(xdg) / "framehands") if xdg else data_dir()


def read_snapshot():
    p = runtime_dir() / "live_frame.bin"
    if not p.exists():
        return None
    raw = p.read_bytes()
    if len(raw) < 92 + 1460:
        return None
    magic, ver, seq, ts_ms = struct.unpack_from("<IIQQ", raw, 0)
    if magic != 0x46484C53 or (seq & 1):
        return None
    hmd_pos = struct.unpack_from("<ddd", raw, 24)
    wf_off = 24 + 56
    _, _, wseq, age_us, _ = struct.unpack_from("<8sIQII", raw, wf_off)
    hands = []
    for s in range(2):
        ho = wf_off + 28 + s * 716
        tr, st, fit, gf, hid, conf, gr, pd0, pd1 = struct.unpack_from("<BBBBIffff", raw, ho)
        knuckle = struct.unpack_from("<fff", raw, ho + 24 + 5 * 12)
        tip = struct.unpack_from("<fff", raw, ho + 24 + 8 * 12)
        hands.append({
            "tracked": tr, "stereo": st, "fitted": fit, "id": hid,
            "conf": conf, "pinch_mm": pd0 * 1000.0, "knuckle": knuckle, "tip": tip
        })
    return {"ts_ms": ts_ms, "wseq": wseq, "age_us": age_us, "hmd": hmd_pos, "hands": hands}


def print_summary(lines: int = 35):
    d = data_dir()
    print(f"=== FrameHands Settings ({d / 'controller_settings.ini'}) ===")
    sp = d / "controller_settings.ini"
    if sp.exists():
        print(sp.read_text(encoding="utf-8", errors="ignore").strip())

    snap = read_snapshot()
    if snap:
        print(f"\n=== Latest Hand Frame (seq={snap['wseq']}, age={snap['age_us']}us, HMD={tuple(round(v,2) for v in snap['hmd'])}) ===")
        for idx, name in enumerate(("LEFT ", "RIGHT")):
            h = snap["hands"][idx]
            print(f"  {name}: tracked={h['tracked']} stereo={h['stereo']} fit={h['fitted']} "
                  f"conf={h['conf']:.2f} pinch={h['pinch_mm']:.1f}mm knuckle={tuple(round(v,3) for v in h['knuckle'])}")

    log_p = d / "vr_events.log"
    print(f"\n=== Recent VR Flight-Recorder Events ({log_p}) ===")
    if log_p.exists():
        tail = log_p.read_text(encoding="utf-8", errors="ignore").splitlines()[-lines:]
        for ln in tail:
            print(" ", ln)
    else:
        print("  (no vr_events.log yet)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--watch", type=float, default=0.0, help="Watch live for N seconds")
    ap.add_argument("--lines", type=int, default=35)
    args = ap.parse_args()

    if args.watch <= 0:
        print_summary(args.lines)
        return 0

    t0 = time.monotonic()
    while time.monotonic() - t0 < args.watch:
        snap = read_snapshot()
        if snap:
            l, r = snap["hands"]
            print(f"seq={snap['wseq']:6d} | L(tr={l['tracked']} st={l['stereo']} c={l['conf']:.2f} p={l['pinch_mm']:4.1f}mm z={l['knuckle'][2]:+.2f}) "
                  f"| R(tr={r['tracked']} st={r['stereo']} c={r['conf']:.2f} p={r['pinch_mm']:4.1f}mm z={r['knuckle'][2]:+.2f})", flush=True)
        time.sleep(0.20)
    return 0


if __name__ == "__main__":
    sys.exit(main())
