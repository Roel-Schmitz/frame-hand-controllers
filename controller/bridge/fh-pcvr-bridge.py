#!/usr/bin/env python3
"""Zero-dependency Steam Frame -> PCVR UDP Hand Skeleton Bridge (FHWIRE01).

Reads sequence-locked /run/user/$UID/framehands/hands (FHHANDS1 v2) and gestures (FHGEST01 v3)
published in HMD-local space by fh-hands, and streams compact single-MTU (< 1472 B) binary
frames over the 6GHz direct AP link or Wi-Fi LAN to Windows 11 driver_framehands.dll.
"""
import argparse
import os
from pathlib import Path
import socket
import struct
import sys
import time

FH_HANDS_V1_SIZE = 64 + 2 * 272 + 64 * 32  # 2656 bytes
FH_FIT_SIZE = 1024
FH_HANDS_V2_SIZE = FH_HANDS_V1_SIZE + 2 * FH_FIT_SIZE  # 4704 bytes
FH_GESTURES_V2_SIZE = 64 + 4 * 64
FH_GESTURES_V3_SIZE = 64 + 6 * 64

WIRE_MAGIC = b"FHWIRE01"
HELLO_MAGIC = b"FHHELLO1"
EMPTY_HAND_BYTES = b"\x00" * 716


def read_seq_locked(path: Path, magic: bytes, min_size: int):
    try:
        with path.open("rb") as f:
            buf = f.read(FH_HANDS_V2_SIZE + 64)
            if len(buf) < min_size or buf[:8] != magic:
                return None
            seq1 = struct.unpack_from("<Q", buf, 16)[0]
            if seq1 & 1:
                return None
            f.seek(16)
            seq2_bytes = f.read(8)
            if len(seq2_bytes) < 8:
                return None
            seq2 = struct.unpack("<Q", seq2_bytes)[0]
            return buf if seq1 == seq2 else None
    except OSError:
        return None


def pack_wire_hand(hands_buf: bytes, hand_idx: int, has_v2: bool, gest_buf):
    h_off = 64 + hand_idx * 272
    hid, flags, conf = struct.unpack_from("<IIf", hands_buf, h_off)
    side = 1 if (flags & 1) else 0
    stereo = 1 if (flags & 2) else 0
    pts_bytes = hands_buf[h_off + 16 : h_off + 16 + 252]

    fitted = 0
    jquat_bytes = b"\x00" * 336
    angles_bytes = b"\x00" * 104
    pinch_d0, pinch_d1 = 1.0, 1.0

    if has_v2:
        fit_off = FH_HANDS_V1_SIZE + hand_idx * FH_FIT_SIZE
        _, fit_flags = struct.unpack_from("<II", hands_buf, fit_off)
        if fit_flags & 1:
            fitted = 1
            pts_chunks = []
            jq_chunks = []
            j_base = fit_off + 16
            for j in range(21):
                jo = j_base + j * 32
                pts_chunks.append(hands_buf[jo : jo + 12])
                jq_chunks.append(hands_buf[jo + 16 : jo + 32])
            pts_bytes = b"".join(pts_chunks)
            jquat_bytes = b"".join(jq_chunks)
            ang_off = fit_off + 16 + 21 * 32 + 20 * 4  # 768
            angles_bytes = hands_buf[ang_off : ang_off + 104]
            pd_off = ang_off + 104 + 16 + 12 + 12  # 912
            pinch_d0, pinch_d1 = struct.unpack_from("<ff", hands_buf, pd_off)

    g_flags = 0
    grip_strength = 0.0
    if gest_buf and len(gest_buf) >= FH_GESTURES_V2_SIZE:
        g_ver = struct.unpack_from("<I", gest_buf, 8)[0]
        p_flags = struct.unpack_from("<I", gest_buf, 64 + side * 64)[0]
        if p_flags & 2:
            g_flags |= 1
        gr_flags = struct.unpack_from("<I", gest_buf, 192 + side * 64)[0]
        grip_strength = struct.unpack_from("<f", gest_buf, 192 + side * 64 + 36)[0]
        if gr_flags & 2:
            g_flags |= 4
        if g_ver >= 3 and len(gest_buf) >= FH_GESTURES_V3_SIZE:
            p2_flags = struct.unpack_from("<I", gest_buf, 320 + side * 64)[0]
            if p2_flags & 2:
                g_flags |= 2

    hdr = struct.pack("<BBBBIffff", 1, stereo, fitted, g_flags, hid, conf, grip_strength, pinch_d0, pinch_d1)
    return side, hdr + pts_bytes + jquat_bytes + angles_bytes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", action="append", default=[], help="Static PC IP target(s)")
    ap.add_argument("--port", type=int, default=19470)
    ap.add_argument("--hello-port", type=int, default=19471)
    args = ap.parse_args()

    uid = os.getuid()
    run_dir = Path(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{uid}")) / "framehands"
    hands_path = run_dir / "hands"
    gest_path = run_dir / "gestures"

    send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    hello_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    hello_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    hello_sock.setblocking(False)
    hello_sock.bind(("0.0.0.0", args.hello_port))

    static_targets = [(ip, args.port) for ip in args.target]
    discovered = None
    last_hello_t = 0.0
    last_shm_seq = -1
    wire_seq = 0
    last_keepalive_t = 0.0

    print(f"fh-pcvr-bridge: ready (listening on :{args.hello_port}, static={static_targets})", flush=True)

    while True:
        now = time.monotonic()
        while True:
            try:
                data, addr = hello_sock.recvfrom(128)
                if len(data) >= 10 and data[:8] == HELLO_MAGIC:
                    dport = struct.unpack_from("<H", data, 8)[0] or args.port
                    peer = (addr[0], dport)
                    if discovered != peer:
                        print(f"fh-pcvr-bridge: discovered PCVR host {peer[0]}:{peer[1]}", flush=True)
                    discovered = peer
                    last_hello_t = now
            except BlockingIOError:
                break
            except OSError:
                break

        if discovered and (now - last_hello_t) > 12.0:
            discovered = None

        sent_frame = False
        hbuf = read_seq_locked(hands_path, b"FHHANDS1", FH_HANDS_V1_SIZE)
        if hbuf:
            ver, _, seq, cap_ns, pub_ns, nhands = struct.unpack_from("<IIQQQI", hbuf, 8)
            age_ns = time.monotonic_ns() - pub_ns
            if seq != last_shm_seq and age_ns < 500_000_000:
                last_shm_seq = seq
                gbuf = read_seq_locked(gest_path, b"FHGEST01", FH_GESTURES_V2_SIZE)
                has_v2 = ver >= 2 and len(hbuf) >= FH_HANDS_V2_SIZE
                slots = [EMPTY_HAND_BYTES, EMPTY_HAND_BYTES]
                for i in range(min(nhands, 2)):
                    side, packed = pack_wire_hand(hbuf, i, has_v2, gbuf)
                    slots[side] = packed
                cap_age_us = max(0, min(250_000, (pub_ns - cap_ns) // 1000))
                wire_seq += 1
                pkt = struct.pack("<8sIQII", WIRE_MAGIC, 1, wire_seq, cap_age_us, 0) + slots[0] + slots[1]

                dests = list(static_targets)
                if discovered and discovered not in dests:
                    dests.append(discovered)
                for dst in dests:
                    try:
                        send_sock.sendto(pkt, dst)
                    except OSError:
                        pass
                sent_frame = True
                last_keepalive_t = now

        # Send 5 Hz idle keepalive when headset cameras are sleeping so PCVR shows live link status
        if not sent_frame and (now - last_keepalive_t) >= 0.20:
            last_keepalive_t = now
            wire_seq += 1
            pkt = struct.pack("<8sIQII", WIRE_MAGIC, 1, wire_seq, 0, 1) + EMPTY_HAND_BYTES + EMPTY_HAND_BYTES
            dests = list(static_targets)
            if discovered and discovered not in dests:
                dests.append(discovered)
            for dst in dests:
                try:
                    send_sock.sendto(pkt, dst)
                except OSError:
                    pass

        time.sleep(0.006)


if __name__ == "__main__":
    sys.exit(main())
