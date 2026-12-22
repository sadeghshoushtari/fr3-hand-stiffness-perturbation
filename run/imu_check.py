#!/usr/bin/env python3
"""Complete check of the two arm IMUs (BodyRig 2 nodes: IMU 3 upper arm -> UDP 11003, IMU 42 forearm -> UDP 11042).

Close MOSAIC / end any session first (run/stop.sh): they hold the same ports. This script sends the IMUs' start
command itself every 4 s (ROT3on ROT42on ALL3on ALL42on to 192.168.0.255:11000), as the session's imu window does.

  python3 run/imu_check.py stream [minutes, default 10]
      IMUs switched on, lying still (anywhere, not strapped). Every 10 s one line per IMU: packets/s and gaps.
      At the end per IMU: rate, gaps > 0.25 s, longest gap, whether and when it stopped, bad quaternions,
      gravity reading, tilt drift (what the posture uses) and heading drift (not used, information only).
      PASS: sending until the end, no gap > 0.5 s, >= 50 packets/s, quaternions valid, tilt drift < 2 deg.
  python3 run/imu_check.py poses
      IMUs strapped as for a session (long side x along the bone towards the hand, -y facing forward). Five poses,
      Enter to start each, 2 s to settle, 5 s recorded. Upper-arm and elbow angles computed as in MOSAIC
      (ArmModel.BoneAngle: angle of the IMU's x axis from straight down, positive forward; elbow = forearm angle minus
      upper-arm angle; "view" = share of gravity in the bending plane, below 34 % the IMU is too flat to read).
      PASS per pose: both angles within 15 deg of the pose, view >= 34 %, steady (sd < 2 deg).

Files: <thesis>/sessions/imu_check_<date>_<time>_<mode>/ raw.csv (every packet) and summary.txt.
"""
import math
import os
import select
import socket
import struct
import sys
import time

IMUS = {11003: "IMU 3 (upper arm)", 11042: "IMU 42 (forearm)"}
START = (b"ROT3on", b"ROT42on", b"ALL3on", b"ALL42on")
COMMAND = ("192.168.0.255", 11000)
FLAT = 0.34
POSES = [
    ("A", "arm hanging straight down beside the body, elbow straight, palm facing the thigh", 0, 0),
    ("B", "upper arm hanging down, elbow bent 90 deg, forearm pointing straight forward, thumb up", 0, 90),
    ("C", "whole arm straight forward at shoulder height, elbow straight, thumb up", 90, 0),
    ("D", "session posture: upper arm straight forward at shoulder height, forearm pointing up (elbow 90)", 90, 90),
    ("E", "second posture: upper arm 60 deg forward (between down and horizontal), elbow 90 deg", 60, 90),
]


def out_dir(mode):
    base = os.path.expanduser("~/Mohammadsadegh_Shoushtaridehshal_Master_Thesis/sessions")
    if not os.path.isdir(base):
        base = os.getcwd()
    d = os.path.join(base, time.strftime("imu_check_%Y%m%d_%H%M%S_") + mode)
    os.makedirs(d)
    return d


def open_ports():
    socks = {}
    for port in IMUS:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("", port))
        except OSError as e:
            sys.exit(f"port {port} busy ({e}): close MOSAIC / end the session (run/stop.sh) and start again")
        s.setblocking(False)
        socks[s] = port
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    return socks, cmd


def send_start(cmd):
    for word in START:
        try:
            cmd.sendto(word, COMMAND)
        except OSError:
            pass


def up_vector(q):
    """vertical (up) in the IMU's axes, from the quaternion w, x, y, z (same formula as ArmModel.UpInBonePlane)."""
    w, x, y, z = q
    n2 = w * w + x * x + y * y + z * z
    return (2 * (x * z - w * y) / n2, 2 * (y * z + w * x) / n2, (w * w - x * x - y * y + z * z) / n2)


def bone_angle(q):
    ux, uy, _ = up_vector(q)
    return math.degrees(math.atan2(-uy, -ux)), math.hypot(ux, uy)


def heading(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def angle_between(a, b):
    na, nb = math.sqrt(sum(v * v for v in a)), math.sqrt(sum(v * v for v in b))
    c = sum(p * q for p, q in zip(a, b)) / (na * nb)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def mean_vec(vs):
    n = len(vs)
    return tuple(sum(v[i] for v in vs) / n for i in range(3))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class Recorder:
    def __init__(self, socks, cmd, raw_path):
        self.socks, self.cmd = socks, cmd
        self.raw = open(raw_path, "w")
        self.raw.write("t,port,ip,qw,qx,qy,qz,ax,ay,az,gx,gy,gz,mx,my,mz\n")
        self.data = {p: [] for p in IMUS}       # (t, 13 floats)
        self.ip = {p: None for p in IMUS}
        self.bad_size = {p: 0 for p in IMUS}
        self.last_cmd = 0.0

    def poll(self, until):
        while True:
            now = time.time()
            if now - self.last_cmd > 4.0:
                send_start(self.cmd)
                self.last_cmd = now
            if now >= until:
                return
            r, _, _ = select.select(list(self.socks), [], [], min(0.1, until - now))
            for s in r:
                while True:
                    try:
                        pkt, addr = s.recvfrom(2048)
                    except BlockingIOError:
                        break
                    t = time.time()
                    p = self.socks[s]
                    if len(pkt) < 52:
                        self.bad_size[p] += 1
                        continue
                    v = struct.unpack("<13f", pkt[:52])
                    self.ip[p] = addr[0]
                    self.data[p].append((t, v))
                    self.raw.write(f"{t:.4f},{p},{addr[0]}," + ",".join(f"{x:.5f}" for x in v) + "\n")


def stream(minutes):
    d = out_dir("stream")
    socks, cmd = open_ports()
    rec = Recorder(socks, cmd, os.path.join(d, "raw.csv"))
    t0 = time.time()
    t_end = t0 + 60.0 * minutes
    print(f"stream check for {minutes:g} min: IMUs on, lying still. Ctrl+C ends early. Output: {d}")
    last = {p: 0 for p in IMUS}
    try:
        while time.time() < t_end:
            rec.poll(min(t_end, time.time() + 10.0))
            el = time.time() - t0
            parts = []
            for p, name in IMUS.items():
                rows = rec.data[p]
                new = len(rows) - last[p]
                last[p] = len(rows)
                age = time.time() - rows[-1][0] if rows else float("inf")
                state = "no data yet" if not rows else ("STOPPED %.0f s ago" % age if age > 1.0 else "sending")
                parts.append(f"{name}: {new / 10.0:5.0f} /s, {state}")
            print(f"{el:5.0f} s | " + " | ".join(parts), flush=True)
    except KeyboardInterrupt:
        print("ended early")
    rec.raw.close()
    t_stop = time.time()
    lines = [f"IMU stream check {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t0))}, "
             f"{(t_stop - t0) / 60:.1f} min"]
    verdict = []
    for p, name in IMUS.items():
        rows = rec.data[p]
        if len(rows) < 10:
            lines.append(f"{name}: NO DATA (port {p})")
            verdict.append(f"{name} FAIL (no data)")
            continue
        ts = [r[0] for r in rows]
        gaps = [(ts[i - 1], ts[i] - ts[i - 1]) for i in range(1, len(ts)) if ts[i] - ts[i - 1] > 0.25]
        longest = max((g for _, g in gaps), default=0.0)
        stopped = t_stop - ts[-1] > 1.0
        span = ts[-1] - ts[0]
        rate = (len(ts) - 1) / span if span > 0 else 0.0
        qn = [math.sqrt(sum(x * x for x in r[1][:4])) for r in rows]
        badq = sum(1 for n in qn if abs(n - 1.0) > 0.1)
        acc = sorted(math.sqrt(sum(x * x for x in r[1][4:7])) for r in rows)
        g_med = acc[len(acc) // 2]
        good = [r for r, n in zip(rows, qn) if abs(n - 1.0) <= 0.1]
        tilt = head = float("nan")
        if len(good) > 200:
            first = [r for r in good if r[0] < good[0][0] + 10.0]
            lastw = [r for r in good if r[0] > good[-1][0] - 10.0]
            tilt = angle_between(mean_vec([up_vector(r[1][:4]) for r in first]),
                                 mean_vec([up_vector(r[1][:4]) for r in lastw]))
            h1 = sum(heading(r[1][:4]) for r in first) / len(first)
            h2 = sum(heading(r[1][:4]) for r in lastw) / len(lastw)
            head = abs(wrap(h2 - h1))
        ok = (not stopped) and longest <= 0.5 and rate >= 50 and badq <= 0.001 * len(rows) and tilt < 2.0
        lines.append(f"{name} from {rec.ip[p]}: {len(rows)} packets, {rate:.1f} /s, first {ts[0] - t0:.1f} s, last "
                     f"{ts[-1] - t0:.1f} s{' (STOPPED before the end)' if stopped else ''}; gaps > 0.25 s: {len(gaps)}, "
                     f"longest {longest:.2f} s; bad quaternions {badq}; short packets {rec.bad_size[p]}; gravity "
                     f"{g_med:.2f} m/s2; tilt drift {tilt:.2f} deg; heading drift {head:.1f} deg (not used)")
        for when, g in gaps[:20]:
            lines.append(f"    gap {g:.2f} s at {when - t0:.1f} s")
        verdict.append(f"{name} {'PASS' if ok else 'FAIL'}")
    lines.append("VERDICT: " + ", ".join(verdict))
    text = "\n".join(lines)
    print("\n" + text)
    with open(os.path.join(d, "summary.txt"), "w") as f:
        f.write(text + "\n")


def poses():
    d = out_dir("poses")
    socks, cmd = open_ports()
    rec = Recorder(socks, cmd, os.path.join(d, "raw.csv"))
    print(f"pose check: IMUs strapped as for a session. Output: {d}")
    rec.poll(time.time() + 3.0)
    missing = [IMUS[p] for p in IMUS if not rec.data[p]]
    if missing:
        print("no data from " + ", ".join(missing) + " - switch it on / charge it; continuing anyway")
    lines = [f"IMU pose check {time.strftime('%Y-%m-%d %H:%M:%S')}"]
    verdict = []
    for key, text, up_exp, el_exp in POSES:
        input(f"\npose {key}: {text}\n  (expected upper arm {up_exp} deg, elbow {el_exp} deg) - Enter when ready ")
        rec.poll(time.time() + 2.0)
        t_a = time.time()
        rec.poll(t_a + 5.0)
        got = {}
        for p in IMUS:
            rows = [r for r in rec.data[p] if r[0] >= t_a and abs(math.sqrt(sum(x * x for x in r[1][:4])) - 1) < 0.1]
            got[p] = rows
        if not got[11003] or not got[11042]:
            msg = f"pose {key}: NO DATA from " + ", ".join(IMUS[p] for p in IMUS if not got[p])
            print("  " + msg)
            lines.append(msg)
            verdict.append(f"{key} FAIL")
            continue
        ua = [bone_angle(r[1][:4]) for r in got[11003]]
        fa = [bone_angle(r[1][:4]) for r in got[11042]]
        u = sum(a for a, _ in ua) / len(ua)
        f_ = sum(a for a, _ in fa) / len(fa)
        el = wrap(f_ - u)
        sd_u = math.sqrt(sum((a - u) ** 2 for a, _ in ua) / len(ua))
        sd_f = math.sqrt(sum((a - f_) ** 2 for a, _ in fa) / len(fa))
        vu = sum(v for _, v in ua) / len(ua)
        vf = sum(v for _, v in fa) / len(fa)
        ok = abs(wrap(u - up_exp)) <= 15 and abs(wrap(el - el_exp)) <= 15 and min(vu, vf) >= FLAT and max(sd_u, sd_f) < 2
        msg = (f"pose {key}: upper arm {u:6.1f} deg (expected {up_exp}), elbow {el:6.1f} deg (expected {el_exp}); view "
               f"{vu * 100:3.0f} % / {vf * 100:3.0f} %; sd {sd_u:.1f} / {sd_f:.1f} deg; packets {len(ua)} / {len(fa)}: "
               f"{'PASS' if ok else 'FAIL'}")
        print("  " + msg)
        lines.append(msg)
        verdict.append(f"{key} {'PASS' if ok else 'FAIL'}")
    rec.raw.close()
    lines.append("VERDICT: " + ", ".join(verdict))
    text = "\n".join(lines)
    print("\n" + text)
    with open(os.path.join(d, "summary.txt"), "w") as f:
        f.write(text + "\n")


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in ("stream", "poses"):
        sys.exit(__doc__)
    if sys.argv[1] == "stream":
        stream(float(sys.argv[2]) if len(sys.argv) > 2 else 10.0)
    else:
        poses()
