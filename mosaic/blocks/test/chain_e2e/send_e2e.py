"""Plays the scenario of make_e2e.py into MOSAIC in real time (Windows Python, standard library only).

  python send_e2e.py <work dir>

Board packets (800 B) to 127.0.0.1:4210 at 3180 samples/s, IMU quaternions (13 floats, as the IMU nodes send them)
to 11003 (upper arm) and 11042 (forearm) at 50 Hz (posture changes as a 0.5 s ramp), a trial vector (15 doubles) to the Calibration port in the middle
of a phase that has one. Writes the start time of each phase (time.time()) to <work>/sent.json.
"""
import json
import math
import socket
import struct
import sys
import time

RAMP_S = 0.5  # posture changes over 0.5 s (the checks start 0.6 s into a phase)


def quat_from_matrix(r):
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1) * 2
        return (s / 4, (r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s)
    i = max(range(3), key=lambda k: r[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1 + r[i][i] - r[j][j] - r[k][k]) * 2
    q = [0.0] * 4
    q[0] = (r[k][j] - r[j][k]) / s
    q[1 + i] = s / 4
    q[1 + j] = (r[j][i] + r[i][j]) / s
    q[1 + k] = (r[k][i] + r[i][k]) / s
    return tuple(q)


def imu_quat(bone_deg):
    """IMU strapped with x along the bone towards the hand and -y facing forward (hanging arm), bone raised forward by
    bone_deg; world = robot base frame, up = +z, forward (towards the robot) = -x."""
    a = math.radians(bone_deg)
    up, fw = (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)
    x = [-math.cos(a) * up[i] + math.sin(a) * fw[i] for i in range(3)]
    y = [-(math.cos(a) * fw[i] + math.sin(a) * up[i]) for i in range(3)]
    z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
    return quat_from_matrix([[x[i], y[i], z[i]] for i in range(3)])


def main():
    work = sys.argv[1]
    sc = json.load(open(work + "\\scenario.json"))
    board = open(work + "\\board.bin", "rb").read()
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = sc["per_packet"] / sc["fs"]
    nbytes = sc["per_packet"] * 4 * 2
    sent, offset = [], 0
    t_next = time.time()
    t_imu = t_next
    prev = None
    for ph in sc["phases"]:
        start = time.time()
        old = prev or (ph["upper_arm_deg"], ph["elbow_deg"])
        prev = (ph["upper_arm_deg"], ph["elbow_deg"])
        sent.append({"name": ph["name"], "start": start})
        trial_due = ph["trial"] is not None
        for _ in range(ph["packets"]):
            while time.time() < t_next:
                time.sleep(0.001)
            tx.sendto(board[offset:offset + nbytes], ("127.0.0.1", 4210))
            offset += nbytes
            t_next += period
            now = time.time()
            while t_imu <= now:
                a = min(1.0, (t_imu - start) / RAMP_S)  # posture changes as a ramp, as an arm moves
                t = old[0] + a * (prev[0] - old[0])
                e = old[1] + a * (prev[1] - old[1])
                q_ua = imu_quat(t)
                q_fa = (1.0, 0.0, 0.0, 0.0) if ph["forearm_flat"] else imu_quat(t + e)
                tx.sendto(struct.pack("<13f", *q_ua, *[0.0] * 9), ("127.0.0.1", 11003))
                if ph["imu42"]:
                    tx.sendto(struct.pack("<13f", *q_fa, *[0.0] * 9), ("127.0.0.1", 11042))
                t_imu += 0.02
            if trial_due and now - start > ph["seconds"] / 2:
                tx.sendto(struct.pack("<15d", *ph["trial"]), ("127.0.0.1", sc["cal_port"]))
                sent[-1]["trial_sent"] = now
                trial_due = False
    sent.append({"name": "end", "start": time.time()})
    json.dump(sent, open(work + "\\sent.json", "w"), indent=1)
    print("sent", len(sent) - 1, "phases")


if __name__ == "__main__":
    main()
