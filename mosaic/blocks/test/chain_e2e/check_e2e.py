"""Checks the logs of the end-to-end run (make_e2e.py, send_e2e.py, MOSAIC pipeline runner) phase by phase against an
independent computation (posture, muscle paths and Jacobians by finite differences from the body model file, via
test/model_check/verify_model.py's Arm).

  python3 check_e2e.py <work dir>
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model_check"))
from verify_model import Arm  # noqa: E402

FAILS, KNOWN = [], []


def check(name, ok, detail="", known=False):
    tag = "PASS" if ok else ("KNOWN" if known else "FAIL")
    print(f"{tag:5s} {name}" + (f"  [{detail}]" if detail else ""))
    if not ok:
        (KNOWN if known else FAILS).append(name)


def load(work, f):
    rows = []
    for line in open(os.path.join(work, "logs", f)):
        try:
            rows.append([float(x) for x in line.split(",")])
        except ValueError:
            pass
    return np.array(rows)


def param(blk, key):
    return float(next(p for p in blk["Params"] if str(p).startswith(key + ":")).split(":")[1])


def jacobians(arm, body):
    h = 1e-6
    jm = np.zeros((len(body["muscles"]), 6))
    ja = np.zeros((6, 6))
    for c in range(6):
        dp, dm = np.zeros(6), np.zeros(6)
        dp[c], dm[c] = h, -h
        for i, m in enumerate(body["muscles"]):
            jm[i, c] = -(arm.length_after(m, dp) - arm.length_after(m, dm)) / (2 * h)
        hp, rp = arm.hand_after(dp)
        hm, rm = arm.hand_after(dm)
        ja[:3, c] = (hp - hm) / (2 * h)
        w = rp @ rm.T
        ja[3:, c] = np.array([w[2, 1] - w[1, 2], w[0, 2] - w[2, 0], w[1, 0] - w[0, 1]]) / 2 / (2 * h)
    return jm, ja


def main():
    work = sys.argv[1]
    sc = json.load(open(os.path.join(work, "scenario.json")))
    sent = json.load(open(os.path.join(work, "sent.json")))
    pipe = json.load(open(os.path.join(work, "pipeline.json")))
    body = json.load(open(os.path.join(work, "body_model.json")))
    fs, d = param(pipe["Speed"], "sample_rate_hz"), param(pipe["Speed"], "spacing_m")
    lmin, lmax = param(pipe["Speed"], "lag_min"), param(pipe["Speed"], "lag_max")
    rho, c = param(pipe["Muscles"], "rho"), param(pipe["Muscles"], "scale")
    gain = np.array([c * rho * m["pcsa_cm2"] * 1e-4 / m["lopt_m"] for m in body["muscles"]])
    pair = [m["pair"] for m in body["muscles"]]
    hand = [float(x) for x in next(p for p in pipe["Arm"]["Params"] if str(p).startswith("hand:"))[5:].split(";")]
    torso = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], float)  # MoBL axes in the robot frame (ArmModel.SessionTorso)
    S, P, V, K, J, R = (load(work, f) for f in ("Sensors.csv", "Posture.csv", "Speed.csv", "Muscles.csv",
                                                "Joints.csv", "JointFromRobot.csv"))
    prev_v = None
    for i, ph in enumerate(sc["phases"]):
        t0, t1 = sent[i]["start"] + 0.6, sent[i + 1]["start"]  # 0.6 s: buffer (1000 samples) and filters refilled
        sel = lambda a: a[(a[:, 0] > t0) & (a[:, 0] < t1)]
        s, p, v, k, jj = sel(S), sel(P), sel(V), sel(K), sel(J)
        name = ph["name"]
        print(f"\n== {name}: true lags {ph['biceps_lag']} / {ph['forearm_lag']}, posture {ph['upper_arm_deg']}/"
              f"{ph['elbow_deg']}, IMU 42 {'on' if ph['imu42'] else 'OFF'}{', forearm IMU flat' if ph['forearm_flat'] else ''}"
              f", vibrator {'on' if ph['vibrator'] else 'OFF'}  ({len(s)} sensor rows)")
        lags = np.column_stack([s[:, 1], s[:, 4]])
        # 1 lag found by MOSAIC's CrossCorrelation
        if ph["vibrator"]:
            for col, true, lab in ((0, ph["biceps_lag"], "biceps"), (1, ph["forearm_lag"], "forearm")):
                found = np.unique(lags[:, col]).astype(int)
                if abs(true) <= 36:
                    check(f"{name}: {lab} lag found = whole sample nearest the true {true}",
                          np.all(np.abs(lags[:, col] - true) <= 0.5 + 1e-9) or (true % 1 and np.all(np.abs(lags[:, col] - true) < 1)),
                          f"found {found.tolist()}")
                else:
                    check(f"{name}: {lab} true lag {true} outside the search window +-36: what MOSAIC returns",
                          False, f"found {found.tolist()} (not a wave of this delay)", known=True)
        else:
            check(f"{name}: no vibration -> the chain should not report a wave speed",
                  False, f"MOSAIC lags {np.unique(lags[:, 0]).astype(int).tolist()[:6]}... / "
                         f"{np.unique(lags[:, 1]).astype(int).tolist()[:6]}...; speed median {np.round(np.median(v[:, 1:], 0), 2)} m/s "
                         f"-> stiffness from noise", known=True)
        # 2 speed from the logged lags (hold below lag_min, clip at lag_max)
        ok = True
        exp_last = None
        for row in v:
            src = s[s[:, 0] <= row[0]]
            if not len(src):
                continue
            lg = src[-1, [1, 4]]
            exp = []
            for col in range(2):
                if abs(lg[col]) < lmin:
                    before = V[V[:, 0] < row[0]]
                    exp.append(before[-1, 1 + col] if len(before) else row[1 + col])  # the block's own last value
                else:
                    exp.append(d * fs / min(abs(lg[col]), lmax))
            exp_last = exp
            ok &= np.allclose(row[1:3], exp, rtol=1e-6)
        check(f"{name}: speed = d f_s/|lag| (held below lag_min {lmin:.0f}, clipped at {lmax:.0f})", ok,
              f"last {np.round(v[-1, 1:3], 3).tolist()} m/s")
        if len(v):
            prev_v = v[-1, 1:3]
        # 3 muscle stiffness
        okk = all(np.allclose(row[1:], gain * vv[np.array(pair)] ** 2, rtol=1e-6)
                  for row in k for vv in [V[V[:, 0] <= row[0]][-1, 1:3]] if len(V[V[:, 0] <= row[0]]))
        check(f"{name}: muscle k = c rho v^2 PCSA/l_opt", okk)
        # 4 posture from the IMU quaternions
        t_true, e_true = ph["upper_arm_deg"], ph["elbow_deg"]
        ang = p[:, -2:]
        if ph["imu42"]:
            check(f"{name}: posture from the IMUs = {t_true}/{e_true}", np.allclose(ang, [t_true, e_true], atol=1e-3),
                  f"{np.unique(np.round(ang, 2), axis=0).tolist()}")
        else:
            prev = sc["phases"][i - 1]
            ang = P[P[:, 0] < t1][-1:, -2:]  # posture in force during the phase: the last one published
            # one IMU period (20 ms) of the 0.5 s ramp may pass before the forearm stops: 1.2 deg
            held = len(p) == 0 and np.allclose(ang, [prev["upper_arm_deg"], prev["elbow_deg"]], atol=2.0)
            check(f"{name}: IMU 42 silent -> last posture held ({prev['upper_arm_deg']}/{prev['elbow_deg']}), no stale "
                  f"forearm mixed with the new upper arm", held,
                  f"{len(p)} new posture rows, posture in force {np.round(ang, 1).tolist()}, arm at {t_true}/{e_true}")
            imu = load(work, "IMU.csv")
            gap = imu[(imu[:, 0] > sent[i]["start"] + 0.3) & (imu[:, 0] < sent[i + 1]["start"])]
            check(f"{name}: IMU block publishes nothing while IMU 42 is silent (gap visible in IMU.csv)", len(gap) == 0,
                  f"{len(gap)} rows")
        # 5 joint stiffness at the logged posture, independent geometry
        tp, ep = P[P[:, 0] < t1][-1, -2:]
        arm = Arm(body, torso, tp, ep, hand)
        jm, ja = jacobians(arm, body)
        krow = K[K[:, 0] <= jj[-1, 0]][-1, 1:]
        kj = jm.T @ np.diag(krow) @ jm
        check(f"{name}: K_joint = J_m^T diag(k) J_m at the logged posture {tp:.0f}/{ep:.0f} (independent J_m)",
              np.allclose(jj[-1, 1:].reshape(6, 6), kj, rtol=1e-5, atol=1e-9),
              f"elbow flexion {jj[-1, 1:].reshape(6, 6)[4, 4]:.3f} Nm/rad")
        # 6 robot side, once per trial
        if ph["trial"] is not None:
            tr = np.array(ph["trial"])
            rows = R[(R[:, 1] == tr[0])]
            k6 = np.zeros((6, 6))
            sym = lambda a: np.array([[a[0], a[3], a[4]], [a[3], a[1], a[5]], [a[4], a[5], a[2]]])
            k6[:3, :3], k6[3:, 3:] = sym(tr[3:9]), sym(tr[9:15])
            check(f"{name}: JointFromRobot = J_arm^T K6 J_arm for trial {tr[0]:.0f} at {tp:.0f}/{ep:.0f} (independent J_arm)",
                  len(rows) == 1 and np.allclose(rows[0, 3:].reshape(6, 6), ja.T @ k6 @ ja, rtol=1e-5, atol=1e-6),
                  f"{len(rows)} row(s), elbow flexion {rows[0, 3:].reshape(6, 6)[4, 4]:.1f} Nm/rad" if len(rows) else "no row")
    print(f"\n{len(FAILS)} FAIL, {len(KNOWN)} KNOWN (behaviour to fix, not a computation error)")
    for k_ in KNOWN:
        print("  KNOWN:", k_)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
