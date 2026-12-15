"""Pipeline check of the projection blocks in MOSAIC (run_pipeline_check.sh): writes the test pipeline, the BodyRig
profile (MoBL link vectors, no DH offset) and a hand stiffness file into <dir>, and afterwards compares the last row of
each block log with an independent numpy computation for the posture sent by send_fake_inputs.py (upper arm hanging,
elbow 90 deg, lags 4 and -6 samples).
  python3 make_pipeline_check.py write <dir> <windows dir> <body_model.json>
  python3 make_pipeline_check.py check <dir>
"""
import csv
import json
import os
import shutil
import sys

import numpy as np

HAND = [0.005, -0.0687, 0.0122]  # 7 cm past the wrist along the forearm, ulna frame
KT = [[600, 10, 0], [10, 500, 5], [0, 5, 400]]
KR = [[20, 0, 0], [0, 25, 1], [0, 1, 30]]


def write(d, w, model):
    os.makedirs(os.path.join(d, "rig"), exist_ok=True)
    os.makedirs(os.path.join(d, "out"), exist_ok=True)
    shutil.copy(model, os.path.join(d, "body_model.json"))
    b = json.load(open(model))
    ua, fa = b["links"]["upper_arm"], b["links"]["forearm"]
    with open(os.path.join(d, "rig", "mobl_arm.txt"), "w") as f:
        f.write(f"{ua[0]}:{ua[1]}:{ua[2]}:1:0:0:0:-1:0:upper_arm\n{fa[0]}:{fa[1]}:{fa[2]}:1:0:0:0:0:1:forearm\n")
    json.dump({"kt": KT, "kr": KR}, open(os.path.join(d, "hand_stiffness.json"), "w"))
    out = w + "\\out\\"

    def blk(t, inputs, params):
        return {"Type": t, "Inputs": inputs, "Params": params, "Path": out}

    pipe = {
        "imuUA": {"Type": "UDPClient", "DesiredRate": 100, "Params": [51003, "float"]},
        "imuUAROT": {"Type": "Projector", "Inputs": ["imuUA"], "Params": ["0;1;2;3"]},
        "imuFA": {"Type": "UDPClient", "DesiredRate": 100, "Params": [51042, "float"]},
        "imuFAROT": {"Type": "Projector", "Inputs": ["imuFA"], "Params": ["0;1;2;3"]},
        "quats": {"Type": "Joiner", "Inputs": ["imuUAROT", "imuFAROT"], "Params": ["timerBlockName:imuUAROT"]},
        "BodyRig": {"Type": "BodyRig", "Inputs": ["quats"], "Params": ["", 2, w + "\\rig"]},
        "Sensors": {"Type": "UDPClient", "DesiredRate": 100, "Params": [51100, "float"]},
        "Speed": blk("WaveSpeed", ["Sensors"], ["features:0;3", "spacing_m:0.02", "sample_rate_hz:4100"]),
        "Muscles": blk("MuscleStiffness", ["Speed"], [w + "\\body_model.json", "rho:1060", "scale:3"]),
        "Geometry": blk("MuscleGeometry", ["BodyRig"], [w + "\\body_model.json", "segments:0;1", "torso:0;0;0"]),
        "Joints": blk("JointStiffness", ["Muscles", "Geometry"], ["stiffness:Muscles", "jacobian:Geometry"]),
        "Arm": blk("ArmJacobian", ["BodyRig"], ["segments:0;1", "hand:" + ";".join(map(str, HAND))]),
        "JointFromRobot": blk("RobotToJoint", ["Arm"], [w + "\\hand_stiffness.json", "jacobian:Arm"]),
    }
    json.dump(pipe, open(os.path.join(d, "pipeline.json"), "w"), indent=1)


def check(d):
    b = json.load(open(os.path.join(d, "body_model.json")))
    rz = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
    ua, fa = np.array(b["links"]["upper_arm"]), np.array(b["links"]["forearm"])
    rot, org = [np.eye(3), np.eye(3), rz], [np.zeros(3), np.zeros(3), ua]
    seg = {s: i for i, s in enumerate(b["segments"])}
    jm = np.zeros((len(b["muscles"]), 3 * len(b["joints"])))
    for i, m in enumerate(b["muscles"]):
        pts = [(seg[p["segment"]], org[seg[p["segment"]]] + rot[seg[p["segment"]]] @ np.array(p["p"])) for p in m["path"]]
        for n, jt in enumerate(b["joints"]):
            s = seg[jt["segment"]]
            for (sa, xa), (sb, xb) in zip(pts, pts[1:]):
                if (sa < s) != (sb < s):
                    xd, xp = (xa, xb) if sa >= s else (xb, xa)
                    jm[i, 3 * n:3 * n + 3] = np.cross(xd - org[s], (xp - xd) / np.linalg.norm(xp - xd))
                    break
    v = np.array([0.02 * 4100 / 4, 0.02 * 4100 / 6])
    k = np.array([3 * 1060 * v[m["pair"]] ** 2 * m["pcsa_cm2"] * 1e-4 / m["lopt_m"] for m in b["muscles"]])
    hand = ua + rz @ fa + rz @ np.array(HAND)
    ja = np.zeros((6, 6))
    for n, jc in enumerate([np.zeros(3), ua]):
        for a in range(3):
            e = np.eye(3)[a]
            ja[:3, 3 * n + a] = np.cross(e, hand - jc)
            ja[3:, 3 * n + a] = e
    k6 = np.zeros((6, 6))
    k6[:3, :3], k6[3:, 3:] = KT, KR
    expected = {"Speed": v, "Muscles": k, "Geometry": jm.ravel(), "Joints": (jm.T @ np.diag(k) @ jm).ravel(),
                "Arm": np.r_[hand, ja.ravel()], "JointFromRobot": (ja.T @ k6 @ ja).ravel()}
    fails = 0
    for name, ref in expected.items():
        rows = [r for r in csv.reader(open(os.path.join(d, "out", name + ".csv"))) if r]
        got = np.array([float(x) for x in rows[-1][1:]])
        if name == "JointFromRobot":
            got = got[2:]  # [trial, code, K_q]
        err = np.max(np.abs(got - ref)) / np.max(np.abs(ref)) if len(got) == len(ref) else np.inf
        ok = err < 1e-6  # quaternions travel as float32
        fails += not ok
        print(f"{'PASS' if ok else 'FAIL'} {name}: {len(rows)} rows, largest relative error {err:.1e}")
    print("ALL PASS" if fails == 0 else f"{fails} FAILED")
    return fails


if __name__ == "__main__":
    if sys.argv[1] == "write":
        write(*sys.argv[2:5])
    else:
        sys.exit(1 if check(sys.argv[2]) else 0)
