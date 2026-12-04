"""Reference data for the C# check of StiffnessProjectionModel (Program.cs in this folder).

  python make_reference.py <out_dir> [--model <stiffness_projection.json> --sensors <sensors.csv>]

Writes per case <case>_model.json, <case>_features.csv and <case>_expected.csv (projection/mosaic_export.py run packet
by packet, the reference of the block):
  log     a fitted session model (--model) on the recorded feature vectors of that session (--sensors), if given
  speed2  the prior model with a 45 Hz wave-speed index on synthetic packets: wave speeds 1.5-12 m/s through the
          20 mm pair, random phases, packets without phase (0, 0) and short vectors
  phase   the same packets with the phase index, single index on the biceps
  v2      model file format 2 (geometry evaluated by the block, own arm lengths and posture, index direction per pair)
  window  v2 with an index window per pair (window_high_deg, as the calibration writes it)
  v3      model file format 3 (hand_model.HandModel: one drive, 6x6 hand stiffness, commands from the projection),
          own arm lengths, posture, handle offset and reduction "mean"; v3vol the same with the volume reduction
  v4      model file format 4 (two drives: biceps -> arm groups, forearm -> wrist joints; pairs biceps, forearm);
          v4vol the same with the volume reduction
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

# projection/ (mosaic_export.py and the model) sits in a parent folder of this one
sys.path.insert(0, str(next(p / "projection" for p in Path(__file__).resolve().parents
                            if (p / "projection" / "mosaic_export.py").exists())))
import mosaic_export as mx  # noqa: E402
from fit_model_from_perturbation import session_posture  # noqa: E402
from arm_model import ArmModel  # noqa: E402
from stiffness_model import PRIOR, StiffnessModel  # noqa: E402
from hand_model import EQUAL_INPUT, GROUPS3, PAIRS3, WRIST_INPUT, HandModel  # noqa: E402


def write(out, case, data, packets):
    proj = mx.Projection(data)
    (out / f"{case}_model.json").write_text(json.dumps(data))
    with open(out / f"{case}_features.csv", "w", newline="") as f:
        w = csv.writer(f)
        for p in packets:
            w.writerow([repr(float(x)) for x in p])
    with open(out / f"{case}_expected.csv", "w", newline="") as f:
        w = csv.writer(f)
        for p in packets:
            w.writerow([repr(float(x)) for x in proj.step(p)])
    print(f"{case}: {len(packets)} packets")


def synthetic(rng, n=2000, f=45.0, d=0.02):
    packets = []
    for i in range(n):
        v = np.zeros(12)
        v[0], v[1] = 2, i
        for pair in ("biceps", "triceps"):
            c, s = mx.FEATURES[pair]
            r = rng.uniform()
            if r < 0.6:  # travel phase of a wave at speed c through the pair: phase = -lag
                deg = -360.0 * f * d / rng.uniform(1.5, 12.0)
            elif r < 0.9:
                deg = rng.uniform(-180.0, 180.0)
            else:
                continue  # no phase
            v[c], v[s] = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        packets.append(v[:rng.integers(8, 11)] if rng.uniform() < 0.02 else v)
    return packets


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir", type=Path)
    ap.add_argument("--model", type=Path)
    ap.add_argument("--sensors", type=Path)
    args = ap.parse_args()
    out = args.out_dir
    out.mkdir(parents=True, exist_ok=True)
    if args.model and args.sensors:
        rows = np.genfromtxt(args.sensors, delimiter=",", skip_header=1)
        write(out, "log", mx.load(args.model), [r[1:] for r in rows])
    rng = np.random.default_rng(7)
    packets = synthetic(rng)
    model = StiffnessModel(params={g: (a * 1.2, b) for g, (a, b) in PRIOR.items()})
    posture = session_posture(0.0, 90.0)
    relaxed = -360.0 * 45.0 * 0.02 / 2.5  # 2.5 m/s relaxed wave
    for case, kind, single, scale in (("speed2", "speed2", None, {"biceps": 4.0, "triceps": 3.0}),
                                      ("phase", "phase", "biceps", {"biceps": 60.0, "triceps": 60.0})):
        idx = {"kind": kind, "drive_hz": 45.0, "spacing_m": 0.02, "lag_offset_deg": 0.0, "single_index": single,
               "scale": scale, "relaxed_phase_deg": {"biceps": relaxed, "triceps": relaxed + 10.0}}
        data = mx.export(model, idx, posture, out / f"{case}_model.json")
        write(out, case, data, packets)
    # format 2: arm lengths + posture instead of the geometry, both indices with their own direction
    arm_model = StiffnessModel(ArmModel(0.32, 0.26, 0.08), params=model.params)
    idx = {"kind": "phase", "drive_hz": 45.0, "spacing_m": 0.02, "lag_offset_deg": 0.0, "single_index": None,
           "scale": {"biceps": 40.0, "triceps": 25.0}, "relaxed_phase_deg": {"biceps": -48.7, "triceps": 149.2},
           "direction": {"biceps": 1.0, "triceps": -1.0}, "posture": {"upper_arm_deg": 15.0, "elbow_deg": 75.0}}
    data = mx.export_v2(arm_model, idx, out / "v2_model.json")
    write(out, "v2", data, packets)
    # format 2 with the index window the calibration writes (window_high_deg per pair, 180..270 deg)
    idx["window_high_deg"] = {"biceps": mx.window_high_from_scale(40.0), "triceps": 230.0}
    data = mx.export_v2(arm_model, idx, out / "window_model.json")
    write(out, "window", data, packets)
    # format 3: the hand model with commands, one drive (a format-3 file as the calibration wrote it before 12-04)
    idx3 = {k: v for k, v in idx.items() if k != "posture"} | {"sigma_max": 1.5,
                                                                 "features": {p: list(mx.FEATURES[p]) for p in mx.PAIRS}}
    params = {"a0": 0.015, "b": 0.11, "s_w": 2.5, "c_r": 12.0}
    for case, reduction in (("v3", "mean"), ("v3vol", "volume")):
        hand = HandModel(ArmModel(0.32, 0.26, 0.08), 80.0, 95.0, params=params, reduction=reduction,
                         handle_offset=(0.01, -0.02, -0.11), robot_hold=(1000.0, 10.0), pairs=PAIRS3, groups=GROUPS3,
                         group_input={g: EQUAL_INPUT for g in GROUPS3}, wrist_input={j: EQUAL_INPUT for j in WRIST_INPUT})
        hand.set_commands(0.05, 0.95)
        data = as_format3(hand.to_dict()) | {"index": idx3}
        (out / f"{case}_model.json").write_text(json.dumps(data, indent=1))
        write(out, case, data, packets)
    # format 4: two drives (biceps -> arm groups, forearm -> wrist), pairs biceps and forearm, different indices
    idx4 = {k: ({"biceps": v["biceps"], "forearm": v["triceps"]} if isinstance(v, dict) and "triceps" in v else v)
            for k, v in idx3.items()}
    for case, reduction in (("v4", "mean"), ("v4vol", "volume")):
        hand = HandModel(ArmModel(0.32, 0.26, 0.08), 80.0, 95.0, params=params, reduction=reduction,
                         handle_offset=(0.01, -0.02, -0.11), robot_hold=(1000.0, 10.0))
        hand.set_commands((0.05, 0.1), (0.95, 0.8))
        data = hand.save(out / f"{case}_model.json", idx4)
        write(out, case, data, packets)


def as_format3(d):
    """A format-4 dict with equal inputs written the way format 3 stored it (no pairs, no input weights)."""
    d = json.loads(json.dumps(d))
    d["format"] = mx.FORMAT3
    d.pop("pairs", None)
    for g in d["muscle_groups"]:
        g.pop("input", None)
    d["wrist"].pop("joint_input", None)
    d["drive"]["input"] = "d = mean of sigma_biceps and sigma_triceps; u = ratio * (a0 + b d)"
    d["wrist"]["input"] = "K_w = s_w diag(passive) + c_r d I, Nm/rad"
    for c in (d.get("commands") or {}).values():
        if c:
            c["drive_relaxed"], c["drive_max"] = (sum(c.pop("sigma_relaxed")) / 2, sum(c.pop("sigma_max")) / 2)
    return d


if __name__ == "__main__":
    main()
