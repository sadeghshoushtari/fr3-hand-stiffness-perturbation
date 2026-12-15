"""Model file for the MOSAIC block StiffnessProjection (mosaic/blocks/StiffnessProjection.cs), and the same
computation in Python as the reference the block is checked against.

The session posture is fixed (no IMUs yet), so the geometry of the fitted model is evaluated once here: arm Jacobian J
(3 x 4), muscle Jacobian J_m (M x 4) and the muscle Hessians d2l/dq2 (M x 4 x 4). Per sensor packet the block then
only computes
  phase   -> index (as fit_model_from_perturbation: "phase" or "speed2", relative to the session's relaxed phase)
  sigma   =  clip(max(index, 0) / scale, 0, sigma_max)
  u_g     =  a_g + b_g sum_p w_gp sigma_p,   f = F_max u,   k = gamma f / l0
  K_j     =  J_m^T diag(k) J_m + sum_i f_i d2l_i/dq2   (no load at the hand)
  K_c     =  (J K_j^-1 J^T)^-1   in the robot base frame, N/m
Feature vector: esp32_robot_stiffness output (12 doubles); [8, 9] cos/sin of the clip A pair (biceps since 11-17),
[10, 11] clip B (triceps). A pair is unusable when its cos/sin are 0 (amplitude below the firmware threshold).

Format 3 (hand_model.py, written by the PerturbationCalibration block): one drive d = mean sigma, the 6x6 hand stiffness
K6 at the handle centre; the output carries its translational block (kxx..kyz, k_volume) and both commands come from
the projection: the reduced translational and rotational blocks mapped by the "commands" spans.
"""

import json
from pathlib import Path

import numpy as np

from stiffness_model import GAMMA

FORMAT = "stiffness_projection/1"
FORMAT2 = "stiffness_projection/2"
FORMAT3 = "stiffness_projection/3"
FORMAT4 = "stiffness_projection/4"
HAND_FORMATS = (FORMAT3, FORMAT4)
FEATURES = {"biceps": (8, 9), "triceps": (10, 11)}
PAIRS = ("biceps", "triceps")  # formats 1-3; a format 4 file names its pairs ("pairs", e.g. biceps and forearm)
OUTPUT = ("kxx", "kyy", "kzz", "kxy", "kxz", "kyz", "k_volume", "sigma_biceps", "sigma_triceps", "valid",
          "k_translation_cmd", "k_rotation_cmd")
VALID = 9


def export(model, index, posture, path, sigma_max=1.5, features=FEATURES):
    """Write the MOSAIC model file. model: fitted StiffnessModel; index: the "index" block that
    fit_model_from_perturbation saves (kind, scale, relaxed_phase_deg, single_index, drive_hz, spacing_m,
    lag_offset_deg); posture: the session posture."""
    if model.joint_groups:
        raise NotImplementedError("joint-level groups are not supported by the MOSAIC block")
    geo = model._geometry(posture)
    groups = [{"name": g, "members": [int(i) for i in model.members[g]], "drivers": dict(drivers),
               "a": float(model.params[g][0]), "b": float(model.params[g][1])}
              for g, (_, drivers) in model.groups.items()]
    data = {
        "format": FORMAT,
        "output": list(OUTPUT),
        "gamma": float(GAMMA),
        "muscles": list(model.arm.names),
        "f_max": model.arm.f_max.tolist(),
        "l0": model.arm.l0.tolist(),
        "J": geo["J"].tolist(),
        "Jm": geo["Jm"].tolist(),
        "H": geo["H"].tolist(),
        "groups": groups,
        "index": {"kind": index["kind"], "drive_hz": float(index["drive_hz"]), "spacing_m": float(index["spacing_m"]),
                  "lag_offset_deg": float(index["lag_offset_deg"]), "single_index": index.get("single_index"),
                  "scale": {p: float(index["scale"][p]) for p in PAIRS},
                  "relaxed_phase_deg": {p: float(index["relaxed_phase_deg"][p]) for p in PAIRS},
                  "sigma_max": float(sigma_max), "features": {p: list(features[p]) for p in PAIRS}},
        "posture": index.get("posture"),
    }
    Path(path).write_text(json.dumps(data, indent=1))
    return data


def export_v2(model, index, path, sigma_max=1.5, features=FEATURES):
    """Write the model file in format 2: arm lengths and session posture instead of the geometry (the block evaluates
    the arm model itself, at the session posture or at the IMU posture), and an index direction per pair
    (index = wrap to [high - 360, high) of direction * (phase - relaxed) for the phase index, high = window_high_deg if
    the index gives it, else 270; format 1 has direction -1 for both)."""
    if model.joint_groups:
        raise NotImplementedError("joint-level groups are not supported by the MOSAIC block")
    posture = index.get("posture") or {"upper_arm_deg": 90.0, "elbow_deg": 90.0}
    direction = index.get("direction") or {}
    groups = [{"name": g, "members": [int(i) for i in model.members[g]], "drivers": dict(drivers),
               "a": float(model.params[g][0]), "b": float(model.params[g][1])}
              for g, (_, drivers) in model.groups.items()]
    data = {
        "format": FORMAT2,
        "output": list(OUTPUT),
        "gamma": float(GAMMA),
        "muscles": list(model.arm.names),
        "arm": {"upper_arm_m": model.arm.upper_arm_m, "forearm_m": model.arm.forearm_m, "hand_m": model.arm.hand_m},
        "posture": {"upper_arm_deg": float(posture["upper_arm_deg"]), "elbow_deg": float(posture["elbow_deg"])},
        "groups": groups,
        "index": {"kind": index["kind"], "drive_hz": float(index["drive_hz"]), "spacing_m": float(index["spacing_m"]),
                  "lag_offset_deg": float(index["lag_offset_deg"]), "single_index": index.get("single_index"),
                  "scale": {p: float(index["scale"][p]) for p in PAIRS},
                  "relaxed_phase_deg": {p: float(index["relaxed_phase_deg"][p]) for p in PAIRS},
                  "direction": {p: float(direction.get(p, -1.0)) for p in PAIRS},
                  **({"window_high_deg": {p: float(index["window_high_deg"][p]) for p in PAIRS}}
                     if index.get("window_high_deg") else {}),
                  "sigma_max": float(sigma_max), "features": {p: list(features[p]) for p in PAIRS}},
        "fit": model.fit_report,
    }
    Path(path).write_text(json.dumps(data, indent=1))
    return data


def geometry(data):
    """J, J_m and H of a model file: stored (format 1) or evaluated at the session posture (format 2)."""
    if "J" in data:
        return np.array(data["J"]), np.array(data["Jm"]), np.array(data["H"])
    from arm_model import ArmModel
    from fit_model_from_perturbation import session_posture
    arm = ArmModel(**data["arm"])
    if list(arm.names) != list(data["muscles"]):
        raise ValueError("muscle list of the model file does not match arm_model.MUSCLES")
    posture = session_posture(data["posture"]["upper_arm_deg"], data["posture"]["elbow_deg"])
    return arm.arm_jacobian(posture), arm.muscle_jacobian(posture), arm.muscle_hessians(posture)


def load(path):
    return json.loads(Path(path).read_text())


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


# The phase index is direction * (phase - relaxed) wrapped to [high - 360, high) deg. With high = 270 a change of up
# to 270 deg in the contraction direction counts (triceps, run of 11-17: +212 deg at max effort, read as -148 deg by
# the shortest wrap), but a change of more than 90 deg the other way reads as a large index; the calibration writes
# window_high_deg per pair (1.5 x scale within 180..270 deg), files without it use 270.
DEFAULT_WINDOW_HIGH_DEG = 270.0


def wrap_index_deg(a, high=DEFAULT_WINDOW_HIGH_DEG):
    return (a + 360.0 - high) % 360.0 - (360.0 - high)


def window_high_from_scale(scale_deg):
    return min(max(1.5 * scale_deg, 180.0), DEFAULT_WINDOW_HIGH_DEG)


def raw_index(phase_deg, relaxed_deg, idx, direction=-1.0, high=DEFAULT_WINDOW_HIGH_DEG):
    if idx["kind"] == "phase":
        return wrap_index_deg(direction * (phase_deg - relaxed_deg), high)
    c = 360.0 * idx["drive_hz"] * idx["spacing_m"]
    lag = (idx["lag_offset_deg"] - phase_deg) % 360.0
    lag_relaxed = (idx["lag_offset_deg"] - relaxed_deg) % 360.0
    return (max(lag_relaxed, 1.0) / max(lag, 1.0)) ** 2 - 1.0  # (c / c_relaxed)^2 - 1, c = 360 f d / lag


def pairs_of(data):
    """Names of the two sensor pairs of a model file (format 4 stores them; older files: biceps, triceps)."""
    return tuple(data.get("pairs") or PAIRS)


def output_names(data):
    a, b = pairs_of(data)
    return OUTPUT[:7] + (f"sigma_{a}", f"sigma_{b}") + OUTPUT[9:]


def sigmas(data, features):
    """sigma per pair from one feature vector, or None if a needed pair has no phase."""
    idx = data["index"]
    pairs = pairs_of(data)
    raw = {}
    for p in pairs:
        ci, si = idx["features"][p]
        if max(ci, si) >= len(features):  # short vector: no phase
            raw[p] = None
            continue
        c, s = float(features[ci]), float(features[si])
        direction = (idx.get("direction") or {}).get(p, -1.0)
        high = (idx.get("window_high_deg") or {}).get(p, DEFAULT_WINDOW_HIGH_DEG)
        raw[p] = raw_index(np.degrees(np.arctan2(s, c)), idx["relaxed_phase_deg"][p], idx, direction, high) \
            if c * c + s * s > 0.25 else None
    if idx.get("single_index"):
        raw = {p: raw[idx["single_index"]] for p in pairs}
    if any(r is None for r in raw.values()):
        return None
    return {p: min(max(raw[p], 0.0) / idx["scale"][p], idx["sigma_max"]) for p in pairs}


def stiffness(data, sigma, geo=None):
    """K_c (3 x 3, N/m) for given sigmas, or None if K_j is not positive definite. geo: (J, J_m, H), default
    geometry(data)."""
    if "f_max" in data:
        f_max, l0 = np.array(data["f_max"]), np.array(data["l0"])
    else:
        from arm_model import MUSCLES
        f_max = np.array([MUSCLES[n][2] for n in data["muscles"]])
        l0 = np.array([MUSCLES[n][1] for n in data["muscles"]])
    u = np.zeros(len(f_max))
    for g in data["groups"]:
        u[g["members"]] = g["a"] + g["b"] * sum(w * sigma[p] for p, w in g["drivers"].items())
    f = f_max * u
    k = data["gamma"] * f / l0
    J, jm, H = geo if geo is not None else geometry(data)
    kj = jm.T @ (k[:, None] * jm) + np.einsum("i,ijk->jk", f, H)
    kj = 0.5 * (kj + kj.T)
    if np.linalg.eigvalsh(kj).min() <= 0:
        return None
    kc = np.linalg.inv(J @ np.linalg.solve(kj, J.T))
    return 0.5 * (kc + kc.T)


SLAVE_TRANSLATION_RANGE = (500.0, 1000.0)  # N/m, teleoperation slave_config.hpp (300-700 until 2026-12-09)
SLAVE_ROTATION_RANGE = (20.0, 40.0)  # Nm/rad: slave gain 40-80, half of it acts for small angles


def command(data, name, sigma):
    """Slave command of the model file's "commands" map (None without one): the operator's overall stiffness
    c0 + c1 * mean sigma, its span human_low..human_high mapped linearly onto min..max and held at the ends."""
    c = (data.get("commands") or {}).get(name)
    if not c:
        return None
    if "human_low" not in c:  # file from before the span mapping: same rebuild as StiffnessProjectionModel.cs
        lo, hi = SLAVE_TRANSLATION_RANGE if name == "translation" else SLAVE_ROTATION_RANGE
        c = dict(c, human_low=c["c0"], human_high=c["c0"] + c["c1"], min=lo, max=hi)
    if c["human_high"] <= c["human_low"]:
        return float(c["min"])
    line = c["c0"] + c["c1"] * 0.5 * (sigma["biceps"] + sigma["triceps"])
    u = float(np.clip((line - c["human_low"]) / (c["human_high"] - c["human_low"]), 0.0, 1.0))
    return float(c["min"] + (c["max"] - c["min"]) * u)


def output(kc, sigma, valid, data=None):
    vol = float(np.linalg.det(kc) ** (1.0 / 3.0)) if np.linalg.det(kc) > 0 else 0.0
    data = data or {}
    k_t = command(data, "translation", sigma)
    k_r = command(data, "rotation", sigma)
    return [kc[0, 0], kc[1, 1], kc[2, 2], kc[0, 1], kc[0, 2], kc[1, 2], vol, sigma["biceps"], sigma["triceps"],
            1.0 if valid else 0.0, float(np.clip(vol, *SLAVE_TRANSLATION_RANGE)) if k_t is None else k_t,
            SLAVE_ROTATION_RANGE[0] if k_r is None else k_r]


def output3(hand, sigma):
    """Hand model output (formats 3 and 4): translational block of K6 at the handle centre, its volume, the sigmas
    (pair order), valid, and the two commands of the projection (without "commands": the operator's reduced stiffness
    clipped to the slave range)."""
    from hand_model import reduce
    s = hand.sigma(sigma)
    k6 = hand.hand_stiffness(s)
    kt = k6[:3, :3]
    vol = float(np.linalg.det(kt) ** (1.0 / 3.0)) if np.linalg.det(kt) > 0 else 0.0
    cmd = [hand.command(n, s) for n in ("translation", "rotation")]
    fallback = [float(np.clip(reduce(b, hand.reduction), *r)) for b, r in
                ((kt, SLAVE_TRANSLATION_RANGE), (k6[3:, 3:], SLAVE_ROTATION_RANGE))]
    return [kt[0, 0], kt[1, 1], kt[2, 2], kt[0, 1], kt[0, 2], kt[1, 2], vol, float(s[0]), float(s[1]), 1.0,
            *[f if c is None else c for c, f in zip(cmd, fallback)]]


class Projection:
    """Stateful reference of the block: an unusable packet repeats the last valid output with valid = 0 (zeros
    before the first valid packet)."""

    def __init__(self, data):
        self.data = data
        self.hand = None
        if data.get("format") in HAND_FORMATS:
            from hand_model import HandModel
            self.hand = HandModel.from_dict(data)
        else:
            self.geo = geometry(data)
        self.last = None

    def _output(self, sigma):
        if self.hand is not None:
            try:
                return output3(self.hand, sigma)
            except np.linalg.LinAlgError:
                return None
        kc = stiffness(self.data, sigma, self.geo)
        return None if kc is None else output(kc, sigma, True, self.data)

    def step(self, features):
        sigma = sigmas(self.data, features)
        out = self._output(sigma) if sigma is not None else None
        if out is None:
            if self.last is None:
                return [0.0] * len(OUTPUT)
            held = list(self.last)
            held[VALID] = 0.0
            return held
        self.last = out
        return list(self.last)
