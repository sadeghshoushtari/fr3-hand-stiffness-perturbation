"""Body model file (body_model/1) for the MOSAIC blocks MuscleStiffness and MuscleGeometry, from MoBL-ARMS.

Reads the OpenSim model MoBL_ARMS_module2_4_allmuscles.osim (Saul et al. 2015, based on Holzbaur et al. 2005), puts
the reference pose together (arm hanging, shoulder_elv = 0, elbow and pro_sup at --pro-sup), and writes the path points
of the measured muscles in three frames:
  torso      MoBL ground (thorax) axes, origin at the shoulder (glenohumeral) centre
  upper_arm  humerus frame, origin at the shoulder centre
  forearm    ulna frame, origin at the elbow centre
Wrapping surfaces are left out: each path is the polyline through its points. Clavicle and scapula are fixed to the
torso (no shoulder girdle motion), hand points to the forearm (no wrist joint).
PCSA and optimal fibre length come from Holzbaur et al. 2005, Table 1.

The BodyRig segments must have these frames: the upper arm link vector is the elbow in the humerus frame, the forearm
link vector the wrist in the ulna frame (both printed, and stored under "links").

  python make_body_model.py MoBL_ARMS_module2_4_allmuscles.osim body_model.json
"""
import argparse
import json
import xml.etree.ElementTree as ET

import numpy as np

# Holzbaur et al. 2005, Table 1: PCSA (cm^2), optimal fibre length (cm).
HOLZBAUR = {
    "BIClong": (4.5, 11.6), "BICshort": (3.1, 13.2),
    "FCR": (1.6, 6.3), "FCU": (2.9, 5.1), "PL": (0.6, 6.4),
    "FDSL": (0.4, 5.2), "FDSR": (1.3, 7.4), "FDSM": (2.0, 7.5), "FDSI": (1.4, 8.4),
    "FDPL": (1.8, 7.5), "FDPR": (1.4, 8.0), "FDPM": (1.8, 8.4), "FDPI": (1.5, 7.5),
    "PT": (4.0, 4.9), "BRD": (1.9, 17.3),
}
PAIRS = {"biceps": ["BIClong", "BICshort"],
         "forearm": ["FCR", "FCU", "PL", "FDSL", "FDSR", "FDSM", "FDSI", "FDPL", "FDPR", "FDPM", "FDPI"]}
SEGMENTS = ["torso", "upper_arm", "forearm"]
SEGMENT_OF_BODY = {"ground": 0, "clavicle": 0, "clavphant": 0, "scapula": 0, "scapphant": 0,
                   "humphant": 1, "humphant1": 1, "humerus": 1,
                   "ulna": 2, "radius": 2, "proximal_row": 2, "hand": 2}
FRAME_BODY = ["ground", "humerus", "ulna"]


def vec(text):
    return np.array([float(v) for v in text.split()])


def evaluate(fn, x):
    """OpenSim function element at x (Constant, LinearFunction, SimmSpline, PiecewiseLinearFunction)."""
    if fn.tag == "Constant":
        return float(fn.findtext("value"))
    if fn.tag == "LinearFunction":
        a, b = vec(fn.findtext("coefficients"))
        return a * x + b
    xs, ys = vec(fn.findtext("x")), vec(fn.findtext("y"))
    if fn.tag == "SimmSpline" and len(xs) > 2:
        from scipy.interpolate import CubicSpline
        return float(CubicSpline(xs, ys, bc_type="natural")(x))
    return float(np.interp(x, xs, ys))


def rotation(axis, angle):
    a = axis / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


class Model:
    def __init__(self, path, pose):
        self.root = ET.parse(path).getroot()
        self.q = {}
        for c in self.root.iter("Coordinate"):
            self.q[c.get("name")] = float(c.findtext("default_value"))
        self.q.update(pose)
        for c in self.root.iter("CoordinateCouplerConstraint"):
            fn = c.find("coupled_coordinates_function")[0]
            self.q[c.findtext("dependent_coordinate_name").strip()] = evaluate(
                fn, self.q[c.findtext("independent_coordinate_names").strip()])
        self.frames = {"ground": (np.eye(3), np.zeros(3))}
        bodies = {b.get("name"): b for b in self.root.iter("Body")}
        while len(self.frames) < len(bodies):
            for name, b in bodies.items():
                j = b.find("Joint")
                if name in self.frames or j is None or len(j) == 0:
                    continue
                cj = j[0]
                parent = cj.findtext("parent_body").strip()
                if parent not in self.frames:
                    continue
                if np.any(vec(cj.findtext("orientation_in_parent"))) or np.any(vec(cj.findtext("location"))):
                    raise ValueError(f"{name}: joint frame offsets are not handled")
                rot, trans = np.eye(3), np.zeros(3)
                for ta in cj.find("SpatialTransform"):
                    fn = ta.find("function")[0]
                    coords = (ta.findtext("coordinates") or "").split()
                    value = evaluate(fn, self.q[coords[0]] if coords else 0.0)
                    axis = vec(ta.findtext("axis"))
                    if ta.get("name").startswith("rotation"):
                        rot = rot @ rotation(axis, value)  # successive (body-fixed) axes
                    else:
                        trans = trans + value * axis
                r_p, p_p = self.frames[parent]
                self.frames[name] = (r_p @ rot, p_p + r_p @ (vec(cj.findtext("location_in_parent")) + trans))

    def to_ground(self, body, p):
        r, o = self.frames[body]
        return o + r @ p

    def point(self, pp):
        """Location of a path point in its body; MovingPathPoint evaluated at the pose."""
        p = vec(pp.findtext("location"))
        if pp.tag == "MovingPathPoint":
            for i, ax in enumerate("xyz"):
                fn = pp.find(f"{ax}_location")
                if fn is not None and len(fn):
                    p[i] = evaluate(fn[0], self.q[pp.findtext(f"{ax}_coordinate").strip()])
        return p

    def muscle_path(self, name):
        m = next(e for e in self.root.iter() if e.get("name") == name and "Muscle" in e.tag)
        pts = []
        for pp in m.iter():
            if pp.tag not in ("PathPoint", "ConditionalPathPoint", "MovingPathPoint"):
                continue
            if pp.tag == "ConditionalPathPoint":
                lo, hi = vec(pp.findtext("range"))
                if not lo <= self.q[pp.findtext("coordinate").strip()] <= hi:
                    continue
            pts.append((pp.findtext("body").strip(), self.point(pp)))
        return pts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("osim")
    ap.add_argument("out")
    ap.add_argument("--pro-sup", type=float, default=0.0, help="forearm rotation of the reference pose, rad")
    ap.add_argument("--elbow", type=float, default=0.0, help="elbow flexion of the reference pose, rad (only "
                                                             "selects conditional path points)")
    args = ap.parse_args()
    model = Model(args.osim, {"shoulder_elv": 0.0, "elv_angle": 0.0, "shoulder_rot": 0.0,
                              "elbow_flexion": args.elbow, "pro_sup": args.pro_sup, "flexion": 0.0, "deviation": 0.0})
    shoulder = model.frames["humerus"][1]
    origin = [shoulder, shoulder, model.frames["ulna"][1]]

    def local(seg, body, p):
        r = model.frames[FRAME_BODY[seg]][0]
        return r.T @ (model.to_ground(body, p) - origin[seg])

    elbow = local(1, "ulna", np.zeros(3))
    wrist = local(2, "proximal_row", np.zeros(3))
    muscles, dropped = [], []
    for pair, (pair_name, names) in enumerate(PAIRS.items()):
        for name in names:
            path = [(SEGMENT_OF_BODY[b], local(SEGMENT_OF_BODY[b], b, p)) for b, p in model.muscle_path(name)]
            segs = [s for s, _ in path]
            if min(segs) == max(segs):
                dropped.append(name)  # crosses no modelled joint (e.g. forearm-to-hand: the wrist is not modelled)
                continue
            pcsa, lopt = HOLZBAUR[name]
            muscles.append({"name": name, "pair": pair, "pcsa_cm2": pcsa, "lopt_m": lopt / 100,
                            "path": [{"segment": SEGMENTS[s], "p": [round(float(v), 6) for v in p]} for s, p in path]})
    out = {
        "format": "body_model/1",
        "source": "MoBL-ARMS (Saul et al. 2015, MoBL_ARMS_module2_4_allmuscles.osim), PCSA and optimal fibre length "
                  "from Holzbaur et al. 2005 Table 1; reference pose arm hanging, "
                  f"pro_sup {args.pro_sup} rad; no wrapping, no shoulder girdle motion, no wrist",
        "pairs": list(PAIRS),
        "segments": SEGMENTS,
        "joints": [{"name": "GH", "segment": "upper_arm"}, {"name": "EL", "segment": "forearm"}],
        "links": {"upper_arm": [round(float(v), 6) for v in elbow], "forearm": [round(float(v), 6) for v in wrist]},
        "muscles": muscles,
    }
    with open(args.out, "w") as f:
        json.dump(out, f, indent=1)
    print(f"{args.out}: {len(muscles)} muscles ({', '.join(m['name'] for m in muscles)})")
    if dropped:
        print(f"left out (cross neither shoulder nor elbow): {', '.join(dropped)}")
    print(f"BodyRig link vectors: upper arm {np.round(elbow, 4)} m (humerus frame), forearm {np.round(wrist, 4)} m "
          f"(ulna frame)")


if __name__ == "__main__":
    main()
