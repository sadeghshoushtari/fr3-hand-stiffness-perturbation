"""Set elbow moment arms of the body model to measured values by moving one routing point per muscle.

Following Sierotowicz & Castellini 2023 (BPEX 9 065008, sec. 2.1-2.2): a line of action runs through routing points
that are placed by azimuth and radius about the longitudinal axis of their segment, at a given height, and these
coordinates are adjusted until the line's torque matches measured torques. Here the measured torques are cadaver
moment arms from the literature. The adjusted point is one of the two points that set the muscle's moment arm at the elbow in MuscleGeometry:
  "insertion"  the first point on the forearm, moved in azimuth and radius about the forearm axis (height kept) so that
               the target component (supination) takes the measured value while elbow flexion keeps its value. Used
               for the biceps, whose tendon end in the model lies 1.8 mm from the forearm axis (no wrapping round the
               radius), against about 9 mm for the radial tuberosity.
  "origin"     the point before it, on the upper arm (forearm flexors: the medial epicondyle), moved as little as
               possible (azimuth, radius and height about the upper-arm axis) so that elbow flexion takes the
               measured value; the other components follow. The flexion moment arm of these lines is bounded by the
               origin's distance from the flexion axis (1.2 cm in the model), so only moving the origin towards the
               axis reaches the measured 0.4-0.8 cm with a small move (a via point near the elbow would need several cm).
Measured values at the elbow angle of the measurement. Shoulder moment arms are not touched.

  python tune_moment_arms.py body_model_untuned.json moment_arm_targets.json body_model_mobl_arms.json
"""
import copy
import json
import sys

import numpy as np


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class Elbow:
    """Elbow moment arms in the upper-arm frame (MoBL axes, flexion about +z), as MuscleGeometry computes them:
    m = (r - j) x u, r = first forearm point, u = unit vector from it to the point before it (on the upper arm)."""

    def __init__(self, body, elbow_deg):
        self.j = np.array(body["links"]["upper_arm"])
        self.R = rz(np.radians(elbow_deg))
        self.a = np.array(body["links"]["forearm"]) / np.linalg.norm(body["links"]["forearm"])  # forearm axis, forearm frame
        b1 = np.cross(self.a, [0, 0, 1.0])
        self.b1 = b1 / np.linalg.norm(b1)
        self.b2 = np.cross(self.a, self.b1)

    @staticmethod
    def first_distal(m):
        return next(i for i, p in enumerate(m["path"]) if p["segment"] == "forearm")

    def moment(self, m, p=None, which="insertion"):
        """[flexion, supination, MoBL x, MoBL y] moment arms (m); p replaces the first forearm point (forearm frame,
        which="insertion") or the point before it (upper-arm frame, which="origin")."""
        k = self.first_distal(m)
        if m["path"][k - 1]["segment"] != "upper_arm":
            raise ValueError(f"{m['name']}: point before the first forearm point is not on the upper arm")
        r = self.j + self.R @ (p if p is not None and which == "insertion" else np.array(m["path"][k]["p"]))
        q = p if p is not None and which == "origin" else np.array(m["path"][k - 1]["p"])
        mv = np.cross(r - self.j, (q - r) / np.linalg.norm(q - r))
        return np.array([mv[2], mv @ (self.R @ self.a), mv[0], mv[1]])

    def cyl(self, p, which="insertion"):
        """(height, radius, azimuth) about the forearm axis (insertion) or the upper-arm axis through the shoulder."""
        a = self.a if which == "insertion" else -self.j / np.linalg.norm(self.j)
        b1 = np.cross(a, [0, 0, 1.0])
        b1 /= np.linalg.norm(b1)
        b2 = np.cross(a, b1)
        return float(p @ a), float(np.hypot(p @ b1, p @ b2)), float(np.degrees(np.arctan2(p @ b2, p @ b1)))

    def solve(self, m, target, which):
        """target (index, value). insertion: first forearm point in the plane normal to the forearm axis, the other of
        flexion/supination held; origin: point before it, free in 3D, target only. Gauss-Newton, minimum-norm step."""
        k = self.first_distal(m) - (which == "origin")
        p0 = np.array(m["path"][k]["p"])
        idx, val = target
        if which == "insertion":
            rows, goal, B = [idx, 1 - idx], np.array([val, self.moment(m)[1 - idx]]), np.column_stack([self.b1, self.b2])
        else:
            rows, goal, B = [idx], np.array([val]), np.eye(3)
        mom = lambda p: self.moment(m, p, which)[rows]
        p = p0.copy()
        for _ in range(100):
            f = mom(p) - goal
            if np.abs(f).max() < 1e-10:
                break
            J = np.column_stack([(mom(p + 1e-7 * b) - mom(p - 1e-7 * b)) / 2e-7 for b in B.T])
            p = p - B @ (np.linalg.pinv(J) @ f)
        else:
            raise RuntimeError(f"{m['name']}: no solution")
        return k, p0, p


def tune(body, spec):
    """Returns the tuned body model and the tuning record."""
    el = Elbow(body, spec["elbow_deg"])
    out = copy.deepcopy(body)
    by_name = {m["name"]: m for m in out["muscles"]}
    targets = {}
    for name, t in spec["muscles"].items():
        idx, val = (0, t["elbow_flexion_cm"]) if "elbow_flexion_cm" in t else (1, t["supination_cm"])
        targets[name] = dict(t, idx=idx, val=val / 100)
    sc = spec.get("scaled")
    if sc:
        factor = float(np.mean([targets[n]["val"] / el.moment(by_name[n])[0] for n in sc["factor_from"]]))
        for n in sc["muscles"]:
            targets[n] = dict(point=sc["point"], idx=0,
                              val=factor * el.moment(by_name[n])[0],
                              source=f"model value x {factor:.3f} = mean literature/model ratio of "
                                     f"{', '.join(sc['factor_from'])} ({sc['reason']})")
    record = {"method": "Sierotowicz & Castellini 2023 sec. 2.2: one routing point moved in cylinder coordinates about "
                        "its segment axis until the moment arm matches the measured one (biceps: insertion, height kept, "
                        "flexion held; forearm flexors: origin, smallest move)", "elbow_deg": spec["elbow_deg"],
              "muscles": {}}
    for name, t in targets.items():
        m = by_name[name]
        before = el.moment(m)
        k, p0, p1 = el.solve(m, (t["idx"], t["val"]), t["point"])
        m["path"][k]["p"] = [round(float(v), 6) for v in p1]
        after = el.moment(m)
        c0, c1 = el.cyl(p0, t["point"]), el.cyl(p1, t["point"])
        record["muscles"][name] = {
            "set": ["elbow_flexion", "supination"][t["idx"]], "value_cm": round(100 * t["val"], 3),
            "source": t["source"], "point": t["point"], "point_index": k,
            "point_before": [round(float(v), 6) for v in p0], "moved_mm": round(1000 * float(np.linalg.norm(p1 - p0)), 2),
            "cylinder_before_mm_deg": [round(1000 * c0[0], 1), round(1000 * c0[1], 1), round(c0[2], 1)],
            "cylinder_after_mm_deg": [round(1000 * c1[0], 1), round(1000 * c1[1], 1), round(c1[2], 1)],
            "moment_arm_before_cm": [round(100 * float(x), 3) for x in before],
            "moment_arm_after_cm": [round(100 * float(x), 3) for x in after]}
    out["moment_arm_tuning"] = record
    out["source"] = body["source"] + "; elbow moment arms of some muscles set to literature values (moment_arm_tuning)"
    return out, record


def main():
    body = json.load(open(sys.argv[1]))
    spec = json.load(open(sys.argv[2]))
    out, record = tune(body, spec)
    print(f"elbow {spec['elbow_deg']} deg; moment arms (cm): flexion, supination, MoBL x, MoBL y; point (height mm, "
          f"radius mm, azimuth deg) about its segment axis")
    for name, r in record["muscles"].items():
        print(f"  {name:9s} {r['moment_arm_before_cm']} -> {r['moment_arm_after_cm']}; {r['point']} moved "
              f"{r['moved_mm']} mm {r['cylinder_before_mm_deg']} -> {r['cylinder_after_mm_deg']}")
    json.dump(out, open(sys.argv[3], "w"), indent=1)
    print(f"wrote {sys.argv[3]}")


if __name__ == "__main__":
    main()
