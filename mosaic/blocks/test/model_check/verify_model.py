"""Independent checks of the projection chain on artificial data (model_check.json from Program.cs, which runs the
real C# blocks with the Params of session_calibration.json).

    python3 verify_model.py <model_check.json> <body_model.json> [--osim <MoBL .osim> <projection folder>]
        [--lit refs.json] [--untuned body_model_untuned.json]

Everything here is recomputed from the body model file alone (posture, muscle paths, path lengths, hand point), so a
PASS means the C# output agrees with an implementation that shares no code with it:
  A  posture and frames          G  hand stiffness -> joints (RobotToJoint): energy, lever^2, pass-through
  B  arm Jacobian vs finite       H  what survives the comparison in joint space (rank 5, null vector)
     differences of the hand      I  lags -> speed -> muscle k -> K_joint, numbers by hand
  C  forces at the hand -> joint  J  muscle moment arms vs literature (optional refs file)
     torques: direction and size
  D  muscle Jacobian = -dl/dtheta (path lengths, finite differences)
  E  muscle tension -> joint torque directions (flexion, supination)
  K  simplified paths vs the full MoBL-ARMS model (optional --osim)
  T  moment arms tuned to the literature: values, shoulder untouched (optional --untuned)
  J  moment arms vs literature (optional --lit)
  F  K_joint = Hessian of the muscles' elastic energy; structure
Robot base frame: x backward (operator faces the robot at -x), y right, z up; rotations about +y with the arm in the
sagittal plane are flexion (hand moves towards the shoulder).
"""
import json
import sys

import numpy as np

FAILS = []


def check(name, ok, detail=""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))
    if not ok:
        FAILS.append(name)


def quat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rot(axis, a):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def rz(a):
    return rot(np.array([0.0, 0, 1]), a)


SEG = {"torso": 0, "upper_arm": 1, "forearm": 2}
E = np.eye(3)


class Arm:
    """Independent posture + muscle paths from the body model file."""

    def __init__(self, body, torso, t_deg, e_deg, hand):
        self.body = body
        t, e = np.radians(t_deg), np.radians(e_deg)
        self.R = [torso, torso @ rz(t), torso @ rz(t + e)]
        self.elbow = self.R[1] @ np.array(body["links"]["upper_arm"])
        self.wrist = self.elbow + self.R[2] @ np.array(body["links"]["forearm"])
        self.origin = [np.zeros(3), np.zeros(3), self.elbow]
        self.hand = self.wrist + self.R[2] @ np.array(hand)
        self.joints = [np.zeros(3), self.elbow]  # GH at the shoulder centre (origin), EL at the elbow

    def points(self, m):
        return [(SEG[p["segment"]], self.origin[SEG[p["segment"]]] + self.R[SEG[p["segment"]]] @ np.array(p["p"]))
                for p in m["path"]]

    @staticmethod
    def moved(points, joint, centre, rmat):
        """Rotate every point on the segments distal of joint (segment index >= joint + 1) about centre."""
        return [(s, centre + rmat @ (x - centre) if s >= joint + 1 else x) for s, x in points]

    @staticmethod
    def length(points):
        return sum(np.linalg.norm(points[i + 1][1] - points[i][1]) for i in range(len(points) - 1))

    def length_after(self, m, dq):
        """Path length after joint rotations dq (6: GH x,y,z then EL x,y,z, rotation vectors in the world frame);
        GH turns the upper arm and forearm, EL the forearm (EL centre moved by the GH rotation first)."""
        pts = self.points(m)
        rg = rot(dq[:3] / np.linalg.norm(dq[:3]), np.linalg.norm(dq[:3])) if np.linalg.norm(dq[:3]) > 0 else E
        pts = self.moved(pts, 0, self.joints[0], rg)
        el = rg @ self.elbow
        re_ = rot(dq[3:] / np.linalg.norm(dq[3:]), np.linalg.norm(dq[3:])) if np.linalg.norm(dq[3:]) > 0 else E
        pts = self.moved(pts, 1, el, re_)
        return self.length(pts)

    def hand_after(self, dq):
        rg = rot(dq[:3] / np.linalg.norm(dq[:3]), np.linalg.norm(dq[:3])) if np.linalg.norm(dq[:3]) > 0 else E
        re_ = rot(dq[3:] / np.linalg.norm(dq[3:]), np.linalg.norm(dq[3:])) if np.linalg.norm(dq[3:]) > 0 else E
        el = rg @ self.elbow
        h = el + re_ @ (rg @ self.hand - el)
        return h, re_ @ rg


def main():
    data = json.load(open(sys.argv[1]))
    body = json.load(open(sys.argv[2]))
    lit = json.load(open(sys.argv[sys.argv.index("--lit") + 1])) if "--lit" in sys.argv else None
    osim = sys.argv[sys.argv.index("--osim") + 1] if "--osim" in sys.argv else None
    osim_code = sys.argv[sys.argv.index("--osim") + 2] if osim else None  # folder of make_body_model.py
    untuned = sys.argv[sys.argv.index("--untuned") + 1] if "--untuned" in sys.argv else None
    names = data["muscles"]
    nm = len(names)
    torso = np.array(data["torso_posture"]).reshape(3, 3)
    hand_off = [float(x) for x in next(p for p in data["params"]["Arm"] if p.startswith("hand:"))[5:].split(";")]
    np.set_printoptions(precision=4, suppress=True)

    print("\n== A  posture and frames")
    check("A1 torso frame of the muscle geometry = torso frame of the posture",
          np.allclose(torso, np.array(data["torso_geometry"]).reshape(3, 3), atol=1e-9))
    expect = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]]).T  # MoBL x forward=-x, y up=+z, z right=+y (columns)
    check("A2 MoBL axes in the robot frame: forward = -x, up = +z, right = +y", np.allclose(torso, expect, atol=1e-9))
    for p in data["postures"]:
        a = Arm(body, torso, p["t"], p["e"], hand_off)
        rig = np.array(p["rig"])
        ok = (np.allclose(quat(rig[0:4]), a.R[1], atol=1e-9) and np.allclose(rig[4:7], a.elbow, atol=1e-9)
              and np.allclose(quat(rig[7:11]), a.R[2], atol=1e-9) and np.allclose(rig[11:14], a.wrist, atol=1e-9))
        check(f"A3 posture {p['t']:.0f}/{p['e']:.0f}: segment frames, elbow, wrist", ok)
    a90 = Arm(body, torso, 90, 90, hand_off)
    print(f"     90/90: elbow {a90.elbow} m, wrist {a90.wrist} m, hand {a90.hand} m (shoulder at 0)")
    check("A4 90/90: elbow forward of the shoulder (x < -0.25) at about shoulder height (|z| < 0.05)",
          a90.elbow[0] < -0.25 and abs(a90.elbow[2]) < 0.05)
    fa = a90.wrist - a90.elbow
    check("A5 90/90: forearm points up (angle to +z < 15 deg)",
          np.degrees(np.arccos(fa[2] / np.linalg.norm(fa))) < 15, f"{np.degrees(np.arccos(fa[2] / np.linalg.norm(fa))):.1f} deg")

    print("\n== B  arm Jacobian vs finite differences of the hand (rotation of the distal segments about each joint axis)")
    worst = 0
    for p in data["postures"]:
        a = Arm(body, torso, p["t"], p["e"], hand_off)
        out = np.array(p["arm"])
        J = out[3:].reshape(6, 6)
        check(f"B1 {p['t']:.0f}/{p['e']:.0f}: hand point = wrist + hand offset", np.allclose(out[:3], a.hand, atol=1e-9))
        h = 1e-6
        Jfd = np.zeros((6, 6))
        for c in range(6):
            dq = np.zeros(6)
            dq[c] = h
            hp, rp = a.hand_after(dq)
            dq[c] = -h
            hm, rm_ = a.hand_after(dq)
            Jfd[:3, c] = (hp - hm) / (2 * h)
            w = (rp @ rm_.T - (rp @ rm_.T).T) / 2
            Jfd[3:, c] = np.array([w[2, 1], w[0, 2], w[1, 0]]) / (2 * h)
        worst = max(worst, np.abs(J - Jfd).max())
    check("B2 all postures: J_arm = d(hand position, orientation)/d(joint rotation)", worst < 1e-7, f"max diff {worst:.1e}")
    # planar textbook 2-link Jacobian in the sagittal plane (x, z) for flexion about +y
    a = a90
    J = np.array(data["postures"][0]["arm"])[3:].reshape(6, 6)
    rs, re_ = a.hand - a.joints[0], a.hand - a.joints[1]
    planar = np.array([[rs[2], re_[2]], [-rs[0], -re_[0]]])  # d(x,z)/d(theta_s, theta_e) for rotation about +y
    check("B3 90/90: flexion columns = planar 2-link Jacobian [[z_s, z_e], [-x_s, -x_e]]",
          np.allclose(J[[0, 2]][:, [1, 4]], planar, atol=1e-12))

    print("\n== C  force at the hand -> joint torques, tau = J_arm^T [F; M]  (90/90)")
    tau = lambda w: J.T @ w
    lever_e = a.hand[0] - a.elbow[0]  # horizontal distance elbow -> hand (x)
    lever_s = a.hand[0]
    t1 = tau(np.array([0, 0, -10.0, 0, 0, 0]))
    print(f"     10 N down at the hand: GH {t1[:3]} Nm, EL {t1[3:]} Nm (elbow lever x {lever_e * 100:.1f} cm, "
          f"shoulder lever x {lever_s * 100:.1f} cm)")
    rs_, re2 = a.hand - a.joints[0], a.hand - a.joints[1]
    check("C1 10 N down: elbow torque = (hand - elbow) x F, shoulder torque = hand x F (moment of the force about each joint)",
          np.allclose(t1[3:], np.cross(re2, [0, 0, -10.0])) and np.allclose(t1[:3], np.cross(rs_, [0, 0, -10.0])))
    check("C1a 10 N down: shoulder is pushed into extension (hand 27 cm in front of it), the dominant torque",
          t1[1] < 0 and abs(t1[1]) == np.abs(t1[:3]).max(), f"GH y {t1[1]:.2f} Nm")
    print(f"     elbow: forearm leans {np.degrees(np.arctan2(re2[0], re2[2])):.1f} deg back towards the shoulder and "
          f"{100 * re2[1]:.1f} cm to the right (MoBL carrying angle), so a downward force barely loads the elbow: flexion "
          f"{t1[4]:.2f} Nm, about the robot x axis {t1[3]:.2f} Nm")
    t2 = tau(np.array([10.0, 0, 0, 0, 0, 0]))
    check("C2 10 N backward (+x, towards the operator): elbow flexion (+y torque) = 10 N x forearm height",
          t2[4] > 0 and np.isclose(t2[4], 10 * (a.hand[2] - a.elbow[2])), f"{t2[4]:.3f} Nm")
    u = (a.hand - a.elbow) / np.linalg.norm(a.hand - a.elbow)
    t3 = tau(np.concatenate([10 * u, np.zeros(3)]))
    check("C3 force along the line elbow -> hand: no elbow torque", np.abs(t3[3:]).max() < 1e-12, f"{np.abs(t3[3:]).max():.1e}")
    us = a.hand / np.linalg.norm(a.hand)
    t4 = tau(np.concatenate([10 * us, np.zeros(3)]))
    check("C4 force along the line shoulder -> hand: no shoulder torque", np.abs(t4[:3]).max() < 1e-12)
    t5 = tau(np.array([0, 10.0, 0, 0, 0, 0]))
    check("C5 10 N to the right (+y): no flexion torque (y), torques about x and z only", abs(t5[1]) < 1e-12 and abs(t5[4]) < 1e-12,
          f"GH {t5[:3]}, EL {t5[3:]}")
    t6 = tau(np.array([0, 0, 0, 0, 2.0, 0]))
    check("C6 pure moment 2 Nm about +y at the hand: 2 Nm at both joints, nothing else",
          np.allclose(t6, [0, 2, 0, 0, 2, 0]))
    rng = np.random.default_rng(1)
    ok = True
    for _ in range(20):
        w, dq = rng.normal(size=6), rng.normal(size=6) * 1e-3
        ok &= np.isclose(tau(w) @ dq, w @ (J @ dq))
    check("C7 virtual work: tau . dq = w . dx for random wrenches and joint motions", ok)

    print("\n== D  muscle Jacobian = -dl/dtheta (finite differences of the path length, own geometry)")
    worst, wmax = 0, ""
    for p in data["postures"]:
        a = Arm(body, torso, p["t"], p["e"], hand_off)
        Jm = np.array(p["Jm"]).reshape(nm, 6)
        h = 1e-6
        for i, m in enumerate(body["muscles"]):
            for c in range(6):
                dq = np.zeros(6)
                dq[c] = h
                lp = a.length_after(m, dq)
                dq[c] = -h
                lm = a.length_after(m, dq)
                fd = -(lp - lm) / (2 * h)
                if abs(fd - Jm[i, c]) > worst:
                    worst, wmax = abs(fd - Jm[i, c]), f"{p['t']:.0f}/{p['e']:.0f} {m['name']} col {c}"
    check("D1 all postures, all muscles, all 6 axes: J_m = -dl/dtheta", worst < 1e-7, f"max diff {worst:.1e} m ({wmax})")
    Jm90 = np.array(data["postures"][0]["Jm"]).reshape(nm, 6)
    print("     moment arms at 90/90 (cm), columns GH x y z, EL x y z:")
    for i, n in enumerate(names):
        print(f"       {n:9s} {100 * Jm90[i]}")

    print("\n== E  muscle tension -> joint torque, tau = J_m^T f  (90/90)")
    fa_axis = (a90.wrist - a90.elbow) / np.linalg.norm(a90.wrist - a90.elbow)  # distal-pointing forearm axis
    for i, n in enumerate(names):
        t = Jm90[i] * 100.0  # 100 N tension
        print(f"     {n:9s} 100 N: shoulder flexion {t[1]:6.2f}, elbow flexion {t[4]:6.2f}, "
              f"supination (about the forearm axis) {t[3:] @ fa_axis:6.2f} Nm")
    bic = [i for i, n in enumerate(names) if n.startswith("BIC")]
    flex = [i for i, n in enumerate(names) if not n.startswith("BIC")]
    check("E1 biceps heads flex the elbow (+y torque)", all(Jm90[i, 4] > 0 for i in bic))
    lo = next(p for p in data["postures"] if p["t"] == 0)
    Jlo = np.array(lo["Jm"]).reshape(nm, 6)
    check(f"E2 biceps heads flex the shoulder with the arm low ({lo['t']:.0f}/{lo['e']:.0f})", all(Jlo[i, 1] > 0 for i in bic),
          f"{np.round(100 * Jlo[bic, 1], 2)} cm; at 90/90 {np.round(100 * Jm90[bic, 1], 2)} cm, see K")
    check("E3 forearm flexors cross only the elbow (zero shoulder moment arms)", np.abs(Jm90[flex, :3]).max() == 0)
    check("E4 forearm flexors: elbow flexion moment arm positive and smaller than the biceps'",
          all(0 < Jm90[i, 4] < min(Jm90[j, 4] for j in bic) for i in flex), str(np.round(100 * Jm90[flex, 4], 2)))
    sup = [Jm90[i, 3:] @ fa_axis for i in bic]
    check("E5 biceps supinates (right arm: torque along the distal-pointing forearm axis > 0)", all(s > 0 for s in sup),
          f"supination moment arms {np.round(100 * np.array(sup), 2)} cm")

    print("\n== F  K_joint = J_m^T diag(k) J_m: Hessian of the elastic energy, structure")
    ch = data["chain"][0]
    k = np.array(ch["k"])
    KJ = np.array(ch["KJ"]).reshape(6, 6)
    check("F1 C# K_joint = J_m^T diag(k) J_m (with the C# J_m)", np.allclose(KJ, Jm90.T @ np.diag(k) @ Jm90, rtol=1e-12, atol=1e-12))

    def energy(dq):
        return 0.5 * sum(k[i] * (a90.length_after(m, dq) - a90.length_after(m, np.zeros(6))) ** 2
                         for i, m in enumerate(body["muscles"]))
    h = 1e-4
    H = np.zeros((6, 6))
    for r in range(6):
        for c in range(6):
            d = np.zeros(6)
            d[r] += h
            d[c] += h
            epp = energy(d)
            d = np.zeros(6)
            d[r] += h
            d[c] -= h
            epm = energy(d)
            d = np.zeros(6)
            d[r] -= h
            d[c] += h
            emp = energy(d)
            d = np.zeros(6)
            d[r] -= h
            d[c] -= h
            emm = energy(d)
            H[r, c] = (epp - epm - emp + emm) / (4 * h * h)
    rel = np.abs(H - KJ).max() / np.abs(KJ).max()
    check("F2 K_joint = Hessian of 1/2 sum k (dl)^2 at rest length (exact path lengths)", rel < 1e-3, f"relative {rel:.1e}")
    ev = np.linalg.eigvalsh(KJ)
    check("F3 symmetric, positive semi-definite", np.allclose(KJ, KJ.T) and ev.min() > -1e-9 * ev.max(),
          f"eigenvalues {np.round(ev, 4)}")
    rank = np.linalg.matrix_rank(KJ, tol=1e-9 * ev.max())
    print(f"     rank {rank} of 6: the 7 muscles span only {rank} joint directions (2 biceps heads + 5 forearm flexors that "
          f"cross the elbow only)")
    kb = k.copy()
    kb[flex] = 0
    Kb = Jm90.T @ np.diag(kb) @ Jm90
    check("F4 biceps only: elbow flexion entry = sum k r^2 of the two heads",
          np.isclose(Kb[4, 4], sum(k[i] * Jm90[i, 4] ** 2 for i in bic)))
    kf = k.copy()
    kf[bic] = 0
    Kf = Jm90.T @ np.diag(kf) @ Jm90
    check("F5 forearm flexors only: no shoulder stiffness (GH block 0)", np.abs(Kf[:3, :3]).max() == 0 and np.abs(Kf[:3, 3:]).max() == 0)

    print("\n== G  hand stiffness measured by the robot -> joints, K_q = J_arm^T K6 J_arm")
    for r in data["robot"]:
        a = Arm(body, torso, r["t"], r["e"], hand_off)
        J = np.array(r["arm"])[3:].reshape(6, 6)
        K6 = np.array(r["K6"]).reshape(6, 6)
        Kq = np.array(r["Kq"]).reshape(6, 6)
        tag = f"{r['t']:.0f}/{r['e']:.0f} {r['case']}"
        check(f"G1 {tag}: C# K_q = J^T K6 J", np.allclose(Kq, J.T @ K6 @ J, rtol=1e-12, atol=1e-10))
        rng = np.random.default_rng(3)
        errs = []
        for _ in range(10):
            dq = rng.normal(size=6) * 1e-5
            h1, r1 = a.hand_after(dq)
            dx = h1 - a.hand
            w = (r1 - r1.T) / 2
            dth = np.array([w[2, 1], w[0, 2], w[1, 0]])
            x6 = np.concatenate([dx, dth])
            errs.append(abs(0.5 * x6 @ K6 @ x6 - 0.5 * dq @ Kq @ dq) / max(0.5 * dq @ Kq @ dq, 1e-30))
        check(f"G2 {tag}: energy 1/2 dx^T K6 dx (own kinematics) = 1/2 dq^T K_q dq", max(errs) < 1e-3, f"max rel {max(errs):.1e}")
        if r["case"].startswith("translation"):
            ky = 500 * ((a.hand[0] - a.elbow[0]) ** 2 + (a.hand[2] - a.elbow[2]) ** 2)
            check(f"G3 {tag}: elbow flexion entry = k x (distance elbow-hand in the sagittal plane)^2",
                  np.isclose(Kq[4, 4], ky), f"{Kq[4, 4]:.1f} Nm/rad, lever {np.sqrt(ky / 500) * 100:.1f} cm")
        if r["case"].startswith("rotation"):
            check(f"G4 {tag}: rotational stiffness passes straight to every axis pair (all four 3x3 blocks = 20 I)",
                  np.allclose(Kq, np.kron(np.ones((2, 2)), 20 * np.eye(3))))

    print("\n== H  what the joint-space comparison can see (J_arm rank 5)")
    J = np.array(data["postures"][0]["arm"])[3:].reshape(6, 6)
    s = np.linalg.svd(J, compute_uv=False)
    check("H1 J_arm has rank 5 (two 3-axis joints, one redundant direction)", np.sum(s > 1e-9 * s[0]) == 5,
          f"singular values {np.round(s, 4)}")
    ua = a90.elbow / np.linalg.norm(a90.elbow)
    null = np.concatenate([ua, -ua]) / np.sqrt(2)
    check("H2 null vector = spin about the upper-arm axis at the shoulder, undone at the elbow", np.abs(J @ null).max() < 1e-12)
    Kr = np.array(data["robot"][2]["Kq"]).reshape(6, 6)
    check("H3 any robot K_q is blind to that direction (K_q null = 0)", np.abs(Kr @ null).max() < 1e-9)
    print(f"     chain K_joint along it: {null @ KJ @ null:.4f} Nm/rad (the sensor side sees it, the robot cannot)")

    print("\n== L  where the chain puts the hand stiffness (sagittal plane, flexion axes only; information, no pass/fail)")
    for p in [q for q in data["postures"] if q["e"] == 90 and q["t"] in (90, 60, 30)]:
        a = Arm(body, torso, p["t"], p["e"], hand_off)
        Jm = np.array(p["Jm"]).reshape(nm, 6)
        k = np.array(data["chain"][0]["k"])
        Jp = np.array(p["arm"])[3:].reshape(6, 6)[[0, 2]][:, [1, 4]]  # hand x, z from shoulder and elbow flexion
        for label, kk in (("biceps only", np.where([n.startswith("BIC") for n in names], k, 0)),
                          ("all 7", k), ("+ a shoulder-only spring 2x the elbow entry", None)):
            if kk is None:
                Kq = Jm.T @ np.diag(k) @ Jm
                Kq2 = Kq[np.ix_([1, 4], [1, 4])] + np.diag([2 * Kq[4, 4], 0])
            else:
                Kq2 = (Jm.T @ np.diag(kk) @ Jm)[np.ix_([1, 4], [1, 4])]
            Ji = np.linalg.inv(Jp)
            Kx = Ji.T @ Kq2 @ Ji
            w, v = np.linalg.eigh(Kx)
            ang = np.degrees(np.arctan2(v[1, 1], v[0, 1])) % 180
            sh = np.degrees(np.arctan2(a.hand[2], a.hand[0])) % 180
            print(f"     arm {p['t']:3.0f}/90 {label:45s}: stiff axis {ang:5.1f} deg (x-z plane), line shoulder->hand "
                  f"{sh:5.1f} deg, ratio {w[1] / max(w[0], 1e-12):6.1f}")

    print("\n== M  Sierotowicz & Castellini 2023 (BPEX 9 065008): their definitions vs this code (90/90)")
    print("     Sec. 2.3 defines J_mus = dl/dq and J_arm = dx/dq; D1 and B2 show this code meets both exactly.")
    print("     Eq. 8c: J_arm columns [e x (x_hand - j); e] -> B3, C1-C7. Eq. 7: tau = J_mus^T f -> E.")
    print("     Eq. 2-3 approximate the moment arm by the torque averaged along the whole line of action:")
    for i, m in enumerate(body["muscles"]):
        pts = a90.points(m)
        L = a90.length(pts)
        out = []
        for jn, jc in ((0, 1), (1, 4)):
            j = a90.joints[jn]
            if not any(s_ > jn for s_, _ in pts) or not any(s_ <= jn for s_, _ in pts):
                out.append((0.0, Jm90[i, jc]))
                continue
            t = sum(np.cross(pts[q - 1][1] - j, pts[q - 1][1] - pts[q][1]) for q in range(1, len(pts))) / L
            out.append((t[1], Jm90[i, jc]))
        print(f"       {names[i]:9s} shoulder flexion: averaged {100 * out[0][0]:6.2f} vs exact {100 * out[0][1]:6.2f} cm;"
              f"  elbow flexion: averaged {100 * out[1][0]:6.2f} vs exact {100 * out[1][1]:6.2f} cm")

    print("\n== I  lags -> speed -> muscle stiffness -> K_joint (numbers by hand)")
    sp = data["params"]["Speed"]
    get = lambda key: float(next(x for x in sp if x.startswith(key + ":")).split(":")[1])
    fs, d, lmin, lmax = get("sample_rate_hz"), get("spacing_m"), get("lag_min"), get("lag_max")
    mp = data["params"]["Muscles"]
    rho = float(next(x for x in mp if x.startswith("rho:")).split(":")[1])
    c = float(next(x for x in mp if x.startswith("scale:")).split(":")[1])
    pair = [m["pair"] for m in body["muscles"]]
    gain = np.array([c * rho * m["pcsa_cm2"] * 1e-4 / m["lopt_m"] for m in body["muscles"]])
    prev = None
    for ch in data["chain"]:
        lags = ch["lags"]
        v_exp = []
        for p_, lag in enumerate(lags):
            if abs(lag) < lmin:
                v_exp.append(prev[p_])
            else:
                v_exp.append(d * fs / min(abs(lag), lmax))
        v = np.array(ch["v"])
        k = np.array(ch["k"])
        ok = np.allclose(v, v_exp) and np.allclose(k, gain * v[pair] ** 2)
        mu = rho * v ** 2 / 1000
        print(f"     lags {lags}: v {np.round(v, 2)} m/s, shear modulus rho v^2 {np.round(mu, 1)} kPa, "
              f"k BIClong {k[0]:.0f} N/m, elbow flexion K {np.array(ch['KJ'])[4 * 6 + 4]:.3f} Nm/rad")
        check(f"I1 lags {lags}: v = d f_s/|lag| (held below lag_min, clipped at lag_max), k = c rho v^2 PCSA/l_opt", ok)
        prev = v

    if osim:
        print("\n== K  simplified model vs the full MoBL-ARMS paths (OpenSim file: shoulder girdle rhythm on, wrapping off)")
        sys.path.insert(0, osim_code)
        from make_body_model import Model
        base = {"elv_angle": np.pi / 2, "shoulder_rot": 0.0, "pro_sup": 0.0, "flexion": 0.0, "deviation": 0.0}

        def mobl_len(n, q):
            mm = Model(osim, q)
            pts = [mm.to_ground(b, p) for b, p in mm.muscle_path(n)]
            return sum(np.linalg.norm(pts[i + 1] - pts[i]) for i in range(len(pts) - 1))
        m90 = Model(osim, dict(base, shoulder_elv=np.pi / 2, elbow_flexion=np.pi / 2))
        hum = m90.frames["humerus"][0] @ np.array([0, -1.0, 0])
        check("K0 MoBL elevation plane 90 deg is forward flexion (humerus points forward at elevation 90)",
              hum[0] > 0.95, f"humerus axis {np.round(hum, 3)} (MoBL x forward, y up, z right)")
        h = 1e-5
        worst_el = 0
        tuned = {n for n, r in body.get("moment_arm_tuning", {}).get("muscles", {}).items() if r["set"] == "elbow_flexion"}
        print("     moment arms (cm), elbow 90: ours (fixed girdle, rotation of the humerus about GH) | full MoBL -dl/dq")
        for p in data["postures"]:
            if p["e"] != 90:
                continue
            Jm = np.array(p["Jm"]).reshape(nm, 6)
            q = dict(base, shoulder_elv=np.radians(p["t"]), elbow_flexion=np.pi / 2)
            for i, n in enumerate(names):
                sh = -(mobl_len(n, dict(q, shoulder_elv=q["shoulder_elv"] + h)) - mobl_len(n, dict(q, shoulder_elv=q["shoulder_elv"] - h))) / (2 * h)
                el = -(mobl_len(n, dict(q, elbow_flexion=q["elbow_flexion"] + h)) - mobl_len(n, dict(q, elbow_flexion=q["elbow_flexion"] - h))) / (2 * h)
                if n not in tuned:
                    worst_el = max(worst_el, abs(Jm[i, 4] - el) / el)
                if n in ("BIClong", "BICshort", "FCR", "FCU"):
                    print(f"       arm {p['t']:3.0f}: {n:9s} shoulder {100 * Jm[i, 1]:6.2f} | {100 * sh:6.2f}   elbow {100 * Jm[i, 4]:5.2f} | {100 * el:5.2f}")
        check(f"K1 elbow flexion moment arms within 10 % of the full MoBL paths (muscles not tuned to literature: "
              f"{', '.join(n for n in names if n not in tuned) or 'none'}; arm 0-90 deg)", worst_el < 0.10,
              f"worst {100 * worst_el:.1f} % (rest: MoBL's oblique elbow axis vs the robot y axis)")

    if "moment_arm_tuning" in body and untuned:
        print("\n== T  tuning to literature moment arms (body model 'moment_arm_tuning'), own geometry")
        rec = body["moment_arm_tuning"]
        ub = json.load(open(untuned))
        au, at = Arm(ub, torso, 90, rec["elbow_deg"], hand_off), Arm(body, torso, 90, rec["elbow_deg"], hand_off)

        def arms(a, b, n, cols):
            m = next(x for x in b["muscles"] if x["name"] == n)
            out = []
            for c in cols:
                dq = np.zeros(6)
                dq[c] = 1e-6
                lp = a.length_after(m, dq)
                dq[c] = -1e-6
                out.append(-(lp - a.length_after(m, dq)) / 2e-6)
            return np.array(out)
        fa = (at.wrist - at.elbow) / np.linalg.norm(at.wrist - at.elbow)
        for n, r in rec["muscles"].items():
            ju, jt = arms(au, ub, n, range(6)), arms(at, body, n, range(6))
            val = 100 * (jt[4] if r["set"] == "elbow_flexion" else jt[3:] @ fa)
            check(f"T1 {n}: {r['set']} at elbow {rec['elbow_deg']} = {r['value_cm']} cm (own path lengths)",
                  abs(val - r["value_cm"]) < 1e-3, f"{val:.3f} cm; {r['point']} moved {r['moved_mm']} mm")
            check(f"T2 {n}: shoulder moment arms unchanged", np.allclose(ju[:3], jt[:3], atol=1e-9),
                  f"max change {np.abs(ju[:3] - jt[:3]).max():.1e} m")
            if r["set"] == "supination":
                check(f"T3 {n}: elbow flexion moment arm kept", abs(jt[4] - ju[4]) < 1e-6, f"{100 * jt[4]:.3f} cm")

    if lit:
        print("\n== J  moment arms vs literature (90/90 here; literature condition in the refs file)")
        for item in lit["moment_arms"]:
            i = names.index(item["muscle"])
            col = {"elbow_flexion": 4, "shoulder_flexion": 1}.get(item["axis"])
            val = 100 * (Jm90[i, col] if col is not None else Jm90[i, 3:] @ fa_axis)
            lo, hi = item["range_cm"]
            check(f"J {item['muscle']} {item['axis']}: model {val:.2f} cm vs {lo}-{hi} cm ({item['source']})",
                  lo <= val <= hi)
        if "elbow_angles" in lit:
            print("     other elbow angles (information): flexion moment arm, model vs literature mean")
            for item in lit["elbow_angles"]:
                i = names.index(item["muscle"])
                a = Arm(body, torso, 90, item["elbow_deg"], hand_off)
                m = body["muscles"][i]
                dq = np.zeros(6)
                dq[4] = 1e-6
                lp = a.length_after(m, dq)
                dq[4] = -1e-6
                val = -(lp - a.length_after(m, dq)) / 2e-6
                print(f"       {item['muscle']:8s} elbow {item['elbow_deg']:3d}: model {1000 * val:5.1f} mm, "
                      f"literature {item['mean_mm']:5.1f} mm ({item['values_mm']}, {item['source']})")

    print(f"\n{len(FAILS)} FAIL" + (": " + "; ".join(FAILS) if FAILS else ""))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
