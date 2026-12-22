"""Body model with a wrist (body_model_mobl_arms_wrist.json) from the tuned body_model_mobl_arms.json and MoBL-ARMS.

Adds the segment "hand" (in line with the forearm, origin at the wrist centre) and the joint WR: path points that MoBL-ARMS
puts on the proximal carpal row or the hand move to it, so the forearm flexors get moment arms about the wrist. The finger
flexors that cross only the wrist (FDSM, FDSI, FDP) are added to the forearm pair. The routing of the seven muscles tuned
in body_model_mobl_arms.json is kept.
  python make_wrist_model.py MoBL_ARMS_module2_4_allmuscles.osim body_model_mobl_arms.json body_model_mobl_arms_wrist.json
"""
import json
import sys

import numpy as np

from make_body_model import FRAME_BODY, HOLZBAUR, PAIRS, SEGMENT_OF_BODY, Model

HAND_BODIES = ("proximal_row", "hand")


def main(osim, tuned_path, out_path):
    pose = {"shoulder_elv": 0.0, "elv_angle": 0.0, "shoulder_rot": 0.0, "elbow_flexion": 0.0, "pro_sup": 0.0,
            "flexion": 0.0, "deviation": 0.0}
    model = Model(osim, pose)
    body = json.load(open(tuned_path))
    wrist = np.array(body["links"]["forearm"])
    shoulder, elbow = model.frames["humerus"][1], model.frames["ulna"][1]
    origin = [shoulder, shoulder, elbow]
    tuned = {m["name"]: m for m in body["muscles"]}
    names = ["torso", "upper_arm", "forearm", "hand"]
    muscles = []
    for pair, group in enumerate(PAIRS.values()):
        for name in group:
            points = model.muscle_path(name)
            if name in tuned:
                path = [(names.index(p["segment"]), np.array(p["p"])) for p in tuned[name]["path"]]
            else:
                path = [(s, model.frames[FRAME_BODY[s]][0].T @ (model.to_ground(b, p) - origin[s]))
                        for b, p in points for s in [SEGMENT_OF_BODY[b]]]
            assert len(path) == len(points), name
            path = [(3, p - wrist) if b in HAND_BODIES else (s, p) for (b, _), (s, p) in zip(points, path)]
            pcsa, lopt = HOLZBAUR[name]
            muscles.append({"name": name, "pair": pair, "pcsa_cm2": pcsa, "lopt_m": lopt / 100,
                            "path": [{"segment": names[s], "p": [round(float(v), 6) for v in p]} for s, p in path]})
    out = {"format": "body_model/1", "source": body["source"] + "; wrist and hand added by make_wrist_model.py",
           "pairs": body["pairs"], "segments": names,
           "joints": body["joints"] + [{"name": "WR", "segment": "hand"}], "links": body["links"], "muscles": muscles}
    json.dump(out, open(out_path, "w"), indent=1)
    print(f"{out_path}: {len(muscles)} muscles ({', '.join(m['name'] for m in muscles)})")


if __name__ == "__main__":
    main(*sys.argv[1:4])
