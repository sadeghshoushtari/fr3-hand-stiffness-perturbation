"""Reference for the wrist chain, from the offline Python model (Thesis Report/scripts/wrist_model_20261222).
  python make_reference.py <wrist_model folder> <out.json>"""
import json
import sys

import numpy as np

sys.path.insert(0, sys.argv[1])
import compare as c  # noqa: E402
from lever_model import make  # noqa: E402

G = {"biceps": ("cb", "b"), "flexors": ("cf", "f")}
f = json.load(open(sys.argv[1] + "/frozen_parameters_20261223.json"))
p, predict = f["parameters"], make(f["lever_m"], 0.0)
cases = []
for d in c.D:
    for support in (0.0, p["ks"]):
        kt, kr = predict({**d, "sup": support > 0}, p, G)
        cases.append({"ua": d["ua"], "el": d["el"], "vb": d["vb2"] ** 0.5, "vf": d["vf2"] ** 0.5, "support": support,
                      "kt": np.ravel(kt).tolist(), "kr": np.ravel(kr).tolist()})
json.dump(cases, open(sys.argv[2], "w"))
print(len(cases), "cases")
