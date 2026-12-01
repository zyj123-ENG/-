import json
from itertools import product
from pathlib import Path
import numpy as np

asm = Path(r"C:\Users\Abandon\Desktop\ai factory\zyj3\zyj_repo\process\blender\citrus_pick_blender\mesh\assembly.json")
data = json.loads(asm.read_text(encoding="utf-8"))
transforms = {}
depths = {}
for c in data["components"]:
    rel = np.eye(4)
    rel[:3] = c["local"]
    p = c["parent"]
    transforms[c["id"]] = rel if p is None else transforms[p] @ rel
    depths[c["id"]] = 0 if p is None else depths[p] + 1
    part = data["meshes"].get(c["part"])
    prefix = "  " * depths[c["id"]] + f"{c['id']:3d} [{c['name']}]"
    if part is None:
        print(prefix, "<ASM>")
    else:
        pts = np.array(list(product(*zip(*part["bounds"])))) @ transforms[c["id"]][:3, :3].T + transforms[c["id"]][:3, 3]
        wpts = np.column_stack([pts[:, 2] - 190.0, pts[:, 0] - 52.5, pts[:, 1] + 178.2])
        lo, hi = wpts.min(axis=0), wpts.max(axis=0)
        print(prefix, "center_mm=", np.round((lo + hi) / 2, 1), "size_mm=", np.round(hi - lo, 1))
