"""Generate nearby low transfer poses for the mesh clearance check."""

import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from arm_geometry import tool_pose
from plan_twist_transfer import DROP, exact_drop


here = Path(__file__).resolve().parent
seed = exact_drop()
poses = []
for wrist in [seed[3]-12,seed[3]-8,seed[3]-4,seed[3],seed[3]+4,seed[3]+8,seed[3]+12]:
    for roll in np.arange(52.,96.,3):
        def error(angles):
            return tool_pose((*angles,wrist,roll))[0]-DROP

        fit = least_squares(error,seed[:3],bounds=([162,-83,9],[186,-48,51]),max_nfev=50)
        if np.linalg.norm(fit.fun)<.001:
            poses.append([*fit.x,wrist,roll])
poses.append(seed.tolist())
(here/"low_drop_candidates.json").write_text(json.dumps(poses),encoding="utf-8")
print(f"{len(poses)} low-height candidates")
