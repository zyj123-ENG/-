"""Explore reachable discharge poses before keyframing the revised arm."""

import numpy as np
from scipy.optimize import least_squares

from arm_geometry import JOINT_CENTERS, pose_chain, tool_pose, unit


bounds = (np.array((110., -82., -121., -105., -95.)),
          np.array((221., 34., 36., 113., 95.)))
bin_targets = [
    np.array((.247, -.010, .464)),
    np.array((.262, -.015, .470)),
    np.array((.254, .005, .478)),
]
down_angles = [(0.,0.,-1.),(.3,0.,-.95),(-.27,0.,-.96),(.18,-.32,-.93),
               (.18,.32,-.93),(-.42,0.,-.91)]


def search():
    rng = np.random.default_rng(773)
    answers = []
    for target in bin_targets:
        for down in down_angles:
            direction = unit(down)
            for rail_dir in (-1,1):
                for start in ((176,-43,-66,27,0),(193,-54,-74,12,38),
                              (161,-45,-57,-15,-34),(185,-64,-84,38,54)):
                    def residual(angles):
                        pos, axis, rail = tool_pose(angles)
                        return np.r_[
                            (pos-target)*160,
                            (axis-direction)*4.5,
                            (rail[1]-rail_dir)*.51,
                            angles[4]*.0012,
                        ]
                    start = np.clip(np.array(start)+rng.normal(0,3,5),*bounds)
                    fit = least_squares(residual,start,bounds=bounds,max_nfev=85)
                    a = fit.x
                    pos,axis,rail = tool_pose(a)
                    error = np.linalg.norm(pos-target)
                    if error > .005:
                        continue
                    frames = pose_chain(a)
                    elbow_r, elbow_t = frames[1]
                    e = elbow_r@JOINT_CENTERS[2]+elbow_t
                    cost = np.linalg.norm(fit.fun)
                    if any(np.linalg.norm(old[1]-a)<4.0 for old in answers):
                        continue
                    answers.append((cost,a,pos,axis,rail,e))
    for score,a,pos,axis,rail,e in sorted(answers,key=lambda row:row[0])[:32]:
        print(f"{score:5.3f}",np.round(a,2),
              "p",np.round(pos,3),"out",np.round(axis,3),
              "jaw",np.round(rail,3),"elbow",np.round(e,3))


if __name__ == "__main__":
    search()
