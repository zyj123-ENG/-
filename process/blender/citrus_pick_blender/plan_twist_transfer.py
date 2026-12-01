"""Compute the revised picking and low-height transfer poses."""

import json
from math import cos, radians, sin
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from arm_geometry import PICK_CENTER, TOOL_OUT, rotate, tool_pose, unit


HERE = Path(__file__).resolve().parent
HOLD = 58
DETACH = 92
RELEASE = 207
LAST = 400
RETURN = 232
DROP = np.array((.247, -.010, .464))
DROP_ANGLES = np.array((174.616, -62.251, 27.096, -28.126, 94.0))
LIMITS = (np.array((-17., -86., -65., -104., -45.)),
          np.array((189., 24., 85., 90., 102.)))


def ease(value):
    value = np.clip(value,0.,1.)
    return value*value*(3.-2.*value)


def fix_roll(target, roll, start, guide):
    def residual(angles):
        point,out,_ = tool_pose((*angles,roll))
        return np.r_[(point-target)*280., (out-TOOL_OUT)*.85,
                     (angles-guide)*np.array((.013,.023,.014,.012))]
    fit = least_squares(residual,start[:4],bounds=(LIMITS[0][:4],LIMITS[1][:4]),
                        max_nfev=65)
    return np.r_[fit.x,roll]


def transfer_pose(target, yaw_hint, dip, roll_hint, wrist_hint, start):
    axis = rotate((0.,0.,1.),yaw_hint) @ np.array((-cos(radians(dip)),0.,-sin(radians(dip))))

    def residual(angles):
        point,out,_ = tool_pose(angles)
        yaw, shoulder, elbow, wrist, roll = angles
        return np.r_[
            (point-target)*230.,
            (out-axis)*2.25,
            (yaw-yaw_hint)*.010,
            (wrist-wrist_hint)*.022,
            (roll-roll_hint)*.025,
        ]

    fit = least_squares(residual,np.clip(start,*LIMITS),bounds=LIMITS,max_nfev=105)
    return fit.x


def exact_drop():
    target_out = tool_pose(DROP_ANGLES)[1]

    def residual(angles):
        point,out,_ = tool_pose(angles)
        return np.r_[(point-DROP)*260., (out-target_out)*3.]

    return least_squares(residual,DROP_ANGLES,bounds=LIMITS,max_nfev=65).x


def make_plan():
    zero = np.zeros(5)
    keys = [(1,np.array((0., -1.5, 8.2, -2.8, 0.))),
            (24,np.array((0., -.5, 5., -1.6, 0.))),
            (45,zero.copy()),(HOLD,zero.copy()),(64,zero.copy())]
    pose = zero
    for frame in range(66,DETACH+1,2):
        if frame <= 75:
            roll = 14.*ease((frame-64.)/11.)
        else:
            roll = 14.+44.*ease((frame-75.)/17.)
        press_fraction = ease((frame-64.)/(DETACH-64.))
        target = PICK_CENTER + np.array((.0014,-.0012,.0018))*press_fraction
        pose = fix_roll(target,roll,pose,np.zeros(4))
        keys.append((frame,pose))

    snap = pose
    for frame in range(94,110,2):
        fraction = ease((frame-DETACH)/16.)
        target = (PICK_CENTER + np.array((.0014,-.0012,.0018))
                  + np.array((.038,-.048,.028))*fraction)
        pose = fix_roll(target,58.+7.*fraction,pose,snap[:4])
        keys.append((frame,pose))

    via = [
        (118,(-.251,-.131,.663),52,18,67,-10),
        (133,(-.184,-.218,.637),76,32,70,-19),
        (149,(-.049,-.293,.596),107,45,73,-25),
        (166,(.116,-.272,.551),132,60,77,-36),
        (182,(.227,-.152,.512),158,70,82,-41),
        (191,(.249,-.073,.490),167,72,84,-42),
    ]
    for frame, xyz, yaw, dip, roll, wrist in via:
        pose = transfer_pose(np.array(xyz),yaw,dip,roll,wrist,pose)
        if np.linalg.norm(tool_pose(pose)[0]-xyz) > .004:
            raise ValueError(f"Transfer waypoint {frame} was not reachable")
        keys.append((frame,pose))

    final = exact_drop()
    keys.extend(((199,final),(216,final)))
    pose = transfer_pose(np.array((.231,-.058,.537)),168,68,74,-38,final)
    keys.append((RETURN,pose))
    keys.append((LAST,pose.copy()))
    for frame, angles in keys:
        pos,out,rail = tool_pose(angles)
        print(f"{frame:3}",np.round(angles,1),np.round(pos,4),
              "tool",np.round(out,2),"jaw",np.round(rail,2))
    (HERE / "twist_arm_plan.json").write_text(
        json.dumps([[frame,pose.tolist()] for frame,pose in keys],indent=2),
        encoding="utf-8",
    )


if __name__ == "__main__":
    make_plan()
