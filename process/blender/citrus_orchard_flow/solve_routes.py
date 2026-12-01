"""Bake the six-wheel suspension and the receiving cart on one dirt route."""

import json
import sys
from math import atan2
from pathlib import Path

import numpy as np
from scipy.optimize import brentq, least_squares


HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"citrus_chassis_rough"))
from rough_kinematics import WHEELS_MM, closure, turn, wheel_centers
from route_model import (
    CART_DOCK_X, CART_EXIT_X, CART_START_X, DRIVE_END, LAST, PICKER_START_X,
    eased_travel, pick_frame, profile,
)


RADIUS = {name: value[-1]*.001 for name,value in WHEELS_MM.items()}
RADIUS["cart"] = .033
SAMPLES = {key:np.linspace(-r,r,241) for key,r in RADIUS.items()}
TIRE_ARC = {key:np.sqrt(np.maximum(0.,RADIUS[key]**2-t*t)) for key,t in SAMPLES.items()}


def support_height(x,key):
    offset = SAMPLES[key]
    return float(np.max(profile(x+offset)+TIRE_ARC[key]))


def wheel_state(alpha,beta,pitch,x):
    links,_ = closure(alpha,beta)
    centers = {key:turn(pos,pitch)+np.array((x,0.))
               for key,pos in wheel_centers(links).items()}
    support = [support_height(pos[0],name)-pos[1] for name,pos in centers.items()]
    return links,centers,np.array(support)


def picker_rows():
    poses = []
    spin = {key:0. for key in WHEELS_MM}
    seed = np.zeros(3)
    last_centers = None
    worst_gap = 0
    for frame in range(1,DRIVE_END+1):
        x = eased_travel(frame,1,DRIVE_END,PICKER_START_X,0.,.098)
        pitch = .72*atan2(float(profile(x+.2231)-profile(x-.2390)),.4621)

        def residual(q):
            alpha,beta,lift = q
            return (lift-wheel_state(alpha,beta,pitch,x)[2])*1000

        fit = least_squares(residual,seed,bounds=([-.40,-.53,-.09],[.40,.53,.09]),
                            ftol=1e-10,xtol=1e-10,gtol=1e-10,max_nfev=40)
        gap = max(abs(residual(fit.x)))
        if gap > .006:
            raise RuntimeError(f"Failed to solve picker frame {frame}: {gap:.4f} mm")
        worst_gap = max(worst_gap,gap)
        seed = fit.x
        alpha,beta,lift = seed
        links,centers,_ = wheel_state(alpha,beta,pitch,x)
        new_centers = {name:pos+np.array((0.,lift)) for name,pos in centers.items()}
        if last_centers:
            for name,pos in new_centers.items():
                motion = pos-last_centers[name]
                spin[name] += np.sign(motion[0])*np.linalg.norm(motion)/RADIUS[name]
        poses.append({
            "frame":frame,"x":x,"pitch":pitch,"steering":[0.,0.],
            "moving":{"lift":lift,"alpha":alpha,"beta":beta,
                      "links":{key:[float(p[0]),float(p[1]),float(a)] for key,(p,a) in links.items()},
                      "wheels":{key:{"roll":value} for key,value in spin.items()}},
        })
        last_centers = new_centers
    bias = -poses[-1]["moving"]["lift"]
    for row in poses:
        row["moving"]["lift"] += bias
    poses.append({**poses[-1],"frame":LAST})
    print("Picker stopped at the picking origin, terrain bias (mm)",round(bias*1000,3))
    print("Maximum picker support gap (mm)",worst_gap)
    return poses,bias


def cart_rows(bias):
    result = []
    previous = None
    spin = [0.,0.]
    min_belly = .1
    first,dock,depart = pick_frame(222),pick_frame(287),pick_frame(363)
    for frame in range(1,LAST+1):
        if frame<=depart:
            x = eased_travel(frame,first,dock,CART_START_X,CART_DOCK_X,.18)
        else:
            x = eased_travel(frame,depart,LAST,CART_DOCK_X,CART_EXIT_X,.19)

        def heights(pitch):
            axles = [turn((dx,.033),pitch)+np.array((x,0.)) for dx in (-.102,.102)]
            supports = [support_height(p[0],"cart")-p[1] for p in axles]
            return axles,supports

        def difference(pitch):
            _,heights_at_angle = heights(pitch)
            return heights_at_angle[0]-heights_at_angle[1]

        pitch = brentq(difference,-.59,.59,xtol=1e-12)
        axles,supported = heights(pitch)
        lift = supported[0]+bias
        centers = [p+np.array((0.,lift)) for p in axles]
        if previous is not None:
            for index in range(2):
                d = centers[index]-previous[index]
                spin[index] += np.sign(d[0])*np.linalg.norm(d)/RADIUS["cart"]
        previous = centers
        # A sample along the lower frame of the receiving robot.
        for dx in np.linspace(-.143,.143,13):
            local = turn((dx,.022),pitch)
            min_belly = min(min_belly,local[1]+lift-float(profile(x+local[0]))-bias)
        result.append({"frame":frame,"x":x,"z":lift,"pitch":pitch,"roll":spin.copy()})
    assert abs(result[dock-1]["pitch"])<1e-8
    assert abs(result[dock-1]["x"]-CART_DOCK_X)<1e-8
    assert min_belly > .001
    print("Minimum receiving chassis clearance (mm)",round(min_belly*1000,3))
    return result


if __name__ == "__main__":
    picker,bias = picker_rows()
    cart = cart_rows(bias)
    target = {"picker":picker,"cart":cart,"level_bias":bias}
    (HERE/"orchard_routes.json").write_text(json.dumps(target),encoding="utf-8")
