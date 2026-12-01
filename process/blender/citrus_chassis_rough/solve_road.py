"""Compute a paired low-speed geometric road-contact demonstration."""

import json
from math import atan2, degrees
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from rough_kinematics import (
    FRAMES, PINS, WHEELS_MM, closure, position_for_frame, road_height,
    turn, wheel_centers, yaw_demo,
)


HERE = Path(__file__).resolve().parent
PAIR_CHECKS = (
    ("La","O","A"),("La","O","B"),("La","B","RB"),("Lb","O","U"),
    ("Lc","U","AU"),("Ld","U","BU"),("Li","A","AU"),("Li","A","AX"),
    ("Le","B","BU"),("Le","B","BX"),("Lh","A","LB"),("Lj","AX","LT"),
    ("Lf","BX","RT"),("Lg","RB","RT"),("Lk","LB","LT"),
)
SUPPORT_OFFSETS = {
    name: np.linspace(-radius,radius,257)*.001
    for name,(*_,radius) in WHEELS_MM.items()
}


def support(x,wheel):
    offsets = SUPPORT_OFFSETS[wheel]
    radius = WHEELS_MM[wheel][-1]*.001
    local_surface = road_height(x+offsets)
    height = local_surface + np.sqrt(np.maximum(0,radius**2-offsets**2))
    index = int(np.argmax(height))
    return float(height[index]),float(x+offsets[index]),float(local_surface[index])


def pitched(centers,pitch,x):
    return {name:turn(point,pitch) + np.array((x,0.)) for name,point in centers.items()}


def conditions(alpha,beta,lift,pitch,x):
    links,pins = closure(alpha,beta)
    centers = pitched(wheel_centers(links),pitch,x)
    contacts = {}
    for name,point in centers.items():
        height,hit_x,hit_z = support(point[0],name)
        contacts[name] = (point[1]+lift-height,hit_x,hit_z)
    return links,pins,centers,contacts


def phase_data(alpha,beta,body_z,pitch,x,last,rolls):
    links,pins,centers,contact = conditions(alpha,beta,body_z,pitch,x)
    for name,p in centers.items():
        if last is not None:
            previous = last["wheels"][name]["center"]
            delta = p[0]-previous[0]
            distance = np.hypot(delta,p[1]+body_z-previous[1])
            if abs(delta) > 1e-10:
                rolls[name] += np.sign(delta)*distance/(WHEELS_MM[name][-1]*.001)
    for group,a,b in PAIR_CHECKS:
        a0,b0 = PINS[a],PINS[b]
        assert abs(np.linalg.norm(pins[a]-pins[b])-np.linalg.norm(a0-b0)) < 1.2e-8
    return {
        "lift":body_z,"alpha":alpha,"beta":beta,
        "links":{name:[*center,angle] for name,(center,angle) in links.items()},
        "wheels":{name:{"center":[p[0],p[1]+body_z],
                         "gap":contact[name][0],"contact":list(contact[name][1:]),
                         "roll":rolls[name]}
                  for name,p in centers.items()},
    }


def solve():
    rows = []
    seed = np.zeros(3)
    spins = [{n:0. for n in WHEELS_MM} for _ in range(2)]
    for frame in range(1,FRAMES+1):
        x = float(position_for_frame(frame))
        pitch = .72*atan2(float(road_height(x+.2231)-road_height(x-.2390)),.4621)

        def residual(movement):
            a,b,z = movement
            *_, contact = conditions(a,b,z,pitch,x)
            return np.array([value[0] for value in contact.values()])*1000

        fit = least_squares(
            residual,seed,bounds=([-.40,-.57,-.10],[.40,.57,.10]),
            ftol=1e-10,xtol=1e-10,gtol=1e-10,max_nfev=45,
        )
        if max(abs(residual(fit.x))) > .008:
            raise RuntimeError(f"Road contact did not converge at {frame}")
        seed = fit.x
        last = rows[-1] if rows else {"moving":None,"locked":None}
        moving = phase_data(*fit.x,pitch,x,last["moving"],spins[0])
        *_, locked_contact = conditions(0.,0.,0.,pitch,x)
        lock_lift = -min(gap for gap,*_ in locked_contact.values())
        locked = phase_data(0.,0.,lock_lift,pitch,x,last["locked"],spins[1])
        rows.append({"frame":frame,"x":x,"pitch":pitch,
                     "steering":yaw_demo(frame),"moving":moving,"locked":locked})

    worst = max((wheel["gap"],row["frame"],name) for row in rows
                for name,wheel in row["locked"]["wheels"].items())
    max_tilt = max(abs(row["moving"]["links"][name][2]) for row in rows for name in ("Lg","Lk"))
    assert max_tilt < .000005
    print("Maximum locked gap and frame",round(worst[0]*1000,2),worst[1],worst[2])
    print("Maximum carrier angle error (deg)", degrees(max_tilt))
    print("Alpha", min(degrees(row["moving"]["alpha"]) for row in rows),
          max(degrees(row["moving"]["alpha"]) for row in rows))
    print("Beta", min(degrees(row["moving"]["beta"]) for row in rows),
          max(degrees(row["moving"]["beta"]) for row in rows))
    results = {"frames":rows,"locked_peak":worst,"carrier_angle_deg":degrees(max_tilt)}
    (HERE/"rough_motion.json").write_text(json.dumps(results),encoding="utf-8")


if __name__ == "__main__":
    solve()
