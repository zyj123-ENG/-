"""Measured joint geometry of the submitted rocker and bogie assembly."""

from math import atan2, cos, sin, sqrt

import numpy as np


PIN_DATA_MM = {
    "O": (8.58397,153.20000),         # La / Lb
    "U": (9.14299,207.19711),         # Lc / Ld / Lb
    "A": (-111.21757,146.30147),      # La / Lh / Li
    "AU": (-110.65855,200.29857),     # Lc / Li
    "AX": (-151.41215,209.62125),     # Li / Lj
    "LT": (-279.28397,113.45059),     # Lj / Lk
    "LB": (-239.08939,50.13080),      # Lh / Lk
    "B": (158.00693,149.39854),       # La / Le
    "BU": (158.56595,203.39564),      # Ld / Le
    "BX": (199.37890,192.85380),      # Le / Lf
    "RT": (264.35685,88.80232),       # Lf / Lg
    "RB": (222.98487,45.34706),       # La / Lg
}
PINS = {name: np.array(coords)*.001 for name,coords in PIN_DATA_MM.items()}
GROUP_PIVOTS = {
    "La":"O", "Lb":"O", "Lc":"U", "Ld":"U", "Le":"B", "Lf":"BX",
    "Lg":"RB", "Lh":"A", "Li":"A", "Lj":"AX", "Lk":"LB",
}
WHEELS_MM = {
    "left": (-238.975,244.72550,61.18021,55.0000),
    "middle": (-16.22468,237.5000,57.55266,57.63938),
    "right": (223.09926,243.51300,56.39647,55.0000),
}
WHEEL_GROUPS = {"left":"Lk","middle":"Lh","right":"Lg"}
STEER_LINES_MM = {
    "left": (-238.1218,244.72550,143.630),
    "right": (223.950,243.51300,138.836),
}
STEER_AXIS = np.array((.01035,0.,.9999464))
AXLE_DIRECTIONS = {
    "near": np.array((-.7047452,.709423,.007296)),
    "far": np.array((.7047452,.709423,-.007296)),
}
FPS = 20
FRAMES = 330
DRIVE_START = 46
FORWARD_X = -1.
TRAVEL_START = -.325*FORWARD_X
TRAVEL_END = 1.560*FORWARD_X
ROAD_LIMITS = tuple(sorted((-1.16*FORWARD_X,2.35*FORWARD_X)))
BUMP = (.350*FORWARD_X,.190,.045)
DIP = (.940*FORWARD_X,.200,-.033)


def turn(point, angle):
    x,z = point
    c,s = cos(angle),sin(angle)
    return np.array((c*x-s*z,s*x+c*z))


def cross2(a,b):
    return a[0]*b[1]-a[1]*b[0]


def intersection(center1, center2, rest1, rest2, rest_target):
    first_length = np.linalg.norm(rest_target-rest1)
    second_length = np.linalg.norm(rest_target-rest2)
    side = np.sign(cross2(rest2-rest1,rest_target-rest1))
    delta = center2-center1
    distance = np.linalg.norm(delta)
    along = (first_length**2-second_length**2+distance**2)/(2*distance)
    height2 = first_length**2-along**2
    if height2 < -1e-11:
        raise ValueError("Four-bar could not close")
    ray = delta/distance
    return center1 + along*ray + side*sqrt(max(0,height2))*np.array((-ray[1],ray[0]))


def angle_of_segment(a,b,ref_a,ref_b):
    base,new = ref_b-ref_a,b-a
    return atan2(cross2(base,new),base.dot(new))


def motion_of_link(rest,moved,first,second):
    return (
        moved[first],
        angle_of_segment(moved[first],moved[second],rest[first],rest[second]),
    )


def closure(alpha,beta):
    p = PINS
    q = {name:p[name] for name in ("O","U")}
    for name in ("A","B","RB"):
        q[name] = p["O"]+turn(p[name]-p["O"],alpha)
    for a,u,o in (("A","AU","AX"),("B","BU","BX")):
        q[u] = intersection(q["U"],q[a],p["U"],p[a],p[u])
        triangle = angle_of_segment(q[a],q[u],p[a],p[u])
        q[o] = q[a]+turn(p[o]-p[a],triangle)
    q["LB"] = q["A"]+turn(p["LB"]-p["A"],alpha+beta)
    q["LT"] = intersection(q["AX"],q["LB"],p["AX"],p["LB"],p["LT"])
    q["RT"] = intersection(q["BX"],q["RB"],p["BX"],p["RB"],p["RT"])
    links = {"La":(q["O"],alpha),"Lb":(q["O"],0.),"Lh":(q["A"],alpha+beta)}
    for group, first, second in (
        ("Lc","U","AU"),("Ld","U","BU"),("Li","A","AU"),("Le","B","BU"),
        ("Lj","AX","LT"),("Lf","BX","RT"),("Lk","LB","LT"),("Lg","RB","RT"),
    ):
        links[group] = motion_of_link(p,q,first,second)
    return links,q


def wheel_centers(links):
    centers = {}
    for name,(x,y,z,radius) in WHEELS_MM.items():
        group = WHEEL_GROUPS[name]
        origin,angle = links[group]
        base = PINS[GROUP_PIVOTS[group]]
        centers[name] = origin+turn(np.array((x,z))*.001-base,angle)
    return centers


def road_height(x):
    x = np.asarray(x)
    result = np.zeros_like(x,dtype=float)
    for center,width,height in (BUMP,DIP):
        position = np.clip((x-center)/width,-1.,1.)
        result += height*.5*(1.+np.cos(position*np.pi))
    return result


def position_for_frame(frame):
    phase = np.clip((frame-DRIVE_START)/(FRAMES-DRIVE_START),0.,1.)
    ramp = .055
    distance = np.where(phase<ramp, phase**2/(2*ramp),
                        np.where(phase>1-ramp, 1-ramp-(1-phase)**2/(2*ramp),phase-ramp*.5))
    return TRAVEL_START + (TRAVEL_END-TRAVEL_START)*distance/(1-ramp)


def yaw_demo(frame):
    angle_left = np.interp(frame,(1,10,23,32,43,FRAMES),(0,-19,23,14,0,0))
    angle_right = np.interp(frame,(1,10,23,32,43,FRAMES),(0,-14,18,11,0,0))
    return float(angle_left),float(angle_right)
