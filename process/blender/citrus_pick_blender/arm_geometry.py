"""Joint axes and reference pose measured from the submitted STEP geometry."""

from math import cos, radians, sin

import numpy as np


def cad_point(x, y, z):
    return np.array((z * .001 - .190, x * .001 - .0525, y * .001 + .1782))


def unit(vector):
    vector = np.asarray(vector, dtype=float)
    return vector / np.linalg.norm(vector)


JOINT_CENTERS = (
    cad_point(52.5, 121.52, 52.34),
    cad_point(98.7, 185.52, 53.01),
    cad_point(94, 378.88, 338.61),
    cad_point(47.05, 472.64, 6.80),
    cad_point(45.58, 471.36, -5.13),
)
JOINT_AXES = tuple(unit(axis) for axis in (
    (.01033, 0., 1.),
    (0., 1., 0.),
    (0., 1., 0.),
    (-.086, .943, -.322),
    (.987, .126, .105),
))
PICK_CENTER = cad_point(4, 454.5, -107.2)
TOOL_OUT = -JOINT_AXES[-1]
RAIL_DIRECTION = unit((-8.9, -20.2, 107.7))


def rotate(axis, degrees):
    x, y, z = axis
    angle = radians(degrees)
    c, s = cos(angle), sin(angle)
    k = 1 - c
    return np.array((
        (c + x*x*k, x*y*k - z*s, x*z*k + y*s),
        (y*x*k + z*s, c + y*y*k, y*z*k - x*s),
        (z*x*k - y*s, z*y*k + x*s, c + z*z*k),
    ))


def pose_chain(angles):
    rotation = np.eye(3)
    translation = np.zeros(3)
    frames = []
    for axis, center, angle in zip(JOINT_AXES, JOINT_CENTERS, angles):
        relative = rotate(axis, angle)
        translation += rotation @ (center - relative @ center)
        rotation = rotation @ relative
        frames.append((rotation, translation.copy()))
    return frames


def tool_pose(angles):
    rotation, translation = pose_chain(angles)[-1]
    return rotation @ PICK_CENTER + translation, rotation @ TOOL_OUT, rotation @ RAIL_DIRECTION
