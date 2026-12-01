"""The terrain and timing shared by the orchard scene and both vehicle rigs."""

from math import sin, cos

import numpy as np


FPS = 20
DRIVE_END = 270
PICK_OFFSET = 274
EXTEND_AFTER = 237
EXTEND_BY = 55
PICK_LAST = 400
LAST = PICK_OFFSET + PICK_LAST + EXTEND_BY
CART_DOCK_X = .452
PICKER_START_X = 2.54
CART_START_X = 3.36
CART_EXIT_X = 1.36
BUMP = (1.655,.225,.045)
DIP = (1.060,.225,-.033)


def pick_frame(frame):
    return frame + PICK_OFFSET + (EXTEND_BY if frame > EXTEND_AFTER else 0)


def eased_travel(frame, first, last, start, end, ramp=.10):
    t = float(np.clip((frame-first)/(last-first),0.,1.))
    if t<ramp:
        d = t*t/(2*ramp)
    elif t>1-ramp:
        d = 1-ramp-(1-t)**2/(2*ramp)
    else:
        d = t-ramp*.5
    return start+(end-start)*d/(1-ramp)


def profile(x):
    x = np.asarray(x)
    height = np.zeros_like(x,dtype=float)
    for center,width,depth in (BUMP,DIP):
        offset = np.clip((x-center)/width,-1.,1.)
        height += depth*.5*(1.+np.cos(offset*np.pi))
    return height


def terrain_surface(x,y,base):
    """The wheel tracks share the longitudinal profile. Banks blend outward."""
    x,y = np.asarray(x), np.asarray(y)
    blend = np.clip((np.abs(y)-.38)/.31,0.,1.)
    blend = blend**2*(3.-2.*blend)
    verge = .021 + .019*np.sin(x*2.37+y*3.51)+.012*np.sin(x*4.83-y*2.7)
    return base + profile(x)*(1-.77*blend) + verge*blend
