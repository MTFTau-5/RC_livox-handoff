"""Motion of the 0.4 m square chassis on the open ring around the raised field."""
from functools import lru_cache
import numpy as np

LAP = 43.0
OFFSET = .15
# Initial side, travel direction, half width, south and north limits, corner radius.
RUNS = {
    'mapping': (0, 1, 4.60, -5.10, 3.72, 1.05),
    'north':   (2, 1, 4.48, -5.15, 3.60, 1.18),
    'south':   (0, -1, 4.74, -5.16, 3.80, 1.28),
    'east':    (1, 1, 4.79, -5.06, 3.66, 1.36),
    'west':    (3, -1, 4.42, -5.07, 3.77, 1.00),
}


@lru_cache(None)
def layout(name):
    side, direction, width, bottom, top, r = RUNS[name]
    a, b = width-r, (top-bottom)/2-r
    starts = [(-a, bottom), (width, bottom+r), (a, top), (-width, top-r)]
    lengths = [2*a, 2*b, 2*a, 2*b]
    bend = np.pi*r/2
    phase = sum(lengths[:side]) + side*bend + lengths[side]/2
    return starts, lengths, bend, sum(lengths)+4*bend, phase, direction


# Quintic Bezier with straight tangents and zero curvature at both ends.
# Coordinates in the incoming forward and left axes, scaled by corner radius.
k = np.pi/10
CONTROL = np.array([[0, 0], [k, 0], [2*k, 0], [1, 1-2*k], [1, 1-k], [1, 1]])
DERIV = 5*np.diff(CONTROL, axis=0)


def chassis(name, t):
    starts, lengths, bend, perimeter, phase, direction = layout(name)
    turns, d = divmod(phase + direction*t*perimeter/LAP, perimeter)
    for i, ((x,y), length) in enumerate(zip(starts, lengths)):
        if d < length + bend or i == 3:
            along, left, turn = d, 0., 0.
            if d > length:
                u = (d-length)/bend
                v = 1-u
                basis = np.array([v**5, 5*u*v**4, 10*u**2*v**3, 10*u**3*v**2, 5*u**4*v, u**5])
                tangent = np.array([v**4, 4*u*v**3, 6*u**2*v**2, 4*u**3*v, u**4]) @ DERIV
                dx, left = (basis @ CONTROL) * (2*bend/np.pi)
                along, turn = length+dx, np.arctan2(tangent[1], tangent[0])
            angle = i*np.pi/2
            c, s = np.cos(angle), np.sin(angle)
            yaw = turns*2*np.pi + angle + turn + (np.pi if direction < 0 else 0.)
            return x+c*along-s*left, y+s*along+c*left, yaw
        d -= length + bend


def sensor(pose):
    x, y, yaw = pose
    return x+OFFSET*np.cos(yaw), y+OFFSET*np.sin(yaw), yaw


def route(name, t):
    return sensor(chassis(name, t))


def moving_pose(name, t, bidirectional=False):
    if bidirectional and t >= LAP+3:
        # Stop before a smooth 180 degree turn. Include IMU lever-arm motion.
        u = min(1., (t-LAP-3)/5.)
        if u < 1:
            x, y, yaw = chassis(name, LAP)
            return np.array(sensor((x, y, yaw+np.pi*u**3*(10-15*u+6*u*u))))
        # Time reversal reverses translation. Point the chassis forward again.
        x, y, yaw = moving_pose(name, 2*LAP+11-t)
        return np.array([x-2*OFFSET*np.cos(yaw), y-2*OFFSET*np.sin(yaw), yaw+np.pi])
    # Stationary for 1 s, ramp up for 1 s, then decelerate to rest after one lap.
    u = max(t-1., 0.)
    if u < 1:
        progress = u**3-.5*u**4
    elif u < LAP:
        progress = u-.5
    else:
        v = max(0., LAP+1-u)
        progress = LAP-v**3+.5*v**4
    return np.array(route(name, progress))


def survey(t, bidirectional):
    if not bidirectional or t < LAP:
        return route('mapping', t)
    # Rotate the chassis at rest, then travel forward in the opposite direction.
    x, y, yaw = chassis('mapping', max(0., 2*LAP+4-t) if t >= LAP+4 else LAP)
    return sensor((x, y, yaw + np.pi*min(1., (t-LAP)/4)))
