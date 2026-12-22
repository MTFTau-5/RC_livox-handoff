"""Coordinate conventions for prior maps in the field simulator."""
from math import cos, radians, remainder, sin
import re

from robot import STARTS, sensor

# Operator-selected zones in the original ring/ramps survey frame (m, m, deg).
# Only these coarse estimates enter the localization prior.
ZONES = {'east': (4.5, 5.2, 90.), 'north': (-.4, 8.6, 180.),
         'west': (-4.7, 5.2, 90.), 'south': (-.4, 0., 180.),
         'red': (-3.75, 9.1, -90.), 'blue': (3.45, 9.1, -90.)}


def recording_start(path):
    match = re.fullmatch(r'run_\d+_(\w+)(?:\.stable)?\.map', path.name)
    if match and match[1] in STARTS:
        return match[1]
    raise ValueError('Unknown map origin. Specify the recording zone with --map-start.')


def odometry_prior(start, recorded):
    x, y, yaw = ZONES[start]
    if recorded is None:
        return [x, y, yaw]
    ox, oy, heading = ZONES[recorded]
    c, s = cos(radians(heading)), sin(radians(heading))
    dx, dy = x-ox, y-oy
    return [round(c*dx+s*dy, 6), round(-s*dx+c*dy, 6), remainder(yaw-heading, 360.)]


def display_origin(recorded):
    """Field pose of map zero for visualization and scoring only."""
    if recorded is None:
        return .15, -5.10, 1.025, 0.
    base = STARTS[recorded]
    return *sensor(base)[0], base[2]
