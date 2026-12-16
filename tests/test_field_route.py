"""Validate the ring trajectories independently of the ray caster and ROS."""
import numpy as np
from field_route import LAP, OFFSET, RUNS, moving_pose


def check(name, both=False):
    times = np.arange(0., 2*LAP+11 if both else LAP+3, .005)
    poses = np.array([moving_pose(name, t, both) for t in times])
    angles = poses[:, 2]
    assert abs(np.diff(angles)).max() < .01, 'yaw discontinuity'
    base = poses[:, :2] - OFFSET*np.column_stack((np.cos(angles), np.sin(angles)))
    delta = np.diff(base, axis=0)
    moving = np.linalg.norm(delta, axis=1) > 1e-6
    direction = np.arctan2(delta[:, 1], delta[:, 0])
    error = np.angle(np.exp(1j*(direction-(angles[1:]+angles[:-1])/2)))
    assert np.max(np.abs(error[moving])) < .0001, 'chassis heading differs from path tangent'
    # Conservative 2D bounds for the 0.4 m chassis, using the field XML in metres.
    x, y = np.abs(base[:, 0]), base[:, 1]
    radius = .2*(np.abs(np.cos(angles)) + np.abs(np.sin(angles)))
    assert np.all(np.maximum(x, np.abs(y))+radius < 5.50), 'fence'
    assert np.all((x-radius > 3.) | (np.abs(y)-radius > 3.)), 'raised area'
    assert np.all((x-radius > 4.) | (np.abs(y)-radius > 2.71)), 'stairs or ramp'
    assert np.all((x-radius > .57) | (y+radius < -4.816) | (y-radius > -3.68)), 'south blocks'
    assert np.all((x-radius > .135) | (y+radius < 4.115)), 'north pillar'
    assert np.linalg.norm(base[0]-base[-1]) < 1e-8
    assert abs(angles[-1]-angles[0] - (np.pi if both else RUNS[name][1]*2*np.pi)) < 1e-8
    print(name, 'both' if both else '', round(np.linalg.norm(delta, axis=1).sum(), 2),
          'm, max heading mismatch %.5f deg' % np.rad2deg(np.abs(error[moving]).max()))


if __name__ == '__main__':
    for route_name in RUNS:
        check(route_name)
    check('mapping', True)
