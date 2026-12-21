"""Exercise the actual 200 Hz drive model without ROS or the ray caster."""
from math import hypot, pi

import numpy as np

from robot import DT, Robot, sensor


def drive(robot, forward, turn, steps):
    points = [sensor(robot.base)[0]]
    limited = False
    for _ in range(steps):
        x, y, yaw = robot.base
        v, w = robot.v, robot.w
        points.append(robot.step((forward, turn, False))[0])
        limited |= robot.blocked
        nx, ny, heading = robot.base
        assert robot.free(*robot.base)
        assert abs(robot.v - v) <= DT*robot.braking + 1e-10
        assert abs(robot.w - w) <= DT*8 + 1e-10
        # On flat terrain, encoder speed must describe actual motion even at contact.
        assert abs(hypot(nx-x, ny-y) - abs(v+robot.v)*DT/2) < 1e-10
        assert abs(heading-yaw - (w+robot.w)*DT/2) < 1e-10
    accel = np.linalg.norm(np.diff(points, 2, axis=0), axis=1)/DT**2
    assert accel.max() < 15., accel.max()
    return limited


def check_stop(base, sign):
    robot = Robot('east', [], manual=True)
    robot.base = base
    assert drive(robot, sign*3., 0., 480)
    assert robot.v == robot.w == 0.
    assert robot.distance > 1.5
    stopped = robot.base
    drive(robot, 0., 2., 180)
    assert robot.base[2] - stopped[2] > 1.
    assert robot.base[:2] == stopped[:2]


if __name__ == '__main__':
    check_stop((4.04, 4.9, -pi/2), 1)    # Ground beside the ramp entrance.
    check_stop((2.30, -2.4, pi/2), 1)    # Upper platform.
    check_stop((4.79, 0., pi/2), -1)     # Reverse toward the fence.
    robot = Robot('east', [], manual=True)
    drive(robot, 3., 0., 390)
    assert drive(robot, 3., -2., 150)    # Change heading under heavy braking.
    drive(robot, -3., 0., 160)
    assert robot.v < -1.
