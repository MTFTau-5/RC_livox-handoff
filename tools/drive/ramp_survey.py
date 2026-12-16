"""Record a continuous ground, ramp and L1 survey for tests/field_ros.py."""
import argparse
from math import pi
from pathlib import Path
import numpy as np
from robot import Field, sensor


def survey():
    # Each command starts and ends at rest. With symmetric acceleration limits,
    # the integrated travel (or turn) equals target speed times driven duration.
    def leg(distance, turn=False):
        frames = int(np.ceil(abs(distance)*10/(.88 if turn else .72)))
        speed = distance*10/frames
        yield from [(0., speed, False) if turn else (speed, 0., False)]*frames
        yield from [(0., 0., False)]*6

    yield from [(0., 0., False)]*20
    # Same initial sensor origin and axes as the ring map. Approach blue from the east.
    for length in (4.55, 9.20, 1.05):
        yield from leg(length)
        yield from leg(pi/2, True)
    for side in (1, -1):
        # Approach from the north, climb to the landing, pass south of L2,
        # cross to the opposite landing and descend facing forward.
        yield from leg(5.50)
        for angle, length in ((-1, 1.25), (1, 1.), (-1, 4.50),
                              (-1, 1.), (1, 1.25), (-1, 5.50)):
            yield from leg(side*angle*pi/2, True)
            yield from leg(length)
        if side == 1:
            yield from leg(pi, True)
    yield from [(0., 0., False)]*10


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path.home()/'lidar_and_robot')
    parser.add_argument('--out', type=Path, default=Path('build/field/ramps45'))
    args = parser.parse_args()
    field = Field(args.root, 'blue')
    field.robot.base = (0., -5.10, 0.)
    field.previous = field.current = sensor(field.robot.base)
    field.rng = np.random.default_rng(2317)
    field.phase = field.rng.integers(len(field.beams))
    xyz, offsets, imu, truth, counts = [], [], [], [], []
    for command in survey():
        samples, hits = field.sweep(command)
        if field.robot.blocked:
            raise RuntimeError(f'Blocked at {field.robot.base}')
        xyz.append(hits[:, :3])
        offsets.append(hits[:, 3].astype(np.int64)*5000)
        imu.append(samples[:, :6])
        truth.append(samples[:, [6,7,9]])
        counts.append(len(hits))
    args.out.mkdir(parents=True, exist_ok=True)
    np.savez(args.out/'mapping_raw.npz', xyz=np.vstack(xyz), offsets=np.concatenate(offsets),
             imu=np.vstack(imu), counts=counts, roll=45.)
    np.savetxt(args.out/'mapping_truth.csv', np.vstack(truth), delimiter=',', header='x,y,yaw')
    print(len(counts), 'scans', field.robot.distance, 'm')


if __name__ == '__main__':
    main()
