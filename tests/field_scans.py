"""Generate independent deskewed or raw MID360 scans from the RC field."""
import argparse
import csv
from pathlib import Path
import struct
import mujoco
import numpy as np


from field_route import LAP, moving_pose, route, survey


def raw_run(model, data, beams, name, rng, phase, height, dest, body_to_sensor, roll,
            bidirectional, external_rng):
    # Render in world coordinates but emit both sensors in their tilted axes.
    # The Euclidean origin is the shared IMU and laser centre.
    n = 1000  # 5 ms per group at 200 kHz
    dist, ids = np.empty(n), np.empty(n, np.int32)
    xyz, offsets, imu, external_imu, truth, sizes = [], [], [], [], [], []
    frames = int((2*LAP+11 if bidirectional else LAP+3)*10)
    normals = np.empty((n, 3))
    flat = []
    for i in range(frames*20):
        t = i/200.
        p = moving_pose(name, t, bidirectional)
        prev, nxt = moving_pose(name, t-.005, bidirectional), moving_pose(name, t+.005, bidirectional)
        ax, ay = ((prev+nxt-2*p)/.005**2)[:2]
        c, s = np.cos(p[2]), np.sin(p[2])
        accel = np.array([c*ax+s*ay, -s*ax+c*ay, 9.80665])
        gyro = np.array([0., 0., (nxt[2]-prev[2])/.01])
        # Independent noise at a shared sensor origin. G365 axes follow the chassis.
        external_imu.append(np.r_[gyro + external_rng.normal(0, .002, 3),
                                  accel + external_rng.normal(0, .02, 3)])
        imu.append(np.r_[body_to_sensor @ (gyro + rng.normal(0, .002, 3)),
                         body_to_sensor @ (accel + rng.normal(0, .02, 3))])
        truth.append(p)
        x, y, yaw = moving_pose(name, t+.0025, bidirectional)
        local = beams[(phase + i*n + np.arange(n)) % len(beams)]
        c, s = np.cos(yaw), np.sin(yaw)
        world = local @ np.array([[c,s,0],[-s,c,0],[0,0,1.]])
        mujoco.mj_multiRay(model, data, np.array([x,y,height]), world.ravel(), None,
                           True, -1, ids, dist, normals.ravel(), n, 70.)
        ok = (dist >= .5) & (dist <= 13.) & (rng.random(n) >= .1)
        xyz.append((local[ok] @ body_to_sensor.T) * (dist[ok]+rng.normal(0,.02,ok.sum()))[:,None])
        offsets.append((np.flatnonzero(ok) + (i%20)*n) * 5000)
        sizes.append(ok.sum())
        flat.append(np.count_nonzero(np.abs(normals[ok, 2]) > .995))
    if np.max(np.linalg.norm(np.array(imu)[:, :3], axis=1)) > 2.:
        raise ValueError('unexpected gyro spike')
    np.savez(dest/(name+'_raw.npz'), xyz=np.vstack(xyz).astype('f4'), offsets=np.concatenate(offsets),
             imu=imu, external_imu=external_imu, height=height,
             flat=np.array(flat).reshape(-1,20).sum(1),
             counts=np.array(sizes).reshape(-1,20).sum(1), roll=roll)
    np.savetxt(dest/(name+'_truth.csv'), truth, delimiter=',', header='x,y,yaw')
    print(name, 'raw scans ready', sum(sizes)//frames, 'points/frame, horizontal returns %.1f%%' % (100*sum(flat)/sum(sizes)), flush=True)


def generate(root, dest, height, frames, seed, roll, raw, bidirectional, raw_map):
    dest.mkdir(parents=True, exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(root/'rc2027_field/field_with_objects.xml'))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    pattern = root/'catkin_ws/src/livox_laser_simulation/scan_mode/mid360.csv'
    az, zen = np.deg2rad(np.loadtxt(pattern, delimiter=',', skiprows=1, usecols=(1, 2))).T
    beams = np.column_stack((np.sin(zen)*np.cos(az), np.sin(zen)*np.sin(az), np.cos(zen)))
    # Transform the scanner rays into a level body frame, using the xacro's 90 deg yaw.
    cr, sr = np.cos(np.deg2rad(roll)), np.sin(np.deg2rad(roll))
    body_to_sensor = np.array([[0,1,0],[-cr,0,sr],[sr,0,cr]])
    beams = beams @ body_to_sensor
    print('rays', len(az), 'elevation', np.rad2deg(np.pi/2-zen).min(), np.rad2deg(np.pi/2-zen).max(), flush=True)
    count = 20000
    distances = np.empty(count)
    ids = np.empty(count, dtype=np.int32)
    for k, name in enumerate(('north','south','east','west','mapping')):
        rng = np.random.default_rng(seed+k)
        x0,y0,a0 = route(name, 0.)
        c0,s0 = np.cos(a0),np.sin(a0)
        phase = rng.integers(len(az))
        if raw or raw_map:
            if (name == 'mapping' and raw_map) or (name != 'mapping' and raw):
                raw_run(model, data, beams, name, rng, phase, height, dest, body_to_sensor,
                        roll, bidirectional and name == 'mapping',
                        np.random.default_rng(seed + k + 1_000_003))
            continue
        sizes = []
        with (dest/(name+'.bin')).open('wb') as f, (dest/(name+'.csv')).open('w') as truth:
            writer = csv.writer(truth)
            writer.writerow(['frame','x','y','z','yaw'])
            mapping_frames = 901 if bidirectional else 431
            for i in range(mapping_frames if name == 'mapping' else frames):
                t = i*.1
                x,y,yaw = survey(t, bidirectional) if name == 'mapping' else route(name, t)
                writer.writerow([i,x,y,height,yaw])
                local = beams[(phase + i*count + np.arange(count)) % len(beams)]
                c,s = np.cos(yaw),np.sin(yaw)
                world = local @ np.array([[c,s,0],[-s,c,0],[0,0,1.]])
                mujoco.mj_multiRay(model,data,np.array([x,y,height]),world.ravel(),None,True,-1,
                                   ids,distances,None,count,70.)
                ok = (distances >= .5) & (distances <= 13.) & (rng.random(count) >= .1)
                cloud = local[ok] * (distances[ok]+rng.normal(0,.02,ok.sum()))[:,None]
                # Separate odometry frame with unknown global origin and heading, plus accumulated drift.
                dx,dy = x-x0,y-y0
                u = c0*dx + s0*dy + .006*t
                v = -s0*dx + c0*dy - .003*t
                if name == 'mapping':
                    # Survey run in the field frame, with odometry drift (1 mm/s and .01 deg/s).
                    odom = x+.001*t, y-.0005*t, yaw+np.deg2rad(.01)*t
                else:
                    odom = u, v, yaw-a0+.003*t
                f.write(struct.pack('<I3d', len(cloud),*odom))
                f.write(cloud.astype('<f4').tobytes())
                sizes.append(len(cloud))
        print(name, 'points per frame', min(sizes), int(np.mean(sizes)), max(sizes),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path.home()/'lidar_and_robot')
    parser.add_argument('--out', type=Path, default=Path('build/field'))
    parser.add_argument('--height', type=float, default=1.025, help='laser centre z in field coordinates (m)')
    parser.add_argument('--roll', type=float, default=45., help='scanner roll in degrees')
    parser.add_argument('--frames', type=int, default=431, choices=range(19,432), metavar='19..431')
    parser.add_argument('--seed', type=int, default=2027)
    parser.add_argument('--raw', action='store_true', help='generate raw scans and IMU for ROS 2 replay')
    parser.add_argument('--raw-map', action='store_true', help='generate a raw mapping lap for ROS 2')
    parser.add_argument('--bidirectional', action='store_true', help='repeat the mapping circuit in reverse')
    a = parser.parse_args()
    generate(a.root, a.out, a.height, a.frames, a.seed, a.roll, a.raw, a.bidirectional, a.raw_map)
