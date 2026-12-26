"""Replay simulated MID360 messages through the actual FAST-LIO2 and GTSAM ROS 2 nodes."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
import rclpy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[1]
T0 = 10_000_000_000


def pose(msg):
    s, p = msg.header.stamp, msg.pose.pose
    q = p.orientation
    yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y**2+q.z**2))
    return (s.sec+(s.nanosec-T0)/1e9, p.position.x, p.position.y, yaw, p.position.z)


def stamp(ns):
    return rclpy.time.Time(nanoseconds=int(ns)).to_msg()


def trial(folder, name, domain, point_filter, ros_map, window_ms=None, stable_map=False):
    with np.load(folder/(name+'_raw.npz')) as f:
        xyz, offsets, imu, counts = (f[k] for k in ('xyz','offsets','imu','counts'))
        roll = float(f['roll'])
        external_imu = f['external_imu']
        height = float(f['height'])
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_LOG_DIR'] = str(folder/'ros_log')
    rclpy.init()
    node = rclpy.create_node('rc_field_replay')
    mapping = name == 'mapping'
    path = folder / ('ros_reference.map' if ros_map else 'reference.map')
    stable = folder / 'survey.stable.map'
    if stable_map and mapping == stable.exists():
        raise RuntimeError(f'Expected {stable} to be {"absent for a new survey" if mapping else "present for reuse"}')
    if mapping:
        save = node.create_client(Trigger, '/lixvo/save')
        map_arg = 'save_path:=' + str(path)
    else:
        map_arg = 'stable_map_path:=' + str(stable) if stable_map else 'load_map:=' + str(path)
    local, opt, glob = [], [], []
    node.create_subscription(Odometry, '/lixvo/odom', lambda m: local.append(pose(m)), 100)
    node.create_subscription(Odometry, '/lixvo/local_opt', lambda m: opt.append(pose(m)), 100)
    node.create_subscription(Odometry, '/lixvo/global', lambda m: glob.append(pose(m)), 100)
    pub = node.create_publisher(CustomMsg, '/livox/lidar', 10)
    inertial = node.create_publisher(Imu, '/livox/imu', 100)
    external = node.create_publisher(Imu, '/mg365/imu', 100)

    def spin(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.002)

    procs = []
    with (folder/(name+'_ros.log')).open('w') as log:
        try:
            for cmd in ([ROOT/'build/lixvo_node', '--ros-args', '--params-file', ROOT/'config/indoor.yaml',
                         '-p', map_arg,
                         '-p', 'use_external_imu:=true', '-p', 'use_wheels:=false',
                         '-p', 'global_odom_source:=local_opt',
                         *(['-p', f'stable_map_path:={stable}'] if mapping and stable_map else []),
                         *(['-p', f'window_ms:={window_ms}'] if window_ms else []),
                         '-p', f'lio_mount_rpy_deg:=[{roll},0.0,90.0]'],
                        [ROOT/'build/frontend/install/fast_lio/lib/fast_lio/fastlio_mapping', '--ros-args',
                         '--params-file', ROOT/'config/mid360_indoor.yaml', '-p', 'mapping.extrinsic_est_en:=false',
                         '-p', 'mapping.extrinsic_T:=[0.0,0.0,0.0]',
                         *(['-p', f'point_filter_num:={point_filter}'] if point_filter else [])]):
                procs.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=folder))
            for _ in range(160):
                if (pub.get_subscription_count() and inertial.get_subscription_count()
                        and external.get_subscription_count() and node.count_publishers('/lixvo/odom')):
                    break
                spin(.04)
            else:
                raise RuntimeError('ROS nodes not ready, see '+str(log.name))
            spin(.3)
            pos = 0
            for i, count in enumerate(counts):
                now = T0 + i*100_000_000
                frame_start = time.monotonic()
                points = [CustomPoint(x=float(x),y=float(y),z=float(z),offset_time=int(o),
                                      line=int(o//5000%4),tag=16)
                          for (x,y,z),o in zip(xyz[pos:pos+count],offsets[pos:pos+count])]
                pos += count
                msg = CustomMsg(timebase=now, points=points, point_num=len(points))
                msg.header.stamp, msg.header.frame_id = stamp(now), 'livox_frame'
                pub.publish(msg)
                for j, values in enumerate(imu[i*20:i*20+20]):
                    m = Imu()
                    m.header.stamp = stamp(now+j*5_000_000)
                    g, a = m.angular_velocity, m.linear_acceleration
                    g.x,g.y,g.z,a.x,a.y,a.z = map(float, values)
                    inertial.publish(m)
                    ext = Imu()
                    ext.header.stamp, ext.header.frame_id = m.header.stamp, 'mg365'
                    g, a = ext.angular_velocity, ext.linear_acceleration
                    g.x,g.y,g.z,a.x,a.y,a.z = map(float, external_imu[i*20+j])
                    external.publish(ext)
                    if j%5 == 4:
                        spin(.008)
                spin(max(0., .10 - (time.monotonic() - frame_start)))
                if any(proc.poll() is not None for proc in procs):
                    raise RuntimeError(f'ROS process exited, see {log.name}')
            deadline = time.monotonic() + 8.
            while time.monotonic() < deadline:
                spin(.1)
                if local and opt and local[-1][0] >= len(counts)*.1-.11 and opt[-1][0] >= len(counts)*.1-.11:
                    break
            spin(.5)
            if any(proc.poll() is not None for proc in procs) or not local or not opt:
                raise RuntimeError(f'{len(local)} local and {len(opt)} local_opt outputs, see {log.name}')
            if mapping:
                version = path.stat().st_mtime_ns if path.exists() else None
                if not save.wait_for_service(timeout_sec=3):
                    raise RuntimeError('no map service')
                future = save.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                if not future.done() or not future.result().success:
                    raise RuntimeError('map request failed')
                for _ in range(200):
                    if path.exists() and path.stat().st_mtime_ns != version:
                        break
                    spin(.05)
                else:
                    raise RuntimeError('map save timed out')
        finally:
            for proc in procs:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
            for proc in procs:
                proc.wait(timeout=15)
            node.destroy_node()
            rclpy.shutdown()
    # Ground truth is read only after the nodes have shut down.
    gt = np.loadtxt(folder/(name+'_truth.csv'),delimiter=',')
    x0,y0,yaw0 = gt[0]
    c,s = np.cos(yaw0),np.sin(yaw0)
    for kind, values in [('local',local),('local_opt',opt),('global',glob)]:
        output = np.array(values).reshape(-1,5)
        ref = np.array([np.interp(output[:,0]*200,np.arange(len(gt)),a) for a in gt.T]).T
        if kind in ('local', 'local_opt'):
            ref[:,:2] = (ref[:,:2]-[x0,y0]) @ np.array([[c,-s],[s,c]])
            ref[:,2] -= yaw0
        elif ros_map:
            # The ROS map starts at the survey sensor origin. Transform estimates
            # for scoring with that one fixed pose, never fit the query trajectory.
            x, y, a = np.loadtxt(folder/'mapping_truth.csv', delimiter=',', max_rows=1, skiprows=1)
            output[:,1:3] = output[:,1:3] @ np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]]) + [x,y]
            output[:,3] += a
            output[:,4] += height
        diff = output[:,1:4]-ref
        err = np.linalg.norm(diff[:,:2],axis=1)
        ang = np.rad2deg(np.angle(np.exp(1j*diff[:,2])))
        gt_z = 0. if kind in ('local', 'local_opt') else height
        np.savetxt(folder/(name+'_'+kind+'.csv'),
                   np.column_stack((output[:,:4],ref,err,ang,output[:,4],
                                    np.full(len(output),gt_z),output[:,4]-gt_z)),delimiter=',',
                   header='seconds,x,y,yaw,gt_x,gt_y,gt_yaw,xy_error_m,yaw_error_deg,z,gt_z,z_error_m')
        if len(output):
            print(name,kind,len(output),'first %.2fs, xy RMSE %.3fm, max %.3fm, yaw RMSE %.2fdeg' %
                  (output[0,0],np.sqrt(np.mean(err**2)),err.max(),np.sqrt(np.mean(ang**2))), flush=True)
        else:
            print(name,kind,'no output',flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--domain',type=int,default=105)
    parser.add_argument('--point-filter', type=int, choices=range(1, 11),
                        help='override FAST-LIO point_filter_num for a decimation comparison')
    parser.add_argument('--build-map', action='store_true', help='map a raw lap with FAST-LIO2 before queries')
    parser.add_argument('--map-only', action='store_true', help='save the survey without running ring queries')
    parser.add_argument('--ros-map', action='store_true', help='reuse a previous --build-map result')
    parser.add_argument('--stable-map', action='store_true', help='test automatic survey validation and reuse')
    parser.add_argument('--window-ms', type=int, choices=(600, 900, 1200), help='integration window for a new ROS map')
    args = parser.parse_args()
    if args.window_ms and not (args.build_map or args.map_only):
        parser.error('a saved map already fixes the integration window, use --build-map')
    if args.build_map or args.map_only:
        trial(args.directory.resolve(), 'mapping', args.domain+4, args.point_filter, True, args.window_ms,
              args.stable_map)
        if args.stable_map and not (args.directory/'survey.stable.map').is_file():
            raise RuntimeError('Survey did not pass the stability checks')
    if args.map_only:
        raise SystemExit(0)
    for k,side in enumerate(['north','south','east','west']):
        trial(args.directory.resolve(), side, args.domain+k, args.point_filter,
              args.build_map or args.ros_map or args.stable_map, stable_map=args.stable_map)
