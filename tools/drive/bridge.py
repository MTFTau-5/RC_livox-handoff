"""System Python ROS 2 bridge. The simulator sends one binary sweep at a time via stdin."""
import csv
from collections import deque
from math import asin, atan2, cos, degrees, hypot, sin
import os
from pathlib import Path
import select
import struct
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points_numpy
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

COLORS = ((.10, .94, .72), (.29, .64, 1.), (1., .52, .14), (.92, .25, .95))


def read_exact(size):
    """Read from the OS pipe without Python buffering past the requested frame."""
    chunks = []
    remaining = size
    while remaining:
        chunk = os.read(0, remaining)
        if not chunk:
            if remaining == size:
                return b''
            raise EOFError('incomplete simulator sweep on stdin')
        chunks.append(chunk)
        remaining -= len(chunk)
    return b''.join(chunks)


def stamp(t):
    return rclpy.time.Time(nanoseconds=int(t)).to_msg()


def publish_paths(pub, paths, now):
    markers = []
    for i, path in enumerate(paths):
        for typ in (Marker.LINE_STRIP, Marker.ARROW):
            m = Marker()
            m.header = Header(frame_id='field', stamp=stamp(now))
            m.ns = ['truth', 'odometry', 'global', 'local_optimization'][i]
            m.id, m.type = typ, typ
            m.color.r, m.color.g, m.color.b = COLORS[i]
            m.color.a = 1.
            m.pose.orientation.w = 1.
            if not path:
                m.action = Marker.DELETE
            elif typ == Marker.LINE_STRIP:
                m.scale.x = [.085, .036, .052, .044][i]
                m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z, *_ in path]
                if len(m.points) < 2:
                    m.action = Marker.DELETE
            else:
                x, y, z, a, nose, _ = path[-1]
                m.pose.position = Point(x=float(x), y=float(y), z=float(z))
                q = m.pose.orientation
                q.x, q.y = sin(a/2)*sin(nose/2), -cos(a/2)*sin(nose/2)
                q.z, q.w = sin(a/2)*cos(nose/2), cos(a/2)*cos(nose/2)
                m.scale.x, m.scale.y, m.scale.z = [
                    (.85, .19, .30), (.59, .075, .15), (.74, .12, .22), (.68, .11, .20)
                ][i]
            markers.append(m)
    pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init(args=[])
    node = rclpy.create_node('field_keyboard_bridge')
    lidar = node.create_publisher(CustomMsg, '/livox/lidar', 10)
    imu = node.create_publisher(Imu, '/livox/imu', 100)
    fusion = sys.argv[3]
    external = node.create_publisher(Imu, '/mg365/imu', 100) if fusion != 'lio' else None
    wheels = node.create_publisher(JointState, '/wheel_states', 32) if fusion == 'wheels' else None
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    reference = node.create_publisher(PointCloud2, '/drive/reference', retained)
    cloud = node.create_publisher(PointCloud2, '/drive/hits', retained)
    traces = node.create_publisher(MarkerArray, '/drive/traces', retained)
    online = sys.argv[1] == '--online'
    map_origin = np.asarray(sys.argv[4:8], dtype=float)
    paths = [deque(maxlen=1800) for _ in range(4)]
    truth = deque(maxlen=2000)
    first = None

    def display_map(msg):
        if first is None:
            return
        # In online mode map and odom start in the same axes. This transform
        # is for the field display only, never sent back to the SLAM node.
        a = first[3]
        rot = np.array([[cos(a), -sin(a), 0], [sin(a), cos(a), 0], [0, 0, 1]], dtype='f4')
        points = read_points_numpy(msg, field_names=['x', 'y', 'z'])
        xyz = points @ rot.T + first[:3].astype('f4')
        reference.publish(create_cloud_xyz32(Header(frame_id='field', stamp=msg.header.stamp), xyz))

    if online:
        node.create_subscription(PointCloud2, '/lixvo/map_cloud', display_map, retained)
    else:
        a = map_origin[3]
        rot = np.array([[cos(a), -sin(a), 0], [sin(a), cos(a), 0], [0, 0, 1]])
        points = np.loadtxt(sys.argv[1], skiprows=7, ndmin=2) @ rot.T + map_origin[:3]
        reference.publish(create_cloud_xyz32(Header(frame_id='field'), points.astype('f4')))
    start = time.time_ns()
    csv_file = Path(sys.argv[2]).open('w', newline='', buffering=1)
    out = csv.writer(csv_file)
    out.writerow(['t_s','source','field_x','field_y','yaw_rad','truth_x','truth_y','truth_yaw_rad','xy_m','yaw_deg',
                  'field_z','truth_z','z_error_m','nose_deg','truth_nose_deg','roll_deg','truth_roll_deg',
                  'vx_m_s','vy_m_s','vz_m_s','wz_rad_s'])
    last_display = [-1., -1., -1., -1.]

    def on_pose(m, idx):
        if first is None:
            return
        p, q = m.pose.pose.position, m.pose.pose.orientation
        stamp_ns = m.header.stamp.sec*10**9+m.header.stamp.nanosec
        t = (stamp_ns-start)*1e-9
        if t < 0 or t > truth[-1][0]+.01 or t < truth[0][0]:
            return
        yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        nose = asin(max(-1., min(1., 2*(q.x*q.z-q.w*q.y))))
        roll = atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
        # Only the global pose uses the recording frame. Both local streams
        # remain relative to this drive's start, even after localization.
        x0, y0, z0, a = map_origin if idx == 2 and not online else first[:4]
        x, y = x0+cos(a)*p.x-sin(a)*p.y, y0+sin(a)*p.x+cos(a)*p.y
        z = z0+p.z
        yaw += a
        pos = min(len(truth)-1, max(0., (t-truth[0][0])*200))
        j = int(pos)
        gt = truth[j][1]*(1-pos+j)+truth[min(j+1, len(truth)-1)][1]*(pos-j)
        error = hypot(x-gt[0], y-gt[1])
        dyaw = degrees(atan2(sin(yaw-gt[3]), cos(yaw-gt[3])))
        v = m.twist.twist.linear
        motion = [v.x, v.y, v.z, m.twist.twist.angular.z] if external else ['']*4
        source = {1: 'local', 2: 'global', 3: 'local_opt'}[idx]
        out.writerow([t, source, x, y, yaw, gt[0], gt[1], gt[3], error, dyaw,
                      z, gt[2], z-gt[2], degrees(nose), degrees(gt[4]), degrees(roll), degrees(gt[5]), *motion])
        # Keep full-rate telemetry but avoid feeding 400 display updates per second to the GUI.
        if external and t-last_display[idx] < .049:
            return
        last_display[idx] = t
        paths[idx].append((x, y, z, yaw, nose, roll))
        print('POSE', idx, f'{t:.3f} {error:.4f} {dyaw:.2f} {z-gt[2]:.4f} {degrees(nose):.2f}', flush=True)

    node.create_subscription(Odometry, '/lixvo/odom', lambda m: on_pose(m, 1), 200)
    node.create_subscription(Odometry, '/lixvo/global', lambda m: on_pose(m, 2), 200)
    node.create_subscription(Odometry, '/lixvo/local_opt', lambda m: on_pose(m, 3), 200)
    deadline = time.monotonic()+15
    while not (lidar.get_subscription_count() and imu.get_subscription_count()
               and (external is None or external.get_subscription_count())
               and (wheels is None or wheels.get_subscription_count())
               and node.count_publishers('/lixvo/odom') and node.count_subscribers('/cloud_registered_body')):
        if time.monotonic() > deadline:
            raise RuntimeError('FAST-LIO2 or lixvo_node did not start')
        rclpy.spin_once(node, timeout_sec=.05)
    time.sleep(.3)
    print('READY', flush=True)
    frame = 0
    while rclpy.ok():
        # Always drain callbacks even when the operator pauses the simulator.
        if not select.select([0], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=.005)
            continue
        raw = read_exact(4)
        if not raw:
            break
        count, = struct.unpack('<I', raw)
        if count > 20000:
            raise ValueError('invalid scan size')
        width = 21 if external else 12
        samples = np.frombuffer(read_exact(20*width*8), '<f8').reshape(20, width)
        hits = np.frombuffer(read_exact(count*7*4), '<f4').reshape(count,7)
        if first is None:
            first = samples[0, 6:12]
        now = start+frame*100_000_000
        for j, row in enumerate(samples):
            truth.append((frame*.1+j*.005, row[6:12]))
        paths[0].append(samples[-1, 6:12])
        pts = [CustomPoint(x=float(x), y=float(y), z=float(z), offset_time=int(i)*5000,
                           line=int(i)%4, tag=16) for x,y,z,i in hits[:, :4]]
        scan = CustomMsg(timebase=now, points=pts, point_num=len(pts))
        scan.header = Header(frame_id='livox_frame', stamp=stamp(now))
        lidar.publish(scan)
        for j, row in enumerate(samples):
            m = Imu()
            m.header = Header(frame_id='livox_frame', stamp=stamp(now+j*5_000_000))
            g, a = m.angular_velocity, m.linear_acceleration
            g.x,g.y,g.z,a.x,a.y,a.z = map(float, row[:6])
            imu.publish(m)
            if external:
                ext = Imu(header=Header(frame_id='mg365', stamp=m.header.stamp))
                g, a = ext.angular_velocity, ext.linear_acceleration
                g.x,g.y,g.z,a.x,a.y,a.z = map(float, row[12:18])
                external.publish(ext)
            if wheels and j % 2 == 0:
                wheels.publish(JointState(header=Header(stamp=m.header.stamp),
                                          name=['left', 'right', 'lateral'], velocity=row[18:21].tolist()))
            if j%5 == 4:
                rclpy.spin_once(node, timeout_sec=.002)
        cloud.publish(create_cloud_xyz32(Header(frame_id='field', stamp=stamp(now)),
                                         np.ascontiguousarray(hits[:,4:])))
        publish_paths(traces, paths, now)
        frame += 1
    csv_file.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, ExternalShutdownException):
        # The supervisor sends SIGINT to ROS processes on reset and exit.
        pass
