"""ROS 2 loopback smoke test using FAST-LIO2's body-frame interface."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID='103')
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Imu
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_srvs.srv import Trigger


def trial(directory, imu):
    node = rclpy.create_node('lixvo_test')
    seen, localized, health = [], [], []
    node.create_subscription(DiagnosticArray, '/lixvo/frontend_health', health.append, 20)
    node.create_subscription(Odometry, '/lixvo/odom', seen.append, 100)
    node.create_subscription(Odometry, '/lixvo/global', localized.append, 100)
    odom = node.create_publisher(Odometry, '/Odometry', 20)
    cloud = node.create_publisher(PointCloud2, '/cloud_registered_body', 20)
    inertial = node.create_publisher(Imu, '/mg365/imu', 100) if imu else None
    client = node.create_client(Trigger, '/lixvo/save')
    path = Path(directory) / f'{imu}.map'
    proc = subprocess.Popen([sys.argv[1], '--ros-args', '--params-file', 'config/indoor.yaml',
                             '-p', 'global_odom_source:=' + ('local_opt' if imu else 'eskf'),
                             '-p', f'frontend_health:={str(imu).lower()}',
                             '-p', f'use_external_imu:={str(imu).lower()}', '-p', f'save_path:={path}'])
    try:
        assert client.wait_for_service(timeout_sec=6)
        for _ in range(100):
            if odom.get_subscription_count() and cloud.get_subscription_count() and (
                    not imu or inertial.get_subscription_count()):
                break
            rclpy.spin_once(node, timeout_sec=0.02)
        points = [(i * .10, j * .10, k * .10) for i in range(3, 30) for j in range(-20, 20) for k in (0, 4)]
        for n in range(23):
            msg = Odometry()
            msg.header.stamp = rclpy.time.Time(nanoseconds=10**9 + n * 10**8).to_msg()
            msg.header.frame_id = 'camera_init'
            msg.child_frame_id = 'body'
            msg.pose.pose.orientation.w = 1.
            if imu:
                for k in range(10):
                    m = Imu()
                    m.header.stamp = rclpy.time.Time(nanoseconds=10**9 + n * 10**8 + k * 10**7).to_msg()
                    m.linear_acceleration.z = 9.80665
                    inertial.publish(m)
            odom.publish(msg)
            msg.header.frame_id = 'body'
            cloud.publish(create_cloud_xyz32(msg.header, points))
            until = time.monotonic() + .04
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.005)
        assert len(seen) >= 20 and localized, (len(seen),len(localized))
        assert abs(localized[-1].pose.pose.position.z) < .001
        if imu:
            until = time.monotonic() + .7
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
                if health and health[-1].status[1].message == 'DEGENERATE':
                    break
            motion, geometry = health[-1].status
            assert motion.message == 'OK' and geometry.message == 'DEGENERATE'
            assert float(dict((v.key, v.value) for v in motion.values)['innovation_m']) < .001
            until = time.monotonic() + 1.5
            while time.monotonic() < until and health[-1].status[0].message != 'LOST':
                rclpy.spin_once(node, timeout_sec=.02)
            assert health[-1].status[0].message == 'LOST'
        else:
            assert not health
        result = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, result, timeout_sec=3)
        assert result.result().success, result.result().message
        for _ in range(100):
            if path.exists():
                break
            time.sleep(.02)
        assert path.stat().st_size > 100
        subprocess.run([str(Path(sys.argv[1]).with_name('lixvo_map')), 'export', path, path.with_suffix('.ply')], check=True)
        print('imu', imu, 'odom', len(seen), 'global', len(localized))
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
        node.destroy_node()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        os.environ['ROS_LOG_DIR'] = directory
        rclpy.init()
        try:
            trial(directory, False)
            trial(directory, True)
        finally:
            rclpy.shutdown()
