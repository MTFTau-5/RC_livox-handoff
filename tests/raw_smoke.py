"""Static, synthetic Livox CustomMsg + IMU through unmodified FAST-LIO2 sources."""
import os
import random
import signal
import subprocess
import tempfile
import time

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID='104')
import rclpy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def test():
    node = rclpy.create_node('lixvo_raw_test')
    local, global_poses = [], []
    node.create_subscription(Odometry, '/lixvo/odom', local.append, 50)
    node.create_subscription(Odometry, '/lixvo/global', global_poses.append, 50)
    scan = node.create_publisher(CustomMsg, '/livox/lidar', 10)
    imu = node.create_publisher(Imu, '/livox/imu', 500)
    rng = random.Random(42)
    points = []
    for i in range(7200):
        x, y, z = rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(-1, 2)
        if i % 5 == 0:
            z = -1.
        elif i % 5 < 3:
            x = -4. if x < 0 else 4.
        else:
            y = -4. if y < 0 else 4.
        points.append(CustomPoint(x=x, y=y, z=z, offset_time=i * 13888, line=i % 4, tag=16))
    msg = CustomMsg(points=points, point_num=len(points))
    msg.header.frame_id = 'livox_frame'
    processes = []
    try:
        processes.append(subprocess.Popen(['ros2', 'launch', 'rc_lixvo', 'indoor.launch.py']))
        for _ in range(200):
            if scan.get_subscription_count() and imu.get_subscription_count():
                break
            rclpy.spin_once(node, timeout_sec=.025)
        assert scan.get_subscription_count() and imu.get_subscription_count()
        time.sleep(.5)
        for n in range(32):
            msg.timebase = 10**10 + n * 10**8
            msg.header.stamp = rclpy.time.Time(nanoseconds=msg.timebase).to_msg()
            scan.publish(msg)
            for k in range(20):
                m = Imu()
                m.header.stamp = rclpy.time.Time(nanoseconds=msg.timebase + k * 5000000).to_msg()
                m.linear_acceleration.z = 1.
                imu.publish(m)
            until = time.monotonic() + .08
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)
        print('FAST-LIO2 through backend, odom',len(local),'global',len(global_poses))
        assert len(local) >= 20 and len(global_poses) >= 5
        p = global_poses[-1].pose.pose.position
        assert p.x*p.x + p.y*p.y + p.z*p.z < .01, p
    finally:
        for proc in processes:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            assert proc.wait(timeout=15) == 0
        node.destroy_node()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        os.environ['ROS_LOG_DIR'] = directory
        rclpy.init()
        try:
            test()
        finally:
            rclpy.shutdown()
