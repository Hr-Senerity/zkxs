"""Run only inside a dedicated, network-isolated ROS domain. No physical serial port."""
import binascii
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from zkxs_velocity_arbiter.msg import DriveSafety


def packet(kind, seq, payload):
    body = struct.pack('<BBH', 1, kind, seq & 0xffff) + payload
    return b'\xa5\x5a' + body + struct.pack('<H', binascii.crc_hqx(body, 65535))


def heartbeat(seq):
    return packet(0x23, seq, struct.pack('<II', 1, 0x5A4B00D6))


def state(seq, mode=4, speed=0.0, right=None, valid=5):
    data = bytearray(34)
    struct.pack_into('<ff', data, 0, speed, speed if right is None else right)
    struct.pack_into('<HBB', data, 20, 15, mode, valid)
    data[33] = 63
    return packet(0x22, seq, data)


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '167' or os.listdir('/sys/class/net') != ['lo']:
        raise RuntimeError('Requires isolated test container and ROS_DOMAIN_ID=167')
    master, slave = pty.openpty()
    rclpy.init()
    node = rclpy.create_node('track_sdk_pty_test')
    safety, odom, imu, diag = [], [], [], []
    for topic, message, records in [
        ('/control/drive_safety', DriveSafety, safety),
        ('/odom', Odometry, odom), ('/track_sdk/imu', Imu, imu),
        ('/diagnostics', DiagnosticArray, diag),
    ]:
        node.create_subscription(message, topic, records.append, qos_profile_sensor_data)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0, end - time.monotonic()))

    def send(data, wait=0.015):
        assert os.write(master, data) == len(data)
        pump(wait)

    prefix = Path(get_package_prefix('track_sdk'))
    config = prefix / 'share/track_sdk/config/track_sdk.yaml'
    track = yaml.safe_load(config.read_text())['track_sdk']['ros__parameters']['wheel_track_m']
    driver = subprocess.Popen([
        str(prefix / 'lib/track_sdk/track_sdk_node'), '--ros-args', '--params-file',
        str(config),
        '-p', 'serial_device:=' + os.ttyname(slave), '-p', 'body_estop_configured:=0'])
    try:
        for i in range(100):
            send(heartbeat(i) + state(i), .02)
            if safety and safety[-1].healthy and odom and imu:
                break
        assert safety and safety[-1].healthy and odom and imu
        print('PASS heartbeat / STATE / odom / IMU')
        k = i + 1
        frame = state(k)
        send(frame[:19], .004)
        send(frame[19:])
        # A 5 ms poll must not repeat a healthy frame. The next identical STATE
        # still carries new timing evidence and must also feed odometry and IMU.
        mark = len(safety), len(odom), len(imu)
        pump(.020)
        assert mark == (len(safety), len(odom), len(imu))
        send(state(k + 1, speed=1.0))
        send(state(k + 2, speed=1.0))
        assert (len(safety), len(odom), len(imu)) == tuple(n + 2 for n in mark)
        assert safety[-1].stamp != safety[-2].stamp
        print('PASS 5ms duplicate suppression / distinct equal STATE frames / odom / IMU')
        pose = odom[-1].pose.pose.position.x
        assert pose > 0
        send(state(k + 3, speed=1.0) + state(k + 4, speed=1.0))
        assert safety[-1].healthy and odom[-1].pose.pose.position.x == pose
        send(state(k + 6, speed=1.0))
        assert odom[-1].pose.pose.position.x == pose
        print('PASS split / continuous integration / double frame and gap do not add distance')
        start = len(safety)
        send(state(k + 7) + state(k + 8, 5) + state(k + 9), .03)
        assert any(s.emergency_stop for s in safety[start:])
        assert not safety[-1].healthy
        send(state(k + 10))
        assert safety[-1].healthy
        send(b''.join(state(k + j) for j in range(11, 16)))
        assert not safety[-1].healthy
        send(state(k + 16))
        assert safety[-1].healthy
        print('PASS transient stop / excessive batch / fresh recovery')
        send(heartbeat(i + 1), .14)
        assert not safety[-1].state_fresh and safety[-1].board_online
        send(state(k + 17, speed=1.0))
        assert safety[-1].healthy and odom[-1].pose.pose.position.x == pose
        send(state(k + 18)[:-2] + b'\x00\x00')
        send(state(k + 19))
        assert safety[-1].healthy
        print('PASS heartbeat alone cannot extend STATE / recovery / CRC')
        send(heartbeat(i + 2))
        for j in range(20, 128):
            send(state(k + j), .01)
        fields = {v.key: v.value for v in diag[-1].status[0].values}
        print(fields)
        for field in ('state_retained_batch_events', 'batch_over_four', 'batch_safety_change',
                      'state_timeout_events', 'frame_reject_crc', 'state_missing_sequences'):
            assert int(fields[field]) > 0, field
        assert not int(fields['motion_queue_overflow_events'])

        # D6, 22 mm radius. Reproduce measured vx=0.000179987 and wz=0.00179987.
        edge = 0.001 / 0.022
        noise = 2 * 0.00017998708412051198 / 0.022
        resting = odom[-1].pose.pose
        for j, (left, right) in enumerate(((0, noise), (-noise, 0), (edge, -edge)), 128):
            stamp = odom[-1].header.stamp
            send(state(k + j, speed=left, right=right), .03)
            assert odom[-1].header.stamp != stamp
            assert odom[-1].pose.pose == resting
            assert odom[-1].twist.twist.linear.x == odom[-1].twist.twist.angular.z == 0.0
            assert safety[-1].standstill_valid and safety[-1].standstill
        send(state(k + 131, speed=-0.1, right=0.1), .03)
        assert safety[-1].standstill_valid and not safety[-1].standstill
        # AArch64 fused multiply-add can leave ~4e-20 m/s on opposite wheels.
        assert abs(odom[-1].twist.twist.linear.x) < 1e-15 and odom[-1].twist.twist.angular.z > 0
        send(state(k + 132, speed=noise, right=0.1), .03)
        assert safety[-1].standstill_valid and not safety[-1].standstill
        assert abs(odom[-1].twist.twist.linear.x - 0.0011) < 1e-8
        assert abs(odom[-1].twist.twist.angular.z - 0.0022 / track) < 1e-8
        send(state(k + 133, speed=-0.1), .03)
        assert odom[-1].twist.twist.linear.x < 0 and abs(odom[-1].twist.twist.angular.z) < 1e-15
        print('PASS wheel deadband / pose hold / raw standstill / pivot / single wheel / reverse')
        for seq, mode, valid in ((134, 0, 5), (135, 4, 1), (136, 5, 5), (137, 8, 5), (138, 12, 5)):
            start = len(safety)
            send(state(k + seq, mode=mode, valid=valid), .035)
            assert len(safety) >= start + 2
            assert safety[-1].state_fresh and safety[-1].stamp == safety[-2].stamp
            assert safety[-1].mode_valid == (bool(valid & 4) and mode != 12)
            assert safety[-1].automatic_mode == (safety[-1].mode_valid and mode & 12 == 4)
            assert safety[-1].parking_mode == (safety[-1].mode_valid and mode & 12 == 8)
            assert safety[-1].emergency_stop == bool(mode & 1)
        send(state(k + 139), .020)
        assert safety[-1].healthy and safety[-1].automatic_mode and not safety[-1].emergency_stop
        print('PASS manual / park / reserved / invalid mode / estop still repeat / automatic recovery')
        # One float32 step above 1 mm/s on either wheel must clear standstill.
        bits, = struct.unpack('<I', struct.pack('<f', edge))
        above, = struct.unpack('<f', struct.pack('<I', bits + 1))
        for j, (left, right) in enumerate(((above, 0), (0, -above), (-edge, edge)), 140):
            send(state(k + j, speed=left, right=right), .03)
            assert safety[-1].standstill_valid
            assert safety[-1].standstill == (j == 142)
        print('PASS both wheels / 1 mm/s inclusive / next float32 outside')
        os.close(master)
        master = -1
        pump(.09)
        assert not safety[-1].healthy and not safety[-1].board_online
        print('PASS diagnostics and unplug')
    finally:
        driver.send_signal(signal.SIGINT)
        driver.wait(timeout=5)
        if master >= 0:
            os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()
    assert driver.returncode == 0
    print('PASS clean shutdown')


if __name__ == '__main__':
    main()
