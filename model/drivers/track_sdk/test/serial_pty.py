"""Run only inside a dedicated, network-isolated ROS domain. No physical serial port."""
import binascii
import os
from pathlib import Path
import pty
import select
import signal
import struct
import subprocess
import time
import tty

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from aether_velocity_arbiter.msg import DriveSafety


def packet(kind, payload):
    body = struct.pack('<BB', 2, kind) + payload
    return b'\xa5\x5a' + body + struct.pack('<H', binascii.crc_hqx(body, 65535))


def heartbeat(model=0x5A4B0001):
    return packet(0x23, struct.pack('<II', 1, model))


def state(mode=4, speed=0.0, right=None, valid=5):
    data = bytearray(34)
    struct.pack_into('<ff', data, 0, speed, speed if right is None else right)
    struct.pack_into('<HBB', data, 20, 15, mode, valid)
    data[33] = 63
    return packet(0x22, data)


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '167' or os.listdir('/sys/class/net') != ['lo']:
        raise RuntimeError('Requires isolated test container and ROS_DOMAIN_ID=167')
    master, slave = pty.openpty()
    # Disable terminal echo before sending any bytes during driver startup.
    tty.setraw(slave)
    rclpy.init()
    node = rclpy.create_node('track_sdk_pty_test')
    safety, odom, imu, diag = [], [], [], []
    velocity_pub = node.create_publisher(TwistStamped, '/control/cmd_vel', 1)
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
        # DIFF2 shares diff_t with TRACK, but must never identify as this vehicle.
        for wrong in (0x5A4B0002, 0x5A4B0006):
            safety.clear()
            for _ in range(100):
                send(heartbeat(wrong) + state(), .02)
                if safety and safety[-1].state_fresh:
                    break
            assert safety and safety[-1].state_fresh and not safety[-1].healthy
            assert not safety[-1].driver_instance and not safety[-1].control_modes
            print(f'PASS rejected non-TRACK heartbeat {wrong:#010x}')
        for _ in range(100):
            send(heartbeat() + state(), .02)
            if safety and safety[-1].healthy and odom and imu:
                break
        assert safety and safety[-1].healthy and odom and imu
        assert safety[-1].chassis_type == 'diff_t' and safety[-1].driver_instance
        assert list(safety[-1].control_modes) == ['steering']
        print('PASS heartbeat / STATE / odom / IMU')
        frame = state()
        send(frame[:19], .004)
        send(frame[19:])
        # A 5 ms poll must not repeat a healthy frame. The next identical STATE
        # still carries new timing evidence and must also feed odometry and IMU.
        mark = len(safety), len(odom), len(imu)
        pump(.020)
        assert mark == (len(safety), len(odom), len(imu))
        send(state(speed=1.0))
        send(state(speed=1.0))
        assert (len(safety), len(odom), len(imu)) == tuple(n + 2 for n in mark)
        assert safety[-1].stamp != safety[-2].stamp
        print('PASS 5ms duplicate suppression / distinct equal STATE frames / odom / IMU')
        pose = odom[-1].pose.pose.position.x
        assert pose > 0
        send(state(speed=1.0) + state(speed=1.0))
        assert safety[-1].healthy and odom[-1].pose.pose.position.x == pose
        send(state(speed=1.0))
        assert odom[-1].pose.pose.position.x > pose
        pose = odom[-1].pose.pose.position.x
        print('PASS split / skip intra-burst distance / resume on next timed sample')
        start = len(safety)
        send(state() + state(mode=5) + state(), .03)
        assert any(s.emergency_stop for s in safety[start:])
        assert not safety[-1].healthy
        send(state())
        assert safety[-1].healthy
        send(b''.join(state() for _ in range(5)))
        assert not safety[-1].healthy
        send(state())
        assert safety[-1].healthy
        print('PASS transient stop / excessive batch / fresh recovery')
        send(heartbeat(), .14)
        assert not safety[-1].state_fresh and safety[-1].board_online
        send(state(speed=1.0))
        assert safety[-1].healthy and odom[-1].pose.pose.position.x == pose
        bad = bytearray(state())
        bad[-1] ^= 1
        old = struct.pack('<BBH', 1, 0x22, 77) + state()[4:-2]
        v1 = b'\xa5\x5a' + old + struct.pack('<H', binascii.crc_hqx(old, 65535))
        mark = len(odom)
        for _ in range(6):
            send(v1 + bad, .025)
        assert len(odom) == mark and not safety[-1].state_fresh and safety[-1].board_online
        print('PASS V1 and bad CRC cannot refresh V2 STATE')
        send(state())
        assert safety[-1].healthy
        assert safety[-1].chassis_type == 'diff_t' and safety[-1].driver_instance
        assert list(safety[-1].control_modes) == ['steering']
        print('PASS heartbeat alone cannot extend STATE / recovery / CRC')
        send(heartbeat())
        for _ in range(115):
            send(state(), .01)
        fields = {v.key: v.value for v in diag[-1].status[0].values}
        print(fields)
        for field in ('state_retained_batch_events', 'batch_over_four', 'batch_safety_change',
                      'state_timeout_events', 'frame_reject_crc'):
            assert int(fields[field]) > 0, field
        assert not int(fields['motion_queue_overflow_events'])

        # track, 22 mm radius. Reproduce measured vx=0.000179987 and wz=0.00179987.
        edge = 0.001 / 0.022
        noise = 2 * 0.00017998708412051198 / 0.022
        resting = odom[-1].pose.pose
        for left, right in ((0, noise), (-noise, 0), (edge, -edge)):
            stamp = odom[-1].header.stamp
            send(state(speed=left, right=right), .03)
            assert odom[-1].header.stamp != stamp
            assert odom[-1].pose.pose == resting
            assert odom[-1].twist.twist.linear.x == odom[-1].twist.twist.angular.z == 0.0
            assert safety[-1].standstill_valid and safety[-1].standstill
        send(state(speed=-0.1, right=0.1), .03)
        assert safety[-1].standstill_valid and not safety[-1].standstill
        # AArch64 fused multiply-add can leave ~4e-20 m/s on opposite wheels.
        assert abs(odom[-1].twist.twist.linear.x) < 1e-15 and odom[-1].twist.twist.angular.z > 0
        send(state(speed=noise, right=0.1), .03)
        assert safety[-1].standstill_valid and not safety[-1].standstill
        assert abs(odom[-1].twist.twist.linear.x - 0.0011) < 1e-8
        assert abs(odom[-1].twist.twist.angular.z - 0.0022 / track) < 1e-8
        send(state(speed=-0.1), .03)
        assert odom[-1].twist.twist.linear.x < 0 and abs(odom[-1].twist.twist.angular.z) < 1e-15
        print('PASS wheel deadband / pose hold / raw standstill / pivot / single wheel / reverse')
        for mode, valid in ((0, 5), (4, 1), (5, 5), (8, 5), (12, 5)):
            start = len(safety)
            send(state(mode=mode, valid=valid), .035)
            assert len(safety) >= start + 2
            assert safety[-1].state_fresh and safety[-1].stamp == safety[-2].stamp
            assert safety[-1].mode_valid == (bool(valid & 4) and mode != 12)
            assert safety[-1].automatic_mode == (safety[-1].mode_valid and mode & 12 == 4)
            assert safety[-1].parking_mode == (safety[-1].mode_valid and mode & 12 == 8)
            assert safety[-1].emergency_stop == bool(mode & 1)
        send(state(), .020)
        assert safety[-1].healthy and safety[-1].automatic_mode and not safety[-1].emergency_stop
        print('PASS manual / park / reserved / invalid mode / estop still repeat / automatic recovery')
        # One float32 step above 1 mm/s on either wheel must clear standstill.
        bits, = struct.unpack('<I', struct.pack('<f', edge))
        above, = struct.unpack('<f', struct.pack('<I', bits + 1))
        for j, (left, right) in enumerate(((above, 0), (0, -above), (-edge, edge))):
            send(state(speed=left, right=right), .03)
            assert safety[-1].standstill_valid
            assert safety[-1].standstill == (j == 2)
        print('PASS both wheels / 1 mm/s inclusive / next float32 outside')
        # Byte-identical frames are distinct receptions. Cross 3s with fresh
        # heartbeats, then keep sending STATE only until the heartbeat expires.
        for _ in range(4):
            send(heartbeat())
            for _ in range(40):
                send(state(), .02)
            assert safety[-1].board_online and safety[-1].state_fresh
        print('PASS identical heartbeat and STATE refresh independent clocks')
        end = time.monotonic() + 2.6
        while time.monotonic() < end:
            send(state(), .02)
        assert not safety[-1].board_online and not safety[-1].state_fresh
        end = time.monotonic() + 2
        while not safety[-1].healthy and time.monotonic() < end:
            send(heartbeat() + state(), .03)
        assert safety[-1].healthy
        print('PASS STATE cannot extend heartbeat / fresh recovery')
        # Isolated PTY only. Two independently timestamped samples with
        # identical values must yield identical 18-byte CMD frames.
        assert velocity_pub.get_subscription_count() == 1
        assert not node.get_subscriptions_info_by_topic('/control/arbiter_status')
        assert not node.get_publishers_info_by_topic('/control/arbiter_status')
        os.set_blocking(master, False)
        expected = packet(0x24, struct.pack('<fff', .25, 0., -.50))
        assert len(expected) == 18 and len(state()) == 40 and len(heartbeat()) == 14
        zero_cmd = packet(0x24, struct.pack('<fff', 0., 0., 0.))

        def read_cmd():
            try:
                return os.read(master, 256)
            except BlockingIOError:
                return b''

        def sample(vx=.25, vy=0., wz=-.50, offset_ms=0, frame='base_link'):
            twist = TwistStamped()
            now = node.get_clock().now().nanoseconds
            stamp = now + offset_ms * 1_000_000
            twist.header.stamp.sec, twist.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            twist.header.frame_id = frame
            twist.twist.linear.x, twist.twist.linear.y, twist.twist.angular.z = vx, vy, wz
            return twist

        def check(twist, want):
            velocity_pub.publish(twist)
            send(state(), .020)
            actual = read_cmd()
            assert actual == want, (actual.hex(' '), want.hex(' '))

        for _ in range(8):
            check(sample(0., 0., 0.), zero_cmd)
        check(sample(), expected)
        old = sample()
        check(old, expected)
        check(sample(0., 0., 0.), zero_cmd)
        check(old, b'')
        print('PASS cmd_vel only / continuous zero / repeated motion / old motion after zero')

        for bad in (dict(vy=.125), dict(vx=float('nan')), dict(wz=float('inf')),
                    dict(frame='odom'), dict(offset_ms=35)):
            check(sample(), expected)
            check(sample(**bad), zero_cmd)
            send(state(), .025)
            assert not read_cmd()  # Future samples must not become valid in the inbox.
        check(sample(offset_ms=-120), b'')
        check(sample(), expected)
        malformed = sample()
        malformed.header.stamp.sec = -1
        check(malformed, zero_cmd)
        print('PASS lateral / nonfinite / frame / future / stale / malformed stamp, fresh recovery')

        for blocked in (0, 8, 5):
            check(sample(), expected)
            send(state(mode=blocked), .015)
            assert read_cmd() == (zero_cmd if blocked == 5 else b'')
            before_recovery = sample()
            velocity_pub.publish(before_recovery)
            pump(.015)
            send(state())
            check(before_recovery, b'')
            assert safety[-1].healthy and safety[-1].automatic_mode
        print('PASS manual / park / estop block, require a new sample after recovery')

        for duplicate in (False, True):
            send(heartbeat() + state())
            started = time.monotonic()
            last = sample()
            check(last, expected)
            actual = b''
            while not actual and time.monotonic() - started < .18:
                if duplicate:
                    velocity_pub.publish(last)
                send(state(), 0)
                if select.select([master], [], [], .008)[0]:
                    actual = read_cmd()
            elapsed = time.monotonic() - started
            assert actual == zero_cmd and .099 <= elapsed < .16, (actual.hex(), elapsed)
            pump(.005)
            assert safety[-1].healthy and safety[-1].state_fresh
            check(last, b'')
            check(sample(), expected)
            check(sample(0., 0., 0.), zero_cmd)
            print(f'PASS 100ms stop duplicate={duplicate} observed={elapsed*1000:.1f}ms / resume')
        # An otherwise fresh command created before the timeout stop cannot restart motion.
        for _ in range(7):
            send(state())
        assert read_cmd() == zero_cmd
        check(sample(offset_ms=-65), b'')
        # Let the next backdated stamp fall strictly AFTER the stop boundary.
        for _ in range(5):
            send(state())
        started = time.monotonic()
        check(sample(offset_ms=-50), expected)
        while time.monotonic() - started < .09:
            send(state(), 0)
            if select.select([master], [], [], .006)[0]:
                break
        elapsed = time.monotonic() - started
        assert read_cmd() == zero_cmd and .049 <= elapsed < .09, elapsed
        print(f'PASS 50ms old sample, remaining watchdog observed={elapsed*1000:.1f}ms')

        # A not-yet-delivered command created just before a board restart is still <100 ms old.
        check(sample(), expected)
        queued = sample()
        send(packet(0x23, struct.pack('<II', 2, 0x5A4B0001)) + state(), .02)
        check(queued, b'')
        check(sample(), expected)
        check(sample(0., 0., 0.), zero_cmd)
        print('PASS board generation change blocks delayed pre-restart motion')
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
