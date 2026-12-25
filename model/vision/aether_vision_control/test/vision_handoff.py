"""Run with the installed Vision setup inside a private, offline ROS domain."""

import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import qos_profile_sensor_data
from aether_task_executor.msg import VisionCommand, VisionEndpoint
from aether_velocity_arbiter.msg import ArbiterStatus, AuthorizedTwist, SpeedAuthorization


def main():
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    assert set(os.listdir('/sys/class/net')) == {'lo'}
    rclpy.init()
    node = rclpy.create_node('isolated_handoff')
    control = node.create_publisher(VisionCommand, '/vision/control/command', 1)
    arbiter = node.create_publisher(ArbiterStatus, '/control/arbiter_status', 1)
    endpoints, wire = [], []
    node.create_subscription(VisionEndpoint, '/vision/control/status', endpoints.append, 1)
    node.create_subscription(AuthorizedTwist, '/vision/cmd_vel', wire.append, qos_profile_sensor_data)
    package = 'aether_vision_control'
    binary = Path(get_package_prefix(package)) / 'lib' / package / 'vision_control_node'
    child = subprocess.Popen([str(binary), '--ros-args', '-p', 'vehicle_id:=isolated',
                              '-p', 'apriltag_side_m:=0.05', '-p', 'apriltag_stop_m:=0.6',
                              '-p', 'vision.allowed_features:=[2]', '-p', 'qr_side_m:=0.0',
                              '-p', 'qr_follow_m:=0.6'])

    def send(generation, epoch, duration=.18, command=True, status=True, **changes):
        start = len(wire)
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert child.poll() is None
            stamp = node.get_clock().now().to_msg()
            if command:
                control.publish(VisionCommand(stamp=stamp, vehicle_id='isolated', controller_id='mock',
                                              generation=generation, vision_id=2 if epoch else 0,
                                              authorization_epoch=epoch))
            if status:
                fields = dict(state=ArbiterStatus.WAITING_FOR_COMMAND, lease_epoch=epoch,
                              source=SpeedAuthorization.VISION, drive_healthy=True,
                              health_fresh=True, standstill_confirmed=True)
                arbiter.publish(ArbiterStatus(stamp=stamp, **(fields | changes)))
            tick = time.monotonic() + .025
            while time.monotonic() < tick:
                rclpy.spin_once(node, timeout_sec=.003)
        return wire[start:]

    try:
        send(1, 0, 1., status=False)
        assert endpoints[-1].status == VisionEndpoint.STOPPED
        assert not node.count_publishers('/control/speed_authorization')
        assert not node.count_subscribers('/control/speed_authorization')
        send(2, 90, command=False)
        send(2, 91, .4, status=False)
        send(2, 91, lease_epoch=90)
        send(2, 91, source=SpeedAuthorization.TELEOP)
        send(2, 91, state=ArbiterStatus.WAITING_FOR_STOP)
        send(2, 91, state=ArbiterStatus.DRIVING)
        assert not wire and endpoints[-1].status == VisionEndpoint.READY
        print('PASS no single input, wrong epoch/source, incomplete handoff or initial DRIVING')
        faults = [dict(source=SpeedAuthorization.NONE), dict(lease_epoch=94),
                  dict(state=ArbiterStatus.LOCKED), dict(health_fresh=False),
                  dict(drive_healthy=False), dict(estop_latched=True), dict(estop_active=True),
                  dict(app_soft_estop_active=True), dict(command=False), dict(status=False)]
        for i, fault in enumerate(faults):
            generation, epoch = 2 + i * 2, 91 + 2 * i
            initial = send(generation, epoch)
            running = send(generation, epoch, state=ArbiterStatus.DRIVING)
            assert initial and initial[0].seq == 1 and len(running) >= 2
            assert all(m.lease_epoch == epoch and m.command.twist.linear.x == 0 and
                       m.command.twist.angular.z == 0 for m in initial + running)
            send(generation, epoch, .45, **fault)
            assert endpoints[-1].status == VisionEndpoint.FAILED, fault
            assert not send(generation, epoch), fault
            assert endpoints[-1].status == VisionEndpoint.FAILED
            send(generation + 1, 0, status=False)
            assert endpoints[-1].status == VisionEndpoint.STOPPED
            assert not send(generation, epoch)
            assert endpoints[-1].generation == generation + 1
            print('PASS loss and stale session rejected', fault)
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        child.wait(timeout=6)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
