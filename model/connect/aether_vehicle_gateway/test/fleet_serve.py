"""Run a temporary fleet integration vehicle using real gateway/executor and synthetic ROS IO."""
import argparse
import hashlib
import math
import os
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from pathlib import Path
import signal
import subprocess
import time

import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from aether_task_executor.msg import MapView

from client import Client
from live_gateway import clean_identity, setup_identity, stop, wait_https
from motion_extensions import MotionFixture


def serve(args):
    assert os.environ['ROS_DOMAIN_ID'] in ('189','191')
    assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
    root = args.directory
    root.mkdir(mode=0o700)
    identity = root/'identity'
    fingerprint = setup_identity(identity,args.bind)
    (root/'fingerprint').write_text(fingerprint)
    alive = True
    def finish(*_):
        nonlocal alive
        alive = False
    signal.signal(signal.SIGINT,finish)
    signal.signal(signal.SIGTERM,finish)
    with ExitStack() as stack:
        stack.callback(clean_identity,identity)
        log=stack.enter_context((root/'process.log').open('w'))
        def launch(package, launchfile, **params):
            config=root/(package+'.yaml')
            config.write_text(yaml.safe_dump({package:{'ros__parameters':params}}))
            cmd=['ros2','launch',package,launchfile,'params_file:='+str(config)]
            proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            stack.callback(stop,proc)
            return proc
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        node=rclpy.create_node('fleet_fixture_io')
        stack.callback(node.destroy_node)
        fixture=MotionFixture(node)
        fixture.binding.map_id = 'fleet-archive' if args.archive_evidence else 'fleet-yard-' + args.vehicle
        evidence_path = root / 'archive-evidence'
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        grid_pub=node.create_publisher(OccupancyGrid,'/map',qos)
        view_pub=node.create_publisher(MapView,'/task_executor/map_view',qos)
        grid=OccupancyGrid()
        grid.header.frame_id='map'
        grid.info.width=grid.info.height=80
        grid.info.resolution=.1
        grid.info.origin.position.x=grid.info.origin.position.y=-3.
        grid.info.origin.orientation.w=1.
        if args.vehicle.endswith('-b') and not args.archive_evidence:
            # Same physical scene in B's frame. T_A_from_B is (1.2 m, -0.4 m, +30 degrees).
            angle=math.pi/6
            dx,dy=-3.-1.2,-3.+.4
            grid.info.origin.position.x=math.cos(angle)*dx+math.sin(angle)*dy
            grid.info.origin.position.y=-math.sin(angle)*dx+math.cos(angle)*dy
            grid.info.origin.orientation.z=math.sin(-angle/2)
            grid.info.origin.orientation.w=math.cos(angle/2)
        grid.data=[100 if (x in (11,68) and 8<=y<=65) or (y in (8,65) and 11<=x<=68)
            or (18<=x<=24 and 34<=y<=59) or (37<=x<=54 and 18<=y<=23)
            or (55<=x<=59 and 41<=y<=46) else 0 for y in range(80) for x in range(80)]
        digest = hashlib.sha256(bytes(grid.data)).hexdigest()
        revoked = False
        grid.info.map_load_time = node.get_clock().now().to_msg()

        def publish_map():
            nonlocal revoked
            now=node.get_clock().now().to_msg()
            evidence = evidence_path.read_text().strip() if evidence_path.is_file() else 'valid'
            if args.archive_evidence and evidence == 'revoked' and not revoked:
                grid.data[0] = 100
                grid.info.map_load_time = now
                revoked = True
            grid.header.stamp=now
            grid_pub.publish(grid)
            view_pub.publish(MapView(stamp=now,binding=fixture.binding,busy=False,
                mode='LOCALIZING',preview_available=True,grid_stamp=now,
                map_digest=digest if args.archive_evidence and evidence == 'valid' and not revoked else '',
                map_digest_revoked=revoked))
        node.create_timer(.2,publish_map)
        runner=MultiThreadedExecutor(num_threads=6)
        runner.add_node(node)
        worker=stack.enter_context(ThreadPoolExecutor(1))
        stack.callback(runner.shutdown,timeout_sec=3.)
        stack.callback(setattr,fixture,'stopping',True)
        worker.submit(runner.spin)
        kids=[
            launch('aether_velocity_arbiter','velocity_arbiter.launch.py'),
            launch('aether_task_executor','task_executor.launch.py',vehicle_id=args.vehicle,
                   state_file=str(root/'tasks.cbor'),enable_follow_path=True,enable_fleet_follow=args.follow),
            launch('aether_vehicle_gateway','gateway.launch.py',vehicle_id=args.vehicle,vehicle_name=args.vehicle,
                   port=args.port,bind_addresses=list(dict.fromkeys(['127.0.0.1',args.bind])),identity_directory=str(identity),
                   enable_follow_path=True,enable_fleet_follow=args.follow,enable_map_management=True,
                   map_root=str(root/'maps'), **(dict(fleet_session_id=args.session,
                       fleet_view_publisher=args.publisher,fleet_view_readers=[args.reader]) if args.session else {}))]
        wait_https(Client(args.port,fingerprint))
        print(f'READY {args.vehicle} {args.bind}:{args.port}',flush=True)
        deadline=time.monotonic()+args.seconds
        while alive and time.monotonic()<deadline:
            if any(child.poll() is not None for child in kids):
                raise RuntimeError('A fixture component stopped')
            time.sleep(.2)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,required=True)
    parser.add_argument('--bind',required=True)
    parser.add_argument('--port',type=int,required=True)
    parser.add_argument('--vehicle',required=True)
    parser.add_argument('--session')
    parser.add_argument('--publisher')
    parser.add_argument('--reader')
    parser.add_argument('--seconds',type=int,default=10800)
    parser.add_argument('--follow',action='store_true')
    parser.add_argument('--archive-evidence', action='store_true',
                        help='Simulate a shared archive MapView. Write "omit" or "revoked" to archive-evidence.')
    args=parser.parse_args()
    if len({bool(args.session),bool(args.publisher),bool(args.reader)}) != 1:
        parser.error('Provide all three mirror options or none for a private coordinator')
    serve(args)
