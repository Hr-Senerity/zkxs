from pathlib import Path
import os
import runpy

from launch import LaunchDescription
from aether_device_launch import claim_group
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile


def start_navigation(context):

    if LaunchConfiguration('offline_replay').perform(context) == 'true':
        if {x.name for x in Path('/sys/class/net').iterdir()} != {'lo'} or os.getenv("ROS_DOMAIN_ID") != '175':
            raise RuntimeError("MINI replay requires a loopback-only network and ROS domain 175")
    else:
        from ament_index_python.packages import get_package_share_path
        from aether_device_launch import hardware
        share = get_package_share_path('ranger_mini_launch')
        hw = hardware(share)
        business = runpy.run_path(str(share / 'vehicle_config.py'))['business_parameters'](
            share / 'robot_core/config/function/business.yaml', hw)
        if not hw['drive']['enable_tx']:
            raise RuntimeError("MINI navigation unavailable: read-only CAN (enable_tx=false)")
        if not business['task_executor']['enable_business_process_control']:
            raise RuntimeError("MINI navigation unavailable: business process control disabled")
    from nav2_common.launch import RewrittenYaml
    config = Path(LaunchConfiguration('config_file').perform(context))
    map_file = LaunchConfiguration('map_file').perform(context)
    map_topic = LaunchConfiguration('map_topic').perform(context)
    if not map_topic or (map_file and not Path(map_file).is_file()):
        raise ValueError('Navigation requires a valid map_topic and, if provided, a readable map_file')
    rewrites = {'map_topic': map_topic}
    planner = LaunchConfiguration('planner').perform(context)
    if planner != 'configured':
        rewrites['planner_server.ros__parameters.GridBased.plugin'] = {
            'cost_aware_smac_2d': 'aether_cost_aware_smac::CostAwareSmac2D',
            'smac_2d': 'nav2_smac_planner::SmacPlanner2D',
        }[planner]
        rewrites['global_costmap.global_costmap.ros__parameters.rolling_window'] = 'false'
    params = ParameterFile(
        RewrittenYaml(
            source_file=str(config), root_key=None, param_rewrites=rewrites,
            convert_types=True,
        ),
        allow_substs=True,
    )
    servers = [
        ('nav2_controller', 'controller_server', 'controller_server'),
        ('nav2_planner', 'planner_server', 'planner_server'),
        ('nav2_behaviors', 'behavior_server', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
    ]
    actions = [
        Node(package=package, executable=executable, name=name, output='screen',
             parameters=[params], remappings=(
                 [('cmd_vel', '/navigation/internal/controller')] if name == 'controller_server'
                 else [('cmd_vel', '/navigation/internal/behavior')] if name == 'behavior_server'
                 else []))
        for package, executable, name in servers
    ]
    names = [name for _, _, name in servers]
    if map_file:
        actions.insert(0, Node(
            package='nav2_map_server', executable='map_server', name='map_server', output='screen',
            parameters=[{'yaml_filename': map_file, 'topic_name': map_topic, 'frame_id': 'map'}],
        ))
        names.insert(0, 'map_server')
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'autostart': True, 'node_names': names}],
    ))
    if LaunchConfiguration('required_nodes').perform(context) == 'true':
        def on_exit(event, launch_context):
            if not launch_context.is_shutdown:
                raise RuntimeError(f'Nav2 process {event.process_name} exited ({event.returncode})')
            return []

        handlers = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=on_exit))
                    for node in actions]
        return handlers + actions
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('offline_replay', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'config_file', default_value=str(Path(__file__).resolve().parents[2] / 'config/function/nav2.yaml'),
            description='Nav2 parameters available inside the core container.',
        ),
        DeclareLaunchArgument(
            'map_file', default_value='',
            description='Optional map YAML path inside the core container.',
        ),
        DeclareLaunchArgument(
            'map_topic', default_value='/map',
            description='OccupancyGrid topic for the static costmap layer.',
        ),
        DeclareLaunchArgument(
            'planner', default_value='configured', choices=['configured', 'cost_aware_smac_2d', 'smac_2d'],
            description='Use the configured GridBased planner or select a 2D fallback.',
        ),
        DeclareLaunchArgument(
            'required_nodes', default_value='false', choices=['true', 'false'],
            description='Terminate the managed Nav2 launch if a required node exits.',
        ),
        OpaqueFunction(function=claim_group, args=['navigation']),
        OpaqueFunction(function=start_navigation),
    ])
