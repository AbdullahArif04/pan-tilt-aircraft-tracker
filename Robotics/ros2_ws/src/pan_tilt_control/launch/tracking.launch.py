"""Pan-tilt head in Gazebo, driven by the tracking controller or by the keyboard.

  ros2 launch pan_tilt_control tracking.launch.py                          # dummy circling target
  ... target:=/abs/path/traj_turn_01.csv                                   # a real flight
  ... method:=kalman                                                       # starts Marwa's Kalman predictor too
  ... method:=ai model_path:=$HOME/ai_predictor.pt                         # starts Jasim's AI predictor too
  ... mode:=keyboard     (then: ros2 run pan_tilt_teleop keyboard)
  ... scene:=empty       (no aircraft drawn in Gazebo or RViz, lighter)
  ... log:=true          (writes ~/pointing_logs/<method>_<flight>.csv)
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# The nodes below use real time, not Gazebo's clock: the aircraft replay runs in real time, the
# /clock stream (about 1000 messages a second) slows Python nodes down, and a controller that
# waits for /clock cannot stop the head if Gazebo has quit.

# pid_only points at the raw measurement; the other methods point at a predictor's output.
TARGET_TOPIC = {'pid_only': '/aircraft/measured',
                'kalman': '/aircraft/predicted',
                'ai': '/aircraft/predicted'}


def start_scene(context):
    """Gazebo with the head, plus the aircraft when scene:=aircraft.

    The world, the RViz view and the node that moves the aircraft model come from Abdullah's
    Sprint 1 demo.
    """
    sim = PythonLaunchDescriptionSource(PathJoinSubstitution(
        [FindPackageShare('pan_tilt_description'), 'launch', 'sim.launch.py']))
    # Read now: the include below sets rviz to false, and that would also reach our own RViz node.
    gui, rviz = (LaunchConfiguration(k).perform(context) for k in ('gui', 'rviz'))
    if LaunchConfiguration('scene').perform(context) == 'empty':
        return [IncludeLaunchDescription(sim, launch_arguments={
            'gui': gui, 'rviz': rviz, 'world': 'empty.sdf'}.items())]

    try:
        demo = get_package_share_directory('sprint1_demo')
    except PackageNotFoundError:
        raise RuntimeError('the aircraft scene needs the package in "Robotics/sprint1_demo": '
                           'build it too (see README.md) or use scene:=empty') from None
    return [
        IncludeLaunchDescription(sim, launch_arguments={
            'gui': gui, 'rviz': 'false',
            'world': os.path.join(demo, 'worlds', 'sprint1_world.sdf')}.items()),
        # moves the aircraft model in Gazebo to /aircraft/true, through a Gazebo service
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='set_pose_bridge',
             arguments=['/world/sprint1/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
        Node(package='sprint1_demo', executable='gz_aircraft_relay', output='screen'),
        # the aircraft messages use frame "enu", RViz uses "world": same axes
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'world', '--child-frame-id', 'enu']),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
             arguments=['-d', os.path.join(demo, 'rviz', 'sprint1.rviz')],
             parameters=[{'use_sim_time': True}]),
    ]


def start_nodes(context):
    arg = {k: LaunchConfiguration(k).perform(context)
           for k in ('mode', 'method', 'target', 'noise_sigma_m', 'log', 'params_file', 'model_path')}
    noise = {'noise_sigma_m': float(arg['noise_sigma_m'])}
    nodes = []

    if arg['mode'] == 'track':        # in keyboard mode nothing here commands the joints
        nodes.append(Node(
            package='pan_tilt_control', executable='controller', output='screen',
            parameters=[arg['params_file'],
                        {'target_topic': TARGET_TOPIC[arg['method']]}]))

    # the predictor publishes /aircraft/predicted, which the controller above follows (pid_only needs none)
    if arg['method'] == 'kalman':
        nodes.append(Node(package='predictors', executable='kalman_predictor', output='screen',
                          parameters=[{'lead_s': 0.3}, noise]))
    elif arg['method'] == 'ai':
        model = os.path.expanduser(arg['model_path'])
        if not os.path.isfile(model):
            raise RuntimeError(f'method:=ai needs the trained model, not found: {model} (pass model_path:=...)')
        nodes.append(Node(package='predictors', executable='ai_predictor', output='screen',
                          parameters=[{'model_path': model}]))

    flight = 'dummy'
    if arg['target'] == 'dummy':
        nodes.append(Node(package='pan_tilt_control', executable='dummy_target',
                          output='screen', parameters=[noise]))
    elif arg['target'] != 'none':
        if not os.path.isfile(arg['target']):
            raise RuntimeError(f"target is not a flight file: {arg['target']}")
        flight = os.path.splitext(os.path.basename(arg['target']))[0].removeprefix('traj_')
        nodes.append(Node(package='aircraft_sim', executable='replay_node', output='screen',
                          parameters=[noise, {'flight_file': arg['target']}]))

    if arg['log'] == 'true':
        nodes.append(Node(package='pan_tilt_bringup', executable='pointing_logger',
                          output='screen',
                          parameters=[{'method': arg['method'], 'flight': flight}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='track', choices=['track', 'keyboard']),
        DeclareLaunchArgument('method', default_value='pid_only', choices=list(TARGET_TOPIC)),
        DeclareLaunchArgument('target', default_value='dummy',
                              description='dummy | none | absolute path of a flight CSV'),
        DeclareLaunchArgument('noise_sigma_m', default_value='10.0'),
        DeclareLaunchArgument('model_path', default_value='~/ai_predictor.pt',
                              description='trained AI model, only used with method:=ai'),
        DeclareLaunchArgument('log', default_value='false', choices=['true', 'false'],
                              description="write Abdullah's pointing log"),
        DeclareLaunchArgument('scene', default_value='aircraft', choices=['aircraft', 'empty'],
                              description="aircraft = Abdullah's Sprint 1 world and RViz view"),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('pan_tilt_control'), 'config', 'controller.yaml'])),
        OpaqueFunction(function=start_scene),
        OpaqueFunction(function=start_nodes),
    ])
