"""Start everything the pad-landing mission needs except the mission itself.

    ros2 launch ship_landing pad_sim.launch.py                       static pad
    ros2 launch ship_landing pad_sim.launch.py view:=true            also open the camera view
    ros2 launch ship_landing pad_sim.launch.py world:=moving_pad     pad moving back and forth
    ros2 launch ship_landing pad_sim.launch.py world:=moving_pad pattern:=circle pad_speed:=1.0
    ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow  boat with the pad on its deck, at rest
    ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow sea:=moderate   the same in a sea
    ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow sea:=moderate_irregular sea_seed:=3
    ros2 launch ship_landing pad_sim.launch.py world:=ship nav:=flow sea:=moderate_irregular demo:=true

Runs landing_pad.launch.py (Gazebo, ArduPilot SITL, the ROS 2 bridge) and the marker
detector, with simulation time already switched on for the detector. In the moving_pad
world it also starts the node that drives the pad and the bridge that carries its
commands to Gazebo. In the ship world the same node drives the boat: straight ahead, and
at rest until a flight node or `ros2 param set /pad_mover speed 2.0` gets it under way.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Gazebo topics of the moving_pad model, and the ROS names they get.
PAD_EAST = '/model/moving_pad/joint/slide_east/cmd_vel'
PAD_NORTH = '/model/moving_pad/joint/slide_north/cmd_vel'
PAD_STATE = '/world/moving_pad/model/moving_pad/joint_state'
# The boat has joints of the same names, and gets the same ROS names, so one set of nodes serves both.
SHIP_EAST = '/model/ship/joint/slide_east/cmd_vel'
SHIP_NORTH = '/model/ship/joint/slide_north/cmd_vel'
SHIP_STATE = '/world/ship/model/ship/joint_state'
SHIP_DECK = {axis: f'/model/ship/joint/{axis}/cmd_vel' for axis in ('heave', 'roll', 'pitch')}


def generate_launch_description():
    pkg = Path(get_package_share_directory('ship_landing'))
    pad_moves = IfCondition(PythonExpression(["'", LaunchConfiguration('world'), "' == 'moving_pad'"]))
    is_ship = IfCondition(PythonExpression(["'", LaunchConfiguration('world'), "' == 'ship'"]))

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(pkg / 'launch' / 'landing_pad.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            # demo:=true loads the ship world with buoys and foam on the sea (worlds/ship_demo.sdf).
            # sun:=ahead or sun:=high loads the ship world with the sun moved so that shadows
            # fall on the pad (worlds/ship_sun_*.sdf), and both together work (ship_demo_sun_*.sdf).
            'world_file': PythonExpression([
                "'' if '", LaunchConfiguration('world'), "' != 'ship' else ('ship_demo' if '",
                LaunchConfiguration('demo'), "' == 'true' else 'ship') + ('' if '", LaunchConfiguration('sun'),
                "' == 'astern' else '_sun_' + '", LaunchConfiguration('sun'), "')"]),
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'nav': LaunchConfiguration('nav'),
            'sensors': LaunchConfiguration('sensors'),
        }.items(),
    )
    detector = Node(
        package='ship_landing',
        executable='marker_detector',
        parameters=[{'use_sim_time': True, 'camera': LaunchConfiguration('camera'),
                     'through_shadow': LaunchConfiguration('through_shadow'),
                     'frames_dir': LaunchConfiguration('frames_dir')}],
        output='screen',
    )
    camera_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        arguments=['/landing_pad/debug_image'],
        condition=IfCondition(LaunchConfiguration('view')),
    )

    # "]" sends ROS messages to Gazebo, "[" brings Gazebo messages to ROS.
    pad_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='pad_bridge',
        arguments=[
            PAD_EAST + '@std_msgs/msg/Float64]gz.msgs.Double',
            PAD_NORTH + '@std_msgs/msg/Float64]gz.msgs.Double',
            PAD_STATE + '@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        remappings=[
            (PAD_EAST, '/moving_pad/cmd_vel_east'),
            (PAD_NORTH, '/moving_pad/cmd_vel_north'),
            (PAD_STATE, '/moving_pad/joint_states'),
        ],
        output='screen',
        condition=pad_moves,
    )
    pad_mover = Node(
        package='ship_landing',
        executable='pad_mover',
        parameters=[{
            'use_sim_time': True,
            'pattern': LaunchConfiguration('pattern'),
            'speed': ParameterValue(LaunchConfiguration('pad_speed'), value_type=float),
        }],
        output='screen',
        condition=pad_moves,
    )

    ship_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='pad_bridge',
        arguments=[
            SHIP_EAST + '@std_msgs/msg/Float64]gz.msgs.Double',
            SHIP_NORTH + '@std_msgs/msg/Float64]gz.msgs.Double',
            SHIP_STATE + '@sensor_msgs/msg/JointState[gz.msgs.Model',
        ] + [topic + '@std_msgs/msg/Float64]gz.msgs.Double' for topic in SHIP_DECK.values()],
        remappings=[
            (SHIP_EAST, '/moving_pad/cmd_vel_east'),
            (SHIP_NORTH, '/moving_pad/cmd_vel_north'),
            (SHIP_STATE, '/moving_pad/joint_states'),
        ] + [(topic, f'/ship/cmd_vel_{axis}') for axis, topic in SHIP_DECK.items()],
        output='screen',
        condition=is_ship,
    )
    # The demo camera on the boat. Bridging it is what makes Gazebo render it, so this
    # exists only with demo:=true and the measured runs do not pay for it.
    demo_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='demo_bridge',
        arguments=['/ship/chase_camera@sensor_msgs/msg/Image[gz.msgs.Image'],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('world'), "' == 'ship' and '", LaunchConfiguration('demo'), "' == 'true'"])),
    )
    ship_mover = Node(
        package='ship_landing',
        executable='pad_mover',
        parameters=[{'use_sim_time': True, 'pattern': 'straight', 'speed': 0.0}],
        output='screen',
        condition=is_ship,
    )
    # Wind on the drone, ship world only. The node gives Gazebo a force; these two topics
    # are how it gets there.
    windy = IfCondition(PythonExpression([
        "'", LaunchConfiguration('world'), "' == 'ship' and '", LaunchConfiguration('wind'), "' != 'none'"]))
    wind_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='wind_bridge',
        arguments=['/world/ship/wrench/persistent@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
                   '/world/ship/wrench/clear@ros_gz_interfaces/msg/Entity]gz.msgs.Entity'],
        output='screen',
        condition=windy,
    )
    wind = Node(
        package='ship_landing',
        executable='wind',
        parameters=[{'use_sim_time': True, 'wind': LaunchConfiguration('wind'),
                     'wind_from': ParameterValue(LaunchConfiguration('wind_from'), value_type=float),
                     'wind_seed': ParameterValue(LaunchConfiguration('wind_seed'), value_type=int)}],
        output='screen',
        condition=windy,
    )
    deck_mover = Node(
        package='ship_landing',
        executable='deck_mover',
        parameters=[{'use_sim_time': True, 'sea': LaunchConfiguration('sea'),
                     'sea_seed': ParameterValue(LaunchConfiguration('sea_seed'), value_type=int)}],
        output='screen',
        condition=is_ship,
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='landing_pad',
                              description='World to load: landing_pad, moving_pad or ship.'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window.'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz.'),
        DeclareLaunchArgument('nav', default_value='gps',
                              description='What the autopilot navigates by: gps or flow (optical flow, GPS off).'),
        DeclareLaunchArgument('view', default_value='false',
                              description='Open the camera view with the detection drawn on it.'),
        DeclareLaunchArgument('pattern', default_value='line',
                              description='moving_pad world: path of the pad, line or circle.'),
        DeclareLaunchArgument('pad_speed', default_value='0.5',
                              description='moving_pad world: speed of the pad in m/s.'),
        DeclareLaunchArgument('wind', default_value='none', choices=['none', 'light', 'strong'],
                              description='ship world: wind on the drone. none: no wind and no air drag, as before. '
                                          'light: 4 m/s with gusts. strong: 7 m/s with gusts.'),
        DeclareLaunchArgument('wind_from', default_value='60.0',
                              description='Compass bearing the wind comes from, degrees. The boat heads east (90), '
                                          'so 60 is 30 degrees off its bow.'),
        DeclareLaunchArgument('wind_seed', default_value='1', description='Which gusts: each value is a different wind.'),
        DeclareLaunchArgument('sensors', default_value='clean', choices=['clean', 'mild', 'harsh'],
                              description='How good the autopilot\'s inertial sensors, barometer, rangefinder and flow '
                                          'sensor are: clean (the simulator\'s usual), mild or harsh.'),
        DeclareLaunchArgument('camera', default_value='clean',
                              description='How good the drone\'s camera is: clean (the simulator\'s own), mild or harsh.'),
        DeclareLaunchArgument('sun', default_value='astern', choices=['astern', 'ahead', 'high'],
                              description='ship world: where the sun is. astern: no shadow on the pad. ahead: the '
                                          'cabin\'s and masts\' shadows on it. high: the drone\'s own shadow on it.'),
        DeclareLaunchArgument('through_shadow', default_value='true',
                              description='false: the detector reads each image as it comes, as before step 7b.'),
        DeclareLaunchArgument('frames_dir', default_value='',
                              description='Folder to keep one camera image every 2 s in. Empty: keep none.'),
        DeclareLaunchArgument('demo', default_value='false',
                              description='ship world: for recording the demo video. Turns on the camera that travels '
                                          'with the boat and puts buoys and foam on the sea to move past.'),
        simulator,
        detector,
        camera_view,
        pad_bridge,
        pad_mover,
        DeclareLaunchArgument('sea', default_value='calm',
                              description='ship world: how the deck moves, calm, slight, moderate or rough; '
                                          'add _irregular for a sea that does not repeat, as in moderate_irregular.'),
        DeclareLaunchArgument('sea_seed', default_value='1',
                              description='ship world: which irregular sea, a whole number.'),
        ship_bridge,
        demo_bridge,
        ship_mover,
        deck_mover,
        wind_bridge,
        wind,
    ])
