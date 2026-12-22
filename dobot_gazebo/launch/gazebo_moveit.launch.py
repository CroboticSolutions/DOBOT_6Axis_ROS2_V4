import os
import re

from ament_index_python.packages import get_package_share_directory, get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
import xacro


def convert_urdf_for_gz_sim(urdf_xml: str, controllers_yaml: str) -> str:
    """Adapt classic Gazebo ros2_control tags for Gazebo Sim (Ignition)."""
    urdf_xml = urdf_xml.replace(
        'gazebo_ros2_control/GazeboSystem',
        'gz_ros2_control/GazeboSimSystem',
    )
    urdf_xml = urdf_xml.replace(
        'filename="libgazebo_ros2_control.so" name="gazebo_ros2_control"',
        'filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin"',
    )
    urdf_xml = re.sub(r'\s*<robot_param_node>.*?</robot_param_node>\s*', '', urdf_xml)
    urdf_xml = re.sub(
        r'<parameters>\s*\$\(find [^)]+\)/config/ros2_controllers\.yaml\s*</parameters>',
        f'<parameters>{controllers_yaml}</parameters>',
        urdf_xml,
    )
    return urdf_xml


def generate_launch_description():
    name = os.getenv('DOBOT_TYPE', 'cr5')
    robot_name_in_model = f'{name}_robot'
    package_name = 'cra_description'
    urdf_name = f'{name}_robot.xacro'
    moveit_package = f'{name}_moveit'

    cra_description_share = get_package_share_directory(package_name)
    controllers_yaml = os.path.join(
        get_package_share_directory(moveit_package),
        'config',
        'ros2_controllers.yaml',
    )

    xacro_file = os.path.join(cra_description_share, 'urdf', urdf_name)
    doc = xacro.parse(open(xacro_file))
    # The CR5AF's mount (base height above the floor, the cylinder under it) from the environment, as
    # DOBOT_TYPE: jabuka's apple_picking sim.launch.py sets them from its cell layout.
    mount = {arg: os.environ[env] for arg, env in (('mount_z', 'DOBOT_MOUNT_Z'),
                                                   ('stand_height', 'DOBOT_STAND_HEIGHT'),
                                                   ('stand_radius', 'DOBOT_STAND_RADIUS'))
             if name == 'cr5af' and os.environ.get(env)}
    xacro.process_doc(doc, mappings=mount)
    robot_description_config = convert_urdf_for_gz_sim(doc.toxml(), controllers_yaml)
    robot_description = {'robot_description': robot_description_config}

    world_file = os.path.join(
        get_package_share_directory('dobot_gazebo'),
        'worlds',
        'cr.sdf',
    )

    # gui:=false runs the Gazebo server only (no 3D window; saves about one core).
    gui = LaunchConfiguration('gui')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={
            'gz_args': ['-r -v 4 ', PythonExpression(["'' if '", gui, "'.lower() in ('true', '1') else '-s '"]),
                        world_file],
        }.items(),
    )

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}, robot_description],
        remappings=[('/joint_states', '/rsp_joint_states')],
    )

    # No static world -> base_link here: robot_state_publisher already publishes
    # world -> dummy_link (+3 cm) -> base_link from the model, and a second parent made
    # TF readers see base_link (and the arm) 3 cm too low, depending on which came last.

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', robot_name_in_model,
            '-allow_renaming', 'true',
        ],
        output='screen',
    )

    # Gazebo publishes its clock after every physics step (1 kHz). Forwarding all
    # of them makes every use_sim_time node wake up 1000 times per simulated
    # second; clock_rate:=N forwards N per simulated second (0 = every step).
    clock_rate = LaunchConfiguration('clock_rate')
    every_step = PythonExpression(['float(', clock_rate, ') <= 0'])
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
        condition=IfCondition(every_step),
    )
    clock_bridge_throttled = Node(
        package='dobot_gazebo',
        executable='clock_bridge',
        parameters=[{'rate': clock_rate, 'use_sim_time': False}],
        output='screen',
        condition=UnlessCondition(every_step),
    )

    load_joint_state_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    load_joint_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[f'{name}_group_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    close_evt1 = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_joint_state_controller],
        )
    )
    close_evt2 = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_state_controller,
            on_exit=[load_joint_trajectory_controller],
        )
    )

    urdf_path = str(get_package_share_path('dobot_rviz') / f'urdf/{name}_robot.urdf')
    joint_state_relay_node = Node(
        package='dobot_rviz',
        executable='joint_state_relay.py',
        arguments=[urdf_path],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world_file',
            default_value=world_file,
            description='Gazebo Sim world SDF file',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Open the Gazebo window (false = server only, saves about one core)',
        ),
        DeclareLaunchArgument(
            'clock_rate',
            default_value='100',
            description='ROS /clock messages per second of sim time (0 = every physics step)',
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.path.dirname(cra_description_share),
        ),
        SetParameter(name='use_sim_time', value=True),
        gz_sim,
        clock_bridge,
        clock_bridge_throttled,
        node_robot_state_publisher,
        joint_state_relay_node,
        spawn_entity,
        close_evt1,
        close_evt2,
    ])
