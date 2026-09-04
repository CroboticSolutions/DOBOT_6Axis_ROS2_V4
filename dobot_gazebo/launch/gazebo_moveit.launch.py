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
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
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
    xacro.process_doc(doc)
    robot_description_config = convert_urdf_for_gz_sim(doc.toxml(), controllers_yaml)
    robot_description = {'robot_description': robot_description_config}

    world_file = os.path.join(
        get_package_share_directory('dobot_gazebo'),
        'worlds',
        'cr.sdf',
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={
            'gz_args': ['-r -v 4 ', world_file],
            'gz_version': '6',
        }.items(),
    )

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}, robot_description],
        remappings=[('/joint_states', '/rsp_joint_states')],
    )

    world_to_base_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': True}],
        output='log',
    )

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

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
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
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.path.dirname(cra_description_share),
        ),
        SetParameter(name='use_sim_time', value=True),
        gz_sim,
        clock_bridge,
        node_robot_state_publisher,
        world_to_base_tf,
        joint_state_relay_node,
        spawn_entity,
        close_evt1,
        close_evt2,
    ])
