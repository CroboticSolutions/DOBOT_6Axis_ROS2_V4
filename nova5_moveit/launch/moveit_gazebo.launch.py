import os

import xacro
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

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
from moveit_configs_utils.launch_utils import (
    add_debuggable_node,
    DeclareBooleanLaunchArg,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("nova5_robot", package_name="nova5_moveit").to_moveit_configs()

    ld = LaunchDescription()

    # Gazebo Sim: physics for the arm (gz_ros2_control), gripper stays mock/kinematic
    my_generate_gazebo_launch(ld, moveit_config)
    # MoveIt planning (reads /joint_states published by Gazebo's controller_manager)
    my_generate_move_group_launch(ld, moveit_config)
    # RViz
    my_generate_moveit_rviz_launch(ld, moveit_config)

    return ld


def my_generate_gazebo_launch(ld, moveit_config):
    """Spawn the gripper-equipped nova5 into Gazebo Sim and bring up its controllers."""
    world_file = os.path.join(
        get_package_share_directory('dobot_gazebo'), 'worlds', 'cr.sdf'
    )

    # The arm meshes come from dobot_rviz's URDF (package://dobot_rviz/meshes/...). Gazebo's
    # URDF->SDF conversion turns package:// URIs into model://<package>/..., which it then
    # resolves by searching GZ_SIM_RESOURCE_PATH for a directory containing that package name
    # (e.g. .../share/dobot_rviz/meshes/...) - so this must point at share's parent, not at
    # cra_description (whose meshes aren't referenced at all through this xacro chain).
    dobot_rviz_share = get_package_share_directory('dobot_rviz')
    robotiq_description_share = get_package_share_directory('robotiq_description')

    # Same xacro as the mock-hardware config, but with sim_gazebo:=true so both the arm's
    # and the gripper's <ros2_control> hardware plugins are the gz_ros2_control ones (mixing
    # mock_components/GenericSystem with a real Gazebo-driven component in one
    # controller_manager makes activation fail), and the model carries the <gazebo><plugin>
    # tag Gazebo Sim needs to start its own controller_manager.
    xacro_file = str(moveit_config.package_path / 'config' / 'nova5_robot.urdf.xacro')
    robot_description_config = xacro.process_file(
        xacro_file,
        mappings={
            'initial_positions_file': str(
                moveit_config.package_path / 'config' / 'initial_positions.yaml'
            ),
            'sim_gazebo': 'true',
            'gripper_use_fake_hardware': 'false',
        },
    )
    robot_description_xml = robot_description_config.toxml()
    # robotiq_description's ros2_control macro still names the older Ignition plugin;
    # translate it to the gz_ros2_control class actually installed on this system.
    robot_description_xml = robot_description_xml.replace(
        'ign_ros2_control/IgnitionSystem', 'gz_ros2_control/GazeboSimSystem',
    )
    robot_description = {'robot_description': robot_description_xml}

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
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'nova5_robot',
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

    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    load_arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['nova5_group_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    load_gripper_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    ld.add_action(DeclareLaunchArgument(
        'world_file', default_value=world_file, description='Gazebo Sim world SDF file',
    ))
    ld.add_action(SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(dobot_rviz_share) + ':' + os.path.dirname(robotiq_description_share),
    ))
    ld.add_action(SetParameter(name='use_sim_time', value=True))
    ld.add_action(gz_sim)
    ld.add_action(clock_bridge)
    ld.add_action(node_robot_state_publisher)
    ld.add_action(spawn_entity)
    ld.add_action(RegisterEventHandler(
        event_handler=OnProcessExit(target_action=spawn_entity, on_exit=[load_joint_state_broadcaster]),
    ))
    ld.add_action(RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[load_arm_controller, load_gripper_controller],
        ),
    ))
    return ld


def my_generate_move_group_launch(ld, moveit_config):

    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    ld.add_action(
        DeclareBooleanLaunchArg("allow_trajectory_execution", default_value=True)
    )
    ld.add_action(
        DeclareBooleanLaunchArg("publish_monitored_planning_scene", default_value=True)
    )
    # load non-default MoveGroup capabilities (space separated)
    ld.add_action(DeclareLaunchArgument("capabilities", default_value=""))
    # inhibit these default MoveGroup capabilities (space separated)
    ld.add_action(DeclareLaunchArgument("disable_capabilities", default_value=""))

    # do not copy dynamics information from /joint_states to internal robot monitoring
    # default to false, because almost nothing in move_group relies on this information
    ld.add_action(DeclareBooleanLaunchArg("monitor_dynamics", default_value=False))

    should_publish = LaunchConfiguration("publish_monitored_planning_scene")

    move_group_configuration = {
        "publish_robot_description_semantic": True,
        "allow_trajectory_execution": LaunchConfiguration("allow_trajectory_execution"),
        # Note: Wrapping the following values is necessary so that the parameter value can be the empty string
        "capabilities": ParameterValue(
            LaunchConfiguration("capabilities"), value_type=str
        ),
        "disable_capabilities": ParameterValue(
            LaunchConfiguration("disable_capabilities"), value_type=str
        ),
        # Publish the planning scene of the physical robot so that rviz plugin can know actual robot
        "publish_planning_scene": should_publish,
        "publish_geometry_updates": should_publish,
        "publish_state_updates": should_publish,
        "publish_transforms_updates": should_publish,
        "monitor_dynamics": False,
    }

    move_group_params = [
        moveit_config.to_dict(),
        move_group_configuration,
    ]
    move_group_params.append({"use_sim_time": True})

    add_debuggable_node(
        ld,
        package="moveit_ros_move_group",
        executable="move_group",
        commands_file=str(moveit_config.package_path / "launch" / "gdb_settings.gdb"),
        output="screen",
        parameters=move_group_params,
        extra_debug_args=["--debug"],
        # Set the display variable, in case OpenGL code is used internally
        additional_env={"DISPLAY": os.environ.get("DISPLAY", ":0")},
    )
    return ld

def my_generate_moveit_rviz_launch(ld, moveit_config):
    """Launch file for rviz"""

    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    ld.add_action(
        DeclareLaunchArgument(
            "rviz_config",
            default_value=str(moveit_config.package_path / "config/moveit.rviz"),
        )
    )

    rviz_parameters = [
        moveit_config.planning_pipelines,
        moveit_config.robot_description_kinematics,
    ]
    rviz_parameters.append({"use_sim_time": True})

    add_debuggable_node(
        ld,
        package="rviz2",
        executable="rviz2",
        output="log",
        respawn=False,
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=rviz_parameters,
    )

    return ld
