from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from os.path import join
import os
import xacro

def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_ros_gz_rbot = get_package_share_directory('agribot_description')
    bringup_share = get_package_share_directory('agribot_bringup')

    robot_description_file = os.path.join(pkg_ros_gz_rbot, 'urdf/robots', 'agribot.urdf.xacro')
    ros_gz_bridge_config = os.path.join(bringup_share, 'config', 'ros_gz_bridge_gazebo.yaml')

    robot_description_config = xacro.process_file(robot_description_file)
    robot_description = {'robot_description': robot_description_config.toxml()}
    use_sim_time = {"use_sim_time": True}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-r -v 4 empty.sdf"}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, use_sim_time],
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': ros_gz_bridge_config}, use_sim_time],
        output='screen'
    )

    # 1) Spawn robot (process exits when done)
    spawn_robot = ExecuteProcess(
        cmd=[
            "ros2", "run", "ros_gz_sim", "create",
            "-topic", "/robot_description",
            "-name", "agribot",
            "-allow_renaming", "false",
            "-x", "0.0", "-y", "0.0", "-z", "0.32", "-Y", "0.0",
        ],
        output="screen"
    )

    # 2) Spawn controllers only AFTER spawn_robot finishes
    spawn_joint_state = ExecuteProcess(
        cmd=["ros2", "run", "controller_manager", "spawner",
             "joint_state_broadcaster", "--controller-manager", "/controller_manager","--wait"],
        output="screen",
    )

    spawn_diff_drive = ExecuteProcess(
        cmd=["ros2", "run", "controller_manager", "spawner",
             "diff_drive_controller", "--controller-manager", "/controller_manager",],
        output="screen",
    )

    controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[spawn_joint_state, spawn_diff_drive],
        )
    )
    # Jazzy diff_drive_controller only accepts TwistStamped on ~/cmd_vel.
    # Relay the plain Twist /cmd_vel used by all Agribot nodes (same as on hardware).
    twist_stamper = Node(
        package='twist_stamper',
        executable='twist_stamper',
        name='twist_stamper',
        output='screen',
        parameters=[use_sim_time, {'frame_id': 'base_footprint'}],
        remappings=[
            ('/cmd_vel_in', '/cmd_vel'),
            ('/cmd_vel_out', '/diff_drive_controller/cmd_vel'),
        ],
    )
    # No EKF in simulation: diff_drive_controller already publishes odom and the
    # odom -> base_footprint TF, and ekf.yaml expects /wheel/odometry from tick_to_odom.
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[os.path.join(bringup_share, 'config', 'slam.yaml')],
    )

    # --- Lifecycle management for SLAM Toolbox ---
    configure_slam = ExecuteProcess(
        cmd=["ros2", "lifecycle", "set", "/slam_toolbox", "configure"],
        output="screen"
    )

    activate_slam = ExecuteProcess(
        cmd=["ros2", "lifecycle", "set", "/slam_toolbox", "activate"],
        output="screen"
    )

    # Delay configure to ensure SLAM toolbox is up and listening
    delay_configure = TimerAction(
        period=3.0,
        actions=[configure_slam]
    )

    # Run activate immediately after configure finishes
    activate_after_configure = RegisterEventHandler(
        OnProcessExit(
            target_action=configure_slam,
            on_exit=[activate_slam],
        )
    )

    return LaunchDescription([
        gazebo,
        ros_gz_bridge,
        robot_state_publisher,
        spawn_robot,
        controllers_after_spawn,
        twist_stamper,
        slam_node,
        delay_configure,
        activate_after_configure,
    ])
