from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc_share = FindPackageShare("manipulator_description")
    gz_share = FindPackageShare("manipulator_gazebo")
    ros_gz_sim_share = FindPackageShare("ros_gz_sim")

    world_file = PathJoinSubstitution([gz_share, "worlds", "tabletop_world.sdf"])
    bridge_config = PathJoinSubstitution([gz_share, "config", "ros_gz_bridge.yaml"])
    xacro_file = PathJoinSubstitution([desc_share, "urdf", "manipulator.urdf.xacro"])
    controllers_file = PathJoinSubstitution([desc_share, "config", "controllers.yaml"])

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="true",
        description="jalankan Gazebo Fortress tanpa GUI untuk hemat VRAM",
    )

    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ", xacro_file,
            " controllers_file:=", controllers_file,
        ]),
        value_type=str,
    )

    # -s = server only, -r = langsung run, --headless-rendering = aktifkan EGL untuk sensor kamera
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim_share, "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": ["-s -r --headless-rendering ", world_file],
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "ur5e_robotiq",
            "-topic", "/robot_description",
            "-allow_renaming", "false",
        ],
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[{
            "config_file": bridge_config,
            "use_sim_time": True,
        }],
    )

    # spawner controller dijalankan berurutan setelah robot ter-spawn agar controller_manager sudah aktif
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["arm_controller", "--controller-manager", "/controller_manager"],
    )

    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager"],
    )

    scene_reset_node = Node(
        package="manipulator_gazebo",
        executable="scene_reset_node.py",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    load_jsb_after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[jsb_spawner])
    )

    load_controllers_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=jsb_spawner, on_exit=[arm_spawner, gripper_spawner])
    )

    return LaunchDescription([
        headless_arg,
        gz_sim,
        robot_state_publisher,
        gz_bridge,
        spawn_robot,
        load_jsb_after_spawn,
        load_controllers_after_jsb,
        scene_reset_node,
    ])
