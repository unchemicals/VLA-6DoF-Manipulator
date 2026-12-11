import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def load_yaml(package_name: str, relative_path: str) -> dict:
    full_path = os.path.join(get_package_share_directory(package_name), relative_path)
    with open(full_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_text(package_name: str, relative_path: str) -> str:
    full_path = os.path.join(get_package_share_directory(package_name), relative_path)
    with open(full_path, "r", encoding="utf-8") as f:
        return f.read()


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="true")

    desc_share = FindPackageShare("manipulator_description")
    xacro_file = PathJoinSubstitution([desc_share, "urdf", "manipulator.urdf.xacro"])
    controllers_file = PathJoinSubstitution([desc_share, "config", "controllers.yaml"])

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                FindExecutable(name="xacro"), " ", xacro_file,
                " controllers_file:=", controllers_file,
            ]),
            value_type=str,
        )
    }

    robot_description_semantic = {
        "robot_description_semantic": load_text("manipulator_moveit_config", "config/manipulator.srdf")
    }

    kinematics_yaml = load_yaml("manipulator_moveit_config", "config/kinematics.yaml")
    robot_description_kinematics = {"robot_description_kinematics": kinematics_yaml}

    joint_limits_yaml = load_yaml("manipulator_moveit_config", "config/joint_limits.yaml")
    pilz_limits_yaml = load_yaml("manipulator_moveit_config", "config/pilz_cartesian_limits.yaml")
    joint_limits_yaml.update(pilz_limits_yaml)
    robot_description_planning = {"robot_description_planning": joint_limits_yaml}

    # aktifkan dua pipeline sekaligus: OMPL untuk transit bebas benturan & Pilz untuk gerak LIN presisi
    ompl_yaml = load_yaml("manipulator_moveit_config", "config/ompl_planning.yaml")
    planning_pipelines_config = {
        "planning_pipelines": ["ompl", "pilz_industrial_motion_planner"],
        "default_planning_pipeline": "ompl",
        "ompl": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": (
                "default_planner_request_adapters/AddTimeOptimalParameterization "
                "default_planner_request_adapters/FixWorkspaceBounds "
                "default_planner_request_adapters/FixStartStateBounds "
                "default_planner_request_adapters/FixStartStateCollision "
                "default_planner_request_adapters/FixStartStatePathConstraints"
            ),
            "start_state_max_bounds_error": 0.1,
            **ompl_yaml,
        },
        "pilz_industrial_motion_planner": {
            "planning_plugin": "pilz_industrial_motion_planner/CommandPlanner",
            "request_adapters": "",
            "default_planner_config": "PTP",
        },
    }

    controllers_yaml = load_yaml("manipulator_moveit_config", "config/moveit_controllers.yaml")
    moveit_controllers = {
        "moveit_simple_controller_manager": controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

    # margin durasi dibuat cukup longgar supaya eksekusi tidak di-abort kalau RTF simulasi turun sesaat
    trajectory_execution = {
        "moveit_manage_controllers": False,
        "trajectory_execution.allowed_execution_duration_scaling": 2.5,
        "trajectory_execution.allowed_goal_duration_margin": 2.0,
        "trajectory_execution.allowed_start_tolerance": 0.02,
        "trajectory_execution.execution_duration_monitoring": False,
    }

    planning_scene_monitor = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            {"publish_robot_description_semantic": True},
            robot_description_kinematics,
            robot_description_planning,
            planning_pipelines_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription([use_sim_time_arg, move_group_node])
