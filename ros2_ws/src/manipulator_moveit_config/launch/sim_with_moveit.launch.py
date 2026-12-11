from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # gabungkan headless Gazebo Fortress + MoveIt 2 dalam satu perintah launch
    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("manipulator_gazebo"), "launch", "gazebo_sim.launch.py"])
        )
    )

    # tunda move_group 5 detik agar robot, /clock, dan ros2_control controllers sudah aktif duluan
    move_group_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("manipulator_moveit_config"),
                        "launch",
                        "move_group.launch.py",
                    ])
                ),
                launch_arguments={"use_sim_time": "true"}.items(),
            )
        ],
    )

    return LaunchDescription([gz_launch, move_group_launch])
