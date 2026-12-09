import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    EmitEvent,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    if (
        os.environ.get("ROS_DOMAIN_ID") != "77"
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or os.environ.get("TURTLEBOT3_MODEL") != "burger"
    ):
        raise RuntimeError("Activate NavFailureLab environment first.")

    tb3 = get_package_share_directory("turtlebot3_gazebo")
    gazebo = get_package_share_directory("gazebo_ros")

    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    seed = LaunchConfiguration("seed")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    yaw = LaunchConfiguration("yaw")

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo, "launch", "gzserver.launch.py")
        ),
        launch_arguments={
            "world": world,
            "seed": seed,
            "server_required": "true",
        }.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo, "launch", "gzclient.launch.py")
        ),
        condition=IfCondition(gui),
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                tb3, "launch", "robot_state_publisher.launch.py"
            )
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        output="screen",
        arguments=[
            "-entity", "burger",
            "-file", os.path.join(
                tb3, "models", "turtlebot3_burger", "model.sdf"
            ),
            "-x", x,
            "-y", y,
            "-z", "0.01",
            "-Y", yaw,
            "-timeout", "120",
        ],
    )

    def on_spawn_exit(event, context):
        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(reason="Robot spawn failed")
                )
            ]
        return []

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=os.path.join(
                tb3, "worlds", "turtlebot3_world.world"
            ),
        ),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("seed", default_value="42"),
        DeclareLaunchArgument("x", default_value="-2.0"),
        DeclareLaunchArgument("y", default_value="-0.5"),
        DeclareLaunchArgument("yaw", default_value="0.0"),

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn,
                on_exit=on_spawn_exit,
            )
        ),

        gzserver,
        gzclient,
        robot_state_publisher,
        spawn,
    ])
