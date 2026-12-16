from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown, matches_action
from launch.events.process import ShutdownProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from webots_ros2_driver.wait_for_controller_connection import (
    WaitForControllerConnection,
)
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    package = Path(get_package_share_directory("nav_practice"))
    clock = {"use_sim_time": True}
    gui = LaunchConfiguration("gui")
    webots = WebotsLauncher(
        world=str(package / "worlds/digits.wbt"),
        mode=LaunchConfiguration("mode"),
        gui=gui,
    )
    supervisor = WebotsController(
        robot_name="ground_truth_supervisor",
        parameters=[
            {
                **clock,
                "robot_description": str(package / "urdf/ground_truth_supervisor.urdf"),
            }
        ],
    )
    robot = WebotsController(
        robot_name="TurtleBot3Burger",
        parameters=[
            {
                **clock,
                "robot_description": str(package / "urdf/turtlebot_webots.urdf"),
                "set_robot_state_publisher": True,
            },
            str(package / "config/ros2control.yaml"),
        ],
        remappings=[
            ("/diffdrive_controller/cmd_vel", "/cmd_vel"),
            ("/diffdrive_controller/odom", "/odom"),
        ],
    )
    state = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                **clock,
                "robot_description": '<robot name="burger"><link name="base_link"/></robot>',
            }
        ],
    )
    controllers = WaitForControllerConnection(
        target_driver=robot,
        nodes_to_start=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[name, "--controller-manager-timeout", "50"],
            )
            for name in ("diffdrive_controller", "joint_state_broadcaster")
        ],
    )

    config = ParameterFile(str(package / "config/nav2.yaml"), allow_substs=True)
    servers = {
        "map_server": "nav2_map_server",
        "amcl": "nav2_amcl",
        "controller_server": "nav2_controller",
        "planner_server": "nav2_planner",
        "behavior_server": "nav2_behaviors",
        "bt_navigator": "nav2_bt_navigator",
    }
    navigation = []
    for name, ros_package in servers.items():
        params = [config, clock]
        if name == "map_server":
            params.append({"yaml_filename": str(package / "maps/digits.yaml")})
        navigation.append(
            Node(package=ros_package, executable=name, name=name, parameters=params)
        )

    manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        parameters=[clock, {"autostart": True, "node_names": list(servers)}],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(package / "rviz/nav.rviz")],
        parameters=[clock],
        condition=IfCondition(gui),
    )
    drive = Node(
        package="nav_practice",
        executable="drive",
        output="screen",
        parameters=[
            clock,
            {
                "output": LaunchConfiguration("output"),
                "delay": LaunchConfiguration("delay"),
            },
        ],
    )
    stop = RegisterEventHandler(
        OnProcessExit(
            target_action=drive,
            on_exit=[
                # Close RViz before stopping the publishers and the simulator.
                EmitEvent(event=ShutdownProcess(process_matcher=matches_action(rviz))),
                TimerAction(
                    period=1.5,
                    actions=[EmitEvent(event=Shutdown(reason="Experiment finished"))],
                ),
            ],
        )
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument(
                "mode", default_value="realtime", choices=["fast", "realtime"]
            ),
            DeclareLaunchArgument("output", default_value="auto"),
            DeclareLaunchArgument("delay", default_value="0"),
            stop,
            state,
            controllers,
            webots,
            supervisor,
            robot,
            *navigation,
            manager,
            rviz,
            drive,
        ]
    )
