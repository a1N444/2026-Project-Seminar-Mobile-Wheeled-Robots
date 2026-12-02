import atexit
import shutil
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import (
    WaitForControllerConnection,
)
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

from slam_practice.circle_motion import RECORDER_NAME

EXPERIMENTS = {
    "standard_0": ("standard", 0),
    "standard_002": ("standard", 0.02),
    "standard_01": ("standard", 0.1),
    "tuned_0": ("tuned", 0),
}


def world_for_run(package, noise):
    temp = tempfile.TemporaryDirectory(prefix="practice-05-")
    atexit.register(temp.cleanup)
    folder = Path(temp.name)
    shutil.copytree(package / "protos", folder / "protos")
    world = folder / "worlds" / "digits.wbt"
    world.parent.mkdir()
    template = (package / "worlds" / world.name).read_text(encoding="utf-8")
    world.write_text(
        template.replace("encoderNoise 0", f"encoderNoise {noise}", 1),
        encoding="utf-8",
    )
    return str(world)


def start_experiment(context):
    experiment = LaunchConfiguration("experiment").perform(context)
    config, noise = EXPERIMENTS[experiment]
    bag = Path(LaunchConfiguration("bags_dir").perform(context)).resolve() / experiment
    if bag.exists():
        raise RuntimeError(f"Bag already exists: {bag}. Choose another bags_dir.")
    bag.parent.mkdir(parents=True, exist_ok=True)
    package = Path(get_package_share_directory("slam_practice"))
    slam_launch = Path(get_package_share_directory("slam_toolbox")) / "launch"
    simulation_time = {"use_sim_time": True}
    port = LaunchConfiguration("port")
    webots = WebotsLauncher(
        world=world_for_run(package, noise),
        mode=LaunchConfiguration("mode"),
        gui=LaunchConfiguration("gui"),
        port=port.perform(context),
    )

    robot = WebotsController(
        robot_name="TurtleBot3Burger",
        port=port,
        parameters=[
            {
                **simulation_time,
                "robot_description": str(package / "urdf" / "turtlebot_webots.urdf"),
                "set_robot_state_publisher": True,
            },
            str(package / "config" / "ros2control.yaml"),
        ],
        remappings=[
            ("/diffdrive_controller/cmd_vel", "/cmd_vel"),
            ("/diffdrive_controller/odom", "/odom"),
        ],
    )
    supervisor = WebotsController(
        robot_name="ground_truth_supervisor",
        port=port,
        parameters=[
            {
                **simulation_time,
                "robot_description": str(
                    package / "urdf" / "ground_truth_supervisor.urdf"
                ),
            }
        ],
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                **simulation_time,
                "robot_description": '<robot name="turtlebot"><link name="base_link"/></robot>',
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
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam_launch / "online_async_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "slam_params_file": str(package / "config" / f"slam_{config}.yaml"),
        }.items(),
    )
    recorder = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "record",
            "--use-sim-time",
            "--disable-keyboard-controls",
            "--node-name",
            RECORDER_NAME,
            "--storage",
            "mcap",
            "--storage-preset-profile",
            "zstd_fast",
            "--output",
            str(bag),
            "--topics",
            "/clock",
            "/tf",
            "/map",
            "--custom-data",
            f"experiment={experiment}",
            f"encoder_noise={noise}",
            f"slam_config={config}",
        ],
        output="screen",
    )
    motion = Node(
        package="slam_practice",
        executable="circle_motion",
        parameters=[simulation_time],
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(package / "rviz" / "config.rviz")],
        parameters=[simulation_time],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    stop_handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=action,
                on_exit=lambda event, context, reason=reason: (
                    []
                    if context.is_shutdown
                    else [EmitEvent(event=Shutdown(reason=reason))]
                ),
            )
        )
        for action, reason in (
            (motion, "Circle motion finished"),
            (recorder, "Bag recorder stopped"),
            (webots, "Webots stopped"),
        )
    ]
    return [
        *stop_handlers,
        recorder,
        state_publisher,
        controllers,
        webots,
        supervisor,
        robot,
        slam,
        motion,
        rviz,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "experiment", default_value="standard_0", choices=list(EXPERIMENTS)
            ),
            DeclareLaunchArgument("bags_dir", default_value="bags"),
            DeclareLaunchArgument(
                "mode", default_value="realtime", choices=["realtime", "fast"]
            ),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("port", default_value="1234"),
            OpaqueFunction(function=start_experiment),
        ]
    )
