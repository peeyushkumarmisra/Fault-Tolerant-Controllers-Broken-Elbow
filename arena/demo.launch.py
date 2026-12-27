"""
demo.launch.py
What:  Starts one run in Gazebo: ten arms, one of them alive.
Core:  none
Shell: start, generate_launch_description

ros2 launch broken_elbow demo.launch.py controller:=smc scenario:=elbow_failure snap:=centre
With the window open, Gazebo draws the yardsticks and the real paths, and pauses at the end.
"""

import sys
import tempfile
from pathlib import Path

import xacro
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# the installed file is a link, so this finds the project folder
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from arena.places import arm_places  # noqa: E402
from arena.quick_sim import CONTROLLERS, PYTHON_CONTROLLERS, SCENARIOS, SNAPS  # noqa: E402
from arena.trail import ELBOW_COLOUR, HAND_COLOUR, plot_3d_block  # noqa: E402
from controllers.shared.arm import ARM_FILE, PARAMS_FILE, load_params, load_urdf  # noqa: E402

MOTORS_FAILED = (
    "The motors did not start, so the run is stopped. Most often an old Gazebo is still "
    "running: close it with  pkill -f 'gz sim'  and launch again."
)


def start(context):
    """
    Purpose:    Builds the world and the ten arms for the chosen case.
    Input:      context, with the launch arguments.
    Output:     list of everything to start.
    Complexity: O(arms).
    Hazards:    The order matters: first the arm, then its motors, then referee and controller.
    """
    choice = {
        name: LaunchConfiguration(name).perform(context)
        for name in ("controller", "scenario", "snap", "window", "trace")
    }
    window = choice["window"] == "true"
    trace = window and choice["trace"] == "true"
    numbers = {"params_file": str(PARAMS_FILE)}
    world = Path(tempfile.mkdtemp()) / "arena.sdf"
    world.write_text(
        xacro.process_file(str(ROOT / "arena" / "arena.sdf.xacro"), mappings=numbers).toxml()
    )
    flags = "-r" if window else "-r -s"

    # every controller owns one corner of the decagon
    live = CONTROLLERS.index(choice["controller"])
    live_name = f"arm{live + 1}_{choice['controller']}"
    if trace:
        # Gazebo's own Plot 3D draws the real paths: red hand, orange elbow
        reach = load_params()["fixed"]["arm"]["link2_length_m"]
        gui = world.parent / "gui.config"
        gui.write_text(
            (ROOT / "arena" / "gui.config").read_text()
            + plot_3d_block("Hand path", f"{live_name}::link2", reach, HAND_COLOUR)
            + plot_3d_block("Elbow path", f"{live_name}::link2", 0.0, ELBOW_COLOUR)
        )
        flags += f" --gui-config {gui}"
    spawn, live_urdf = [], ""
    for number, place in enumerate(arm_places(load_params(), live)):
        options = numbers | {name: str(value).lower() for name, value in place.items()}
        if place["live"]:
            options |= {
                "gazebo": "true",
                "motors_file": str(ROOT / "arena" / "motors.yaml"),
                "heavy": str(choice["scenario"] == "heavy_load").lower(),
            }
        urdf = xacro.process_file(str(ARM_FILE), mappings=options).toxml()
        live_urdf = urdf if place["live"] else live_urdf
        name = f"arm{number + 1}_{CONTROLLERS[number]}"
        spawn.append(
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-string", urdf, "-name", name],
            )
        )

    sim_time = {"use_sim_time": True}
    # the controller only knows the normal arm, never the hidden weight
    shared = {
        "params_file": str(PARAMS_FILE),
        "robot_description": load_urdf(),
        "controller": choice["controller"],
    } | sim_time
    program = "python_node.py" if choice["controller"] in PYTHON_CONTROLLERS else "controller_node"
    # after a rescue, print the expected stray and the one just measured, side by side
    check = [
        ExecuteProcess(
            cmd=[
                sys.executable, "-m", "evaluation.check",
                "--controller", choice["controller"], "--snap", choice["snap"],
            ],
            cwd=str(ROOT),
            output="screen",
            on_exit=None if window else Shutdown(),
        )
    ] if choice["scenario"] == "elbow_failure" else []  # fmt: skip
    referee = Node(
        package="broken_elbow",
        executable="referee_node",
        output="screen",
        parameters=[
            shared
            | {
                "scenario": choice["scenario"],
                "snap": choice["snap"],
                "results": str(ROOT / "results"),
            }
        ],
        # with a window, freeze the world at the end so the paths can be looked at
        on_exit=(
            [
                *check,
                ExecuteProcess(
                    cmd=[
                    "gz", "service", "-s", "/world/arena/control",
                    "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "3000", "--req", "pause: true",
                ]  # fmt: skip
                ),
                LogInfo(msg="Run over. Gazebo is paused so you can look. Ctrl+C to close."),
            ]
            if window
            else check or Shutdown()
        ),
    )
    controller = Node(
        package="broken_elbow", executable=program, output="screen", parameters=[shared]
    )
    trail = Node(
        package="broken_elbow",
        executable="trail_node.py",
        parameters=[{"controller": choice["controller"], "params_file": str(PARAMS_FILE)}],
    )
    motors = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "torque"],
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
            ),
            launch_arguments={"gz_args": f"{flags} {world}"}.items(),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": live_urdf} | sim_time],
        ),
        *spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn[live], on_exit=[motors])),
        RegisterEventHandler(
            OnProcessExit(
                target_action=motors,
                on_exit=lambda event, _: (
                    [referee, controller]
                    if event.returncode == 0
                    else [LogInfo(msg=MOTORS_FAILED), Shutdown(reason="motors did not start")]
                ),
            )
        ),
        *([trail] if trace else []),
    ]


def generate_launch_description():
    """
    Purpose:    The choices you can make on the command line.
    Input:      None.
    Output:     LaunchDescription.
    Complexity: O(1).
    Hazards:    None.
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument("controller", choices=list(CONTROLLERS)),
            DeclareLaunchArgument(
                "scenario", default_value="elbow_failure", choices=list(SCENARIOS)
            ),
            DeclareLaunchArgument("snap", default_value="centre", choices=list(SNAPS)),
            DeclareLaunchArgument("window", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("trace", default_value="true", choices=["true", "false"]),
            OpaqueFunction(function=start),
        ]
    )
