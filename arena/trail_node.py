#!/usr/bin/env python3
"""
trail_node.py
What:  Draws the yardsticks into the Gazebo window: the wanted figure 8 at the start, and at the
       snap the yellow tube the dead link should slide back along. Drawing only; it changes
       nothing in the run.
Core:  none; the shapes live in arena/trail.py
Shell: Painter, TrailNode, main
"""

import queue
import subprocess
import sys
import threading
import time as clock
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

# the installed file is a link, so this finds the project folder
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from arena.places import arm_places  # noqa: E402
from arena.quick_sim import CONTROLLERS, JOINTS  # noqa: E402
from arena.trail import (  # noqa: E402
    OLD_LINE_COLOUR,
    TUBE_DIAMETER_M,
    WANTED_COLOUR,
    line_marker,
    marker_list,
    old_line,
    to_world,
    tube_marker,
)
from controllers.shared.arm import Arm, load_params, load_urdf  # noqa: E402
from controllers.shared.bridge import Run  # noqa: E402

# the window may still be opening, so keep asking for this long
PATIENCE_S = 60.0
ASK_EVERY_S = 2.0
# figure 8 drawn from points this far apart in time
SAMPLE_S = 0.02


class Painter:
    """Sends drawings to Gazebo one by one, in the background, so ROS never waits for it."""

    def __init__(self, logger):
        """
        Purpose:    Starts the background sender.
        Input:      logger, the node's logger.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.logger = logger
        self.waiting = queue.Queue()
        threading.Thread(target=self._send_all, daemon=True).start()

    def draw(self, what: str, markers: list[str]):
        """Purpose: queues markers for drawing. what, a short name for the log."""
        self.waiting.put((what, marker_list(markers)))

    def _send_all(self):
        """
        Purpose:    Sends each queued drawing with the gz command line tool.
        Input:      None.
        Output:     None.
        Complexity: One process per try.
        Hazards:    Gives up quietly on a drawing after PATIENCE_S; the run goes on.
        """
        while True:
            what, request = self.waiting.get()
            command = [
                "gz", "service", "-s", "/marker_array",
                "--reqtype", "gz.msgs.Marker_V", "--reptype", "gz.msgs.Boolean",
                "--timeout", "2000", "--req", request,
            ]  # fmt: skip
            give_up = clock.monotonic() + PATIENCE_S
            while True:
                try:
                    answer = subprocess.run(command, capture_output=True, text=True, timeout=10)
                except (FileNotFoundError, subprocess.TimeoutExpired) as error:
                    answer = subprocess.CompletedProcess(command, 1, "", str(error))
                if answer.returncode == 0 and "true" in answer.stdout:
                    self.logger.info(f"drawn in Gazebo: {what}")
                    break
                if clock.monotonic() > give_up:
                    self.logger.warning(f"could not draw {what}: {answer.stderr.strip()}")
                    break
                clock.sleep(ASK_EVERY_S)


class TrailNode(Node):
    """Watches the live arm and draws what it should do."""

    def __init__(self):
        """
        Purpose:    Draws the wanted figure 8 and waits for the snap.
        Input:      ROS parameters: controller, params_file.
        Output:     None.
        Complexity: O(run length / SAMPLE_S) for the figure 8.
        Hazards:    ValueError for an unknown controller.
        """
        super().__init__("trail")
        name = self.declare_parameter("controller", "").value
        params_path = self.declare_parameter("params_file", "").value
        self.params = load_params(params_path)
        self.arm = Arm(self.params, load_urdf(params_path))
        self.place = arm_places(self.params, CONTROLLERS.index(name))[CONTROLLERS.index(name)]
        self.safe_radius = self.params["fixed"]["scoring"]["safe_radius_m"]
        self.q, self.drawn = None, False
        self.painter = Painter(self.get_logger())

        rules = Run("none", params_path, "")
        times = np.arange(0.0, self.params["fixed"]["scenarios"]["healthy_run_s"], SAMPLE_S)
        hands = [self.arm.link2(rules.target(t)[0])[1] for t in times]
        wanted = line_marker("wanted", 1, to_world(hands, self.place), WANTED_COLOUR)
        self.painter.draw("wanted figure 8", [wanted])

        self.create_subscription(JointState, "/joint_states", self.on_joints, 1)
        self.create_subscription(Bool, "/arm/elbow_failed", self.on_failed, 1)

    def on_joints(self, message):
        """Purpose: keeps the newest angles, in our own joint order."""
        self.q = [message.position[message.name.index(joint)] for joint in JOINTS]

    def on_failed(self, message):
        """
        Purpose:    At the snap, draws the old line outside the safe ball.
        Input:      message Bool, True from the snap onwards.
        Output:     None.
        Complexity: O(1).
        Hazards:    Draws once per run.
        """
        if not message.data or self.drawn or self.q is None:
            return
        self.drawn = True
        elbow, hand = self.arm.link2(self.q)
        stretch = old_line(elbow, hand, self.arm.shoulder, self.safe_radius)
        if stretch is None:
            self.get_logger().info("the hand was already safe at the snap: nothing to retrace")
            return
        start, end = to_world(np.array(stretch), self.place)
        tube = tube_marker("old_line", 1, start, end, TUBE_DIAMETER_M, OLD_LINE_COLOUR)
        self.painter.draw("old line", [tube])


def main():
    """Purpose: runs the node until the run ends."""
    rclpy.init()
    node = TrailNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
