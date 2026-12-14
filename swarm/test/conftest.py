"""Test setup: put the package on sys.path and, when ROS is not installed, stub the ROS modules.

With real ROS sourced nothing is stubbed. Without it, the pure logic and the Drone wiring (command
gate, handover, watchdog thread, run_mission) can still be tested; only real MAVROS traffic cannot.
"""
import os
import sys
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

try:
    import rclpy  # noqa: F401
    import swarm_msgs  # noqa: F401
except ImportError:
    for _mod in ("rclpy", "rclpy.callback_groups", "rclpy.executors", "rclpy.node", "rclpy.parameter",
                 "rclpy.qos", "rclpy.signals", "geometry_msgs", "geometry_msgs.msg", "mavros_msgs",
                 "mavros_msgs.msg", "mavros_msgs.srv", "sensor_msgs", "sensor_msgs.msg", "std_msgs",
                 "std_msgs.msg", "swarm_msgs", "swarm_msgs.msg"):
        sys.modules[_mod] = mock.MagicMock()

ROS_IS_STUBBED = isinstance(sys.modules.get("rclpy"), mock.MagicMock)