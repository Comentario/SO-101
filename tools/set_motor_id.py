"""Set the ID of ONE SO-101 motor (e.g. `wrist_roll`); it must be alone on the bus.

Runs in the `lerobot` conda env. The official CLI always starts from the gripper,
so this calls the same bus.setup_motors() with just the motor we want.
"""
import sys

from lerobot.robots import make_robot_from_config, so_follower  # noqa: F401
from lerobot.robots.so_follower import SO101FollowerConfig

PORT = "/dev/ttyACM0"
robot = make_robot_from_config(SO101FollowerConfig(port=PORT))
robot.bus.setup_motors([sys.argv[1]])
