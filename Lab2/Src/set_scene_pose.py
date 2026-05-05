"""
Synchronize the CoppeliaSim scene with the Lab 2 EKF source config.

This script only sets object poses. It does not run the old controller and it
does not move the robot. Run it before running Src/main.py.
"""

import math
import os
import sys
import time
from typing import Any

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


if __package__ is None or __package__ == "":
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Src import config as lab_config


HOST = "localhost"
PORT = 23000
WORLD_FRAME = -1
ROBOT_NAME = "PioneerP3DX"
BEACON_NAMES = ["BC1", "BC2", "BC3", "BC4"]

# Beacon x/y values are read from Src/config.py.
BEACONS = lab_config.BEACONS

# Src/config.py currently does not define a robot initial pose. The old main.py
# reads the initial pose from the scene, so this script defines the scene pose.
# If you later add these constants to config.py, this script will use them.
DEFAULT_ROBOT_INITIAL_POSITION = [0.0, 0.0, 0.15]
DEFAULT_ROBOT_INITIAL_YAW_DEG = 30.0

client = None
sim = None
handles: dict[str, int] = {}


def get_config_value(name: str, default: Any) -> Any:
    """Read an optional value from Src/config.py."""
    return getattr(lab_config, name, default)


def robot_initial_position() -> list[float]:
    """Get the robot initial position from config.py or from local defaults."""
    position = get_config_value(
        "ROBOT_INITIAL_POSITION",
        DEFAULT_ROBOT_INITIAL_POSITION,
    )
    return [float(position[0]), float(position[1]), float(position[2])]


def robot_initial_yaw_rad() -> float:
    """Get robot yaw from config.py, supporting either degrees or radians."""
    yaw_rad = get_config_value("ROBOT_INITIAL_YAW_RAD", None)
    if yaw_rad is not None:
        return float(yaw_rad)

    yaw_deg = get_config_value(
        "ROBOT_INITIAL_YAW_DEG",
        DEFAULT_ROBOT_INITIAL_YAW_DEG,
    )
    return math.radians(float(yaw_deg))


def get_handle(name: str) -> int:
    """Get and cache an object handle from CoppeliaSim."""
    if name not in handles:
        handles[name] = sim.getObject(f"/{name}")
    return handles[name]


def get_position(name: str) -> list[float]:
    """Read object position in the world frame."""
    return sim.getObjectPosition(get_handle(name), WORLD_FRAME)


def get_orientation(name: str) -> list[float]:
    """Read object orientation in the world frame."""
    return sim.getObjectOrientation(get_handle(name), WORLD_FRAME)


def set_object_pose(
    name: str,
    position: list[float],
    yaw_deg: float | None = None,
    yaw_rad: float | None = None,
) -> None:
    """Set an object's position and yaw in the world frame."""
    if yaw_rad is None:
        yaw_rad = math.radians(float(yaw_deg or 0.0))

    handle = get_handle(name)
    sim.setObjectPosition(handle, WORLD_FRAME, position)
    sim.setObjectOrientation(handle, WORLD_FRAME, [0.0, 0.0, yaw_rad])


def set_robot_pose(position: list[float], yaw_deg: float | None = None) -> None:
    """Set PioneerP3DX initial pose in the world frame."""
    yaw_rad = robot_initial_yaw_rad() if yaw_deg is None else math.radians(yaw_deg)
    set_object_pose(ROBOT_NAME, position, yaw_rad=yaw_rad)


def set_beacon_position(beacon: dict[str, Any]) -> None:
    """Set one beacon position from config.py while preserving z if absent."""
    name = str(beacon["name"])
    current_position = get_position(name)
    z = float(beacon.get("z", current_position[2]))
    position = [float(beacon["x"]), float(beacon["y"]), z]

    sim.setObjectPosition(get_handle(name), WORLD_FRAME, position)


def print_pose(name: str) -> None:
    """Print current position and yaw for verification."""
    position = get_position(name)
    orientation = get_orientation(name)
    yaw_rad = orientation[2]
    yaw_deg = math.degrees(yaw_rad)

    print(
        f"{name:10s} "
        f"x={position[0]:+8.4f}  "
        f"y={position[1]:+8.4f}  "
        f"z={position[2]:+8.4f}  "
        f"yaw={yaw_deg:+8.2f} deg  "
        f"({yaw_rad:+.4f} rad)"
    )


def wait_until_stopped() -> None:
    """Wait until CoppeliaSim has fully stopped the simulation."""
    while sim.getSimulationState() != sim.simulation_stopped:
        time.sleep(0.05)


def stop_simulation_if_needed() -> None:
    """Stop the simulation before editing poses."""
    if sim.getSimulationState() != sim.simulation_stopped:
        print("Simulation is running. Stopping it before setting poses...")
        sim.stopSimulation()
        wait_until_stopped()


def main() -> None:
    global client, sim

    client = RemoteAPIClient(host=HOST, port=PORT)
    sim = client.require("sim")
    print(f"Connected to CoppeliaSim at {HOST}:{PORT}")

    # Check that all required objects exist before changing the scene.
    for name in [ROBOT_NAME, *BEACON_NAMES]:
        print(f"Handle {name}: {get_handle(name)}")

    stop_simulation_if_needed()

    # Set BC1-BC4 from Src/config.py.
    for beacon in BEACONS:
        set_beacon_position(beacon)

    # Set PioneerP3DX initial pose.
    set_robot_pose(robot_initial_position())

    print("\nScene poses after synchronization:")
    print_pose(ROBOT_NAME)
    for beacon in BEACONS:
        print_pose(str(beacon["name"]))

    print("\nDone. The scene is synchronized. Now run: python Src/main.py")


if __name__ == "__main__":
    main()
