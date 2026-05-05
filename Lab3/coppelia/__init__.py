"""
coppelia/__init__.py
Package initialization for CoppeliaSim connection module
"""

from .connection import CoppeliaConnection
from .sensors import SensorReader
from .robot_control import RobotController

__all__ = ['CoppeliaConnection', 'SensorReader', 'RobotController']
