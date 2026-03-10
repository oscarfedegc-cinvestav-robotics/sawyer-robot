"""
sawyer.py
Sawyer-specific constants and enumerations.
"""

from enum import Enum


class Joint(str, Enum):
    J0 = "right_j0"
    J1 = "right_j1"
    J2 = "right_j2"
    J3 = "right_j3"
    J4 = "right_j4"
    J5 = "right_j5"
    J6 = "right_j6"


class Camera(str, Enum):
    HEAD = "head_camera"
    RIGHT_HAND = "right_hand_camera"


class Limb(str, Enum):
    RIGHT = "right"


class GripperState(str, Enum):
    OPEN = "open"
    CLOSED = "closed"
