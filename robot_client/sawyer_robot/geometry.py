from dataclasses import dataclass, field
from typing import Dict, List


@dataclass
class Position:
    x: float
    y: float
    z: float


@dataclass
class Quaternion:
    x: float
    y: float
    z: float
    w: float


@dataclass
class Euler:
    roll: float
    pitch: float
    yaw: float


@dataclass
class Pose:
    position: Position
    orientation: Quaternion


@dataclass
class JointAngles:
    values: Dict[str, float] = field(default_factory=dict)

    def as_dict(self) -> Dict[str, float]:
        return dict(self.values)

    @classmethod
    def from_dict(cls, data: Dict[str, float]) -> "JointAngles":
        return cls(values=dict(data))
