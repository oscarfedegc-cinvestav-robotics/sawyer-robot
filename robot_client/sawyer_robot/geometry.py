from dataclasses import dataclass, field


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
    """Container for 7 joint angles with convenient conversions.

    Provides attribute access `j0`..`j6`, list conversions `from_list`/`to_list`,
    and dict conversions `from_dict`/`as_dict` used across the codebase.
    """

    values: dict[str, float] = field(default_factory=dict)

    JOINT_FIELDS = tuple(f"j{i}" for i in range(7))

    def __post_init__(self) -> None:
        # Ensure all joint fields exist and default to 0.0
        for f in self.JOINT_FIELDS:
            self.values.setdefault(f, 0.0)

    def as_dict(self) -> dict[str, float]:
        return dict(self.values)

    @classmethod
    def from_dict(cls, data: dict[str, float]) -> "JointAngles":
        return cls(values=dict(data))

    @classmethod
    def from_list(cls, data: list[float]) -> "JointAngles":
        if len(data) != 7:
            raise ValueError(f"Expected list of length 7, got {len(data)}")
        return cls(values={f"j{i}": float(data[i]) for i in range(7)})

    def to_list(self) -> list[float]:
        return [float(self.values.get(f"j{i}", 0.0)) for i in range(7)]

    def __getattr__(self, name: str):
        if name in self.JOINT_FIELDS:
            return self.values.get(name, 0.0)
        raise AttributeError(name)

    def __setattr__(self, name: str, value):
        # Allow normal dataclass behavior for 'values' and JOINT_FIELDS initialization
        if name in ("values", "JOINT_FIELDS"):
            object.__setattr__(self, name, value)
            return
        if name in getattr(self, "JOINT_FIELDS", ()):  # type: ignore
            self.values[name] = float(value)
            return
        object.__setattr__(self, name, value)
