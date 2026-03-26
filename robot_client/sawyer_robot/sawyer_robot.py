"""
SawyerRobot — single entry point for all Sawyer robot control.

Usage::

    from sawyer_robot import SawyerRobot

    robot = SawyerRobot(host='localhost')

    joints = robot.arm.get_joints()
    joints.j0 += 0.05
    robot.arm.move(joints)

    robot.gripper.open()
    frame = robot.head_camera.get_image()
"""

from .components.arm import Arm
from .components.camera import BoundCamera
from .components.cuff import Cuff
from .components.gripper import Gripper
from .components.head import Head
from .components.lights import Lights
from .components.navigator import Navigator
from .protocols.zmq import ZMQClient
from .sawyer import Camera


class SawyerRobot:
    """
    Facade for the Sawyer robot.

    All sub-systems are exposed as properties and share a single
    ZMQ connection to the robot container.
    """

    def __init__(self, host: str = "localhost", port: int = 5555) -> None:
        self._client = ZMQClient(host, port)
        self._arm: Arm | None = None
        self._gripper: Gripper | None = None
        self._head_camera: BoundCamera | None = None
        self._hand_camera: BoundCamera | None = None
        self._head: Head | None = None
        self._lights: Lights | None = None
        self._navigator: Navigator | None = None
        self._cuff: Cuff | None = None

    # ── sub-systems ───────────────────────────────────────────────────────────

    @property
    def arm(self) -> Arm:
        """Right arm — joint movement and Cartesian control."""
        if self._arm is None:
            self._arm = Arm(self._client)
        return self._arm

    @property
    def gripper(self) -> Gripper:
        """ClickSmart end-effector — open / close / state."""
        if self._gripper is None:
            self._gripper = Gripper(self._client)
        return self._gripper

    @property
    def head_camera(self) -> BoundCamera:
        """Head-mounted camera."""
        if self._head_camera is None:
            self._head_camera = BoundCamera(self._client, Camera.HEAD)
        return self._head_camera

    @property
    def hand_camera(self) -> BoundCamera:
        """Wrist / end-effector camera."""
        if self._hand_camera is None:
            self._hand_camera = BoundCamera(self._client, Camera.HAND)  # type: ignore
        return self._hand_camera

    @property
    def head(self) -> Head:
        """Head pan and display."""
        if self._head is None:
            self._head = Head(self._client)
        return self._head

    @property
    def lights(self) -> Lights:
        """Robot lights."""
        if self._lights is None:
            self._lights = Lights(self._client)
        return self._lights

    @property
    def navigator(self) -> Navigator:
        """Navigator buttons and wheel."""
        if self._navigator is None:
            self._navigator = Navigator(self._client)
        return self._navigator

    @property
    def cuff(self) -> Cuff:
        """Arm cuff buttons."""
        if self._cuff is None:
            self._cuff = Cuff(self._client)
        return self._cuff

    # ── robot state ───────────────────────────────────────────────────────────

    def enable(self) -> bool:
        """Enable all joints."""
        return self._client.robot_enable()

    def disable(self) -> bool:
        """Disable all joints."""
        return self._client.robot_disable()

    def reset(self) -> bool:
        """Reset faults and disable."""
        return self._client.robot_reset()

    def stop(self) -> bool:
        """Stop the robot (trigger e-stop)."""
        return self._client.robot_stop()

    def get_robot_status(self) -> dict:
        """
        Get high-level robot status (enabled, stopped, error, estop).
        Return empty dict if unavailable.
        """
        response = self._client.robot_state()
        return response if isinstance(response, dict) else {}

    # ── connection ────────────────────────────────────────────────────────────

    def ping(self) -> float:
        """Round-trip latency to the robot container in milliseconds."""
        return self._client.ping()

    def close(self) -> None:
        """Close the ZMQ connection."""
        if hasattr(self._client, "close"):
            self._client.close()

    def __enter__(self) -> "SawyerRobot":
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"SawyerRobot(host={self._client.host!r})"
