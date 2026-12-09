"""Forward kinematics from the pinned KUKA KR 20 R3100 description."""

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np


NAME = "kr20_r3100"
SOURCE_DIRECTORY = Path(__file__).resolve().parents[3] / "third_party" / "kuka"


@dataclass(frozen=True)
class RevoluteJoint:
    name: str
    origin: np.ndarray
    axis: np.ndarray
    limits_rad: tuple[float, float]
    velocity_rad_s: float
    effort_nm: float


def _origin(joint: ET.Element) -> np.ndarray:
    element = joint.find("origin")
    if element is None:
        return np.eye(4)
    roll, pitch, yaw = np.fromstring(element.get("rpy", "0 0 0"), sep=" ")
    rx = _axis_rotation(np.array([1., 0., 0.]), roll)
    ry = _axis_rotation(np.array([0., 1., 0.]), pitch)
    rz = _axis_rotation(np.array([0., 0., 1.]), yaw)
    frame = np.eye(4)
    frame[:3, :3] = rz @ ry @ rx
    frame[:3, 3] = np.fromstring(element.get("xyz", "0 0 0"), sep=" ")
    return frame


def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    sine, cosine = np.sin(angle), np.cos(angle)
    return cosine * np.eye(3) + (1 - cosine) * np.outer(axis, axis) + sine * skew


def _read_limits(path: Path) -> dict[str, dict[str, float]]:
    """Read the fixed vendor schema for joint velocity and acceleration values."""
    text = path.read_text(encoding="utf-8")
    limits = {}
    blocks = re.split(r"^  (joint_[1-6]):\s*$", text, flags=re.MULTILINE)
    for name, section in zip(blocks[1::2], blocks[2::2], strict=True):
        limits[name] = {
            key: float(value) for key, value in re.findall(
                r"^    (max_velocity|max_acceleration):\s*([^#\s]+)", section, re.MULTILINE
            )
        }
    return limits


@dataclass(frozen=True)
class KukaModel:
    joints: tuple[RevoluteJoint, ...]
    tool0: np.ndarray
    flange: np.ndarray
    link_masses_kg: dict[str, float]
    yaml_limits: dict[str, dict[str, float]]

    @property
    def position_limits_rad(self) -> np.ndarray:
        return np.array([joint.limits_rad for joint in self.joints])

    def chain_frames(self, angles_rad: np.ndarray, tip: str = "tool0") -> np.ndarray:
        """Return base, six revolute frames, and the named fixed tip in base coordinates."""
        q = np.asarray(angles_rad, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("Expected six finite KUKA joint angles in radians")
        fixed = {"tool0": self.tool0, "flange": self.flange}[tip]
        current = np.eye(4)
        frames = [current]
        for joint, angle in zip(self.joints, q, strict=True):
            motion = np.eye(4)
            motion[:3, :3] = _axis_rotation(joint.axis, angle)
            current = current @ joint.origin @ motion
            frames.append(current)
        return np.stack([*frames, current @ fixed])

    def forward(self, angles_rad: np.ndarray, tip: str = "tool0") -> np.ndarray:
        return self.chain_frames(angles_rad, tip=tip)[-1]


@lru_cache(maxsize=1)
def load_kuka() -> KukaModel:
    directory = SOURCE_DIRECTORY
    if not directory.is_dir():
        directory = Path(sys.prefix) / "share" / "wall_painting" / "kuka"
    text = (directory / f"{NAME}_macro.xacro").read_text(encoding="utf-8")
    root = ET.fromstring(text.replace("${prefix}", ""))
    macro = root.find("{http://www.ros.org/wiki/xacro}macro")
    if macro is None:
        raise ValueError("KUKA xacro is missing its robot macro")
    joints = {joint.attrib["name"]: joint for joint in macro.findall("joint")}
    chain = []
    for index in range(1, 7):
        name = f"joint_{index}"
        joint = joints[name]
        axis = np.fromstring(joint.find("axis").attrib["xyz"], sep=" ")
        limit = joint.find("limit").attrib
        chain.append(RevoluteJoint(
            name, _origin(joint), axis / np.linalg.norm(axis),
            (float(limit["lower"]), float(limit["upper"])),
            float(limit["velocity"]), float(limit["effort"]),
        ))
    masses = {
        link.attrib["name"]: float(mass.attrib["value"])
        for link in macro.findall("link")
        if (mass := link.find("inertial/mass")) is not None
    }
    return KukaModel(
        tuple(chain), _origin(joints["link6-tool0"]), _origin(joints["link6-flange"]),
        masses, _read_limits(directory / f"{NAME}_joint_limits.yaml"),
    )
