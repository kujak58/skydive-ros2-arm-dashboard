"""Optional: the arm sags under its own weight where the motors cannot see it.

The motors hold their encoders where they are told, but past the encoders
(gear backlash, the links bending) the arm gives way to its weight: lifting
the gripper of the B601-DM at READY by hand moves it about 4 cm while the
shoulder and elbow read the same. Modelled as each joint bending by
``rad_per_nm`` x the torque that holds the arm up there (the URDF's masses):

    actual angle = encoder angle - rad_per_nm x holding torque

Measured on one B601-DM with its stock (soft) gripper, 2026-12-20, torque on:
fingertips 37 cm above the base bottom at READY (the URDF says 41.4), on the
table where the URDF said 71 mm, and 18 cm at REST (19.2). These rates put
the three at 37.0, 0 and 18.2 cm; at READY the shoulder sags about 4 degrees
and the elbow about 2. Off unless asked for (sag_correction:=true).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Mapping
from pathlib import Path

import numpy as np

from .errors import ConfigError
from .kinematics import Chain

# rad of sag per N m of holding torque (joints left out do not sag)
B601_DM_RAD_PER_NM = {"joint2": 0.026, "joint3": 0.005}
GRAVITY_M_S2 = 9.81
# commanded(): fixed-point steps (the sag changes little with the pose)
_MAX_ITERATIONS = 50
_TOLERANCE_RAD = 1e-9


class SagModel:
    """Between the encoder angles (what the motors read and are sent) and the
    actual angles (where the links are), both as chain vectors."""

    def __init__(
        self,
        chain: Chain,
        masses: Mapping[str, tuple[float, np.ndarray]],
        rad_per_nm: Mapping[str, float],
    ) -> None:
        """``masses``: link -> (kg, centre of mass in the link)."""
        unknown = sorted(set(rad_per_nm) - set(chain.names))
        if unknown:
            raise ConfigError(f"sag: unknown joints {unknown} (chain: {list(chain.names)})")
        self.chain = chain
        self._masses = {k: (float(m), np.asarray(c, dtype=float)) for k, (m, c) in masses.items()}
        self.rate = np.array([float(rad_per_nm.get(n, 0.0)) for n in chain.names])

    @classmethod
    def from_urdf(
        cls,
        urdf: str | Path,
        chain: Chain,
        rad_per_nm: Mapping[str, float] = B601_DM_RAD_PER_NM,
    ) -> SagModel:
        """The masses from the URDF's <inertial> (``urdf``: a path or the text)."""
        text = str(urdf)
        if not text.lstrip().startswith("<"):
            try:
                text = Path(urdf).read_text()
            except OSError as exc:
                raise ConfigError(f"cannot read URDF {urdf}: {exc}") from exc
        try:
            root = ET.fromstring(text)
        except ET.ParseError as exc:
            raise ConfigError(f"URDF is not valid XML: {exc}") from exc
        masses = {}
        for link in root.iter("link"):
            inertial = link.find("inertial")
            mass = None if inertial is None else inertial.find("mass")
            if mass is None:
                continue
            origin = inertial.find("origin")
            xyz = (origin.get("xyz") if origin is not None else None) or "0 0 0"
            masses[link.get("name")] = (float(mass.get("value")), [float(v) for v in xyz.split()])
        if not masses:
            raise ConfigError("sag: the URDF has no <inertial> masses")
        return cls(chain, masses, rad_per_nm)

    def holding_torques(self, q: np.ndarray) -> np.ndarray:
        """The torque (N m) each joint gives to hold the arm still at ``q``."""
        frames = self.chain.frames(np.asarray(q, dtype=float))
        links = [name for name, _ in frames]
        poses = dict(frames)
        # Each link's weight and where its centre of mass is (base frame)
        weights = [
            (links.index(name), poses[name][:3, :3] @ com + poses[name][:3, 3], mass)
            for name, (mass, com) in self._masses.items()
            if name in poses
        ]
        out = np.zeros(len(self.chain.names))
        for i, (child, axis) in enumerate(self.chain.joint_axes()):
            at = links.index(child)
            frame = poses[child]
            origin, direction = frame[:3, 3], frame[:3, :3] @ axis
            for index, point, mass in weights:
                if index >= at:  # the links this joint carries
                    force = np.array([0.0, 0.0, -GRAVITY_M_S2 * mass])
                    out[i] -= direction @ np.cross(point - origin, force)
        return out

    def actual(self, encoder: np.ndarray) -> np.ndarray:
        """Where the joints are, from what their encoders read."""
        q = np.asarray(encoder, dtype=float)
        if not np.any(self.rate):
            return q.copy()
        return q - self.rate * self.holding_torques(q)

    def commanded(self, actual: np.ndarray) -> np.ndarray:
        """The encoder angles that put the joints at ``actual``."""
        target = np.asarray(actual, dtype=float)
        q = target.copy()
        if not np.any(self.rate):
            return q
        for _ in range(_MAX_ITERATIONS):
            nxt = target + self.rate * self.holding_torques(q)
            if np.max(np.abs(nxt - q)) < _TOLERANCE_RAD:
                return nxt
            q = nxt
        return q
