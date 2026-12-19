"""Self-collision from the URDF's <collision> shapes, and the surface the arm
stands on: which arm poses, and which motions between them, the robot model
says would make two of its links touch.

Shapes: STL meshes (binary or ASCII; ``package://`` resolved as in
description.py), boxes, cylinders and spheres. Checked with FCL
(``python-fcl``), each check well under a millisecond.

Pairs that are never checked: links joined by a joint, and pairs that touch in
the reference pose (the YAML's ``rest``, else all zeros) -- the model's
neighbours overlap where they are joined. The fingers (joints off the arm
chain) are checked at both ends of their travel.

The floor: ``floor_z_m`` in the arm YAML, the surface the base stands on (z in
the base frame); no link but those touching it in the reference pose may go
below it. Without it, no floor.

A motion is checked as the motors make it: each joint at its own speed limit
toward its goal (they do not arrive together), sampled at most ``STEP_RAD``
apart. Pairs touching at the start are left out, so the arm can always move
out of a pose the model says touches.
"""

from __future__ import annotations

import itertools
import math
import xml.etree.ElementTree as ET
from collections.abc import Iterable, Mapping, Sequence
from pathlib import Path

import numpy as np

from .config import ArmConfig
from .description import _PACKAGE, package_roots_near
from .errors import ConfigError
from .kinematics import Chain, _transform, rotation_about, rpy_matrix
from .sag import SagModel

FLOOR = "floor"
STEP_RAD = 0.01  # largest joint change between two checked poses of a motion
_STL = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attr", "<u2")])


def read_stl(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Vertices (n x 3, m) and triangles (k x 3 indices) of an STL file."""
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], "little") if len(data) >= 84 else -1
    if count >= 0 and 84 + 50 * count == len(data):
        corners = np.frombuffer(data, dtype=_STL, count=count, offset=84)["vertices"]
        corners = corners.reshape(-1, 3).astype(float)
    else:
        try:
            corners = np.array(
                [
                    [float(v) for v in line.split()[1:4]]
                    for line in data.decode("ascii").splitlines()
                    if line.strip().startswith("vertex")
                ]
            )
        except (UnicodeDecodeError, ValueError) as exc:
            raise ConfigError(f"{path}: not an STL file ({exc})") from exc
    if len(corners) == 0 or len(corners) % 3:
        raise ConfigError(f"{path}: no triangles")
    vertices, index = np.unique(np.round(corners, 7), axis=0, return_inverse=True)
    return vertices, index.reshape(-1, 3)


def _origin(element: ET.Element | None) -> np.ndarray:
    if element is None:
        return np.eye(4)
    xyz = [float(v) for v in element.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in element.get("rpy", "0 0 0").split()]
    return _transform(rpy_matrix(*rpy), xyz)


def has_collision_shapes(urdf: str | Path) -> bool:
    """True if the URDF file has any <collision> element."""
    try:
        root = ET.fromstring(Path(urdf).read_text())
    except (OSError, ET.ParseError) as exc:
        raise ConfigError(f"cannot read URDF {urdf}: {exc}") from exc
    return any(True for _ in root.iter("collision"))


class CollisionModel:
    def __init__(
        self,
        chain: Chain,
        shapes: Sequence[tuple[str, object, np.ndarray]],
        attached: Sequence[tuple[str, str, np.ndarray]],
        joined: Iterable[tuple[str, str]],
        reference: Mapping[str, float],
        floor_z_m: float | None,
        sag: SagModel | None = None,
    ) -> None:
        """Use from_urdf. ``shapes``: (link, FCL geometry, pose in the link);
        ``attached``: (link, parent link, pose in the parent) for links off the
        chain, parents first; a link listed twice is placed twice (both ends of
        a finger's travel); ``joined``: link pairs never checked; ``sag``:
        positions are encoder angles, checked where the sagging links are."""
        import fcl

        self.sag = sag
        self._fcl = fcl
        self.chain = chain
        self.floor_z_m = floor_z_m
        # Placements: (link, index of the parent placement or None for a chain
        # link, pose in the parent)
        self._placements: list[tuple[str, int | None, np.ndarray | None]] = []
        where: dict[str, list[int]] = {}
        for link, _ in chain.frames(np.zeros(len(chain.names))):
            where.setdefault(link, []).append(len(self._placements))
            self._placements.append((link, None, None))
        for child, parent, at in attached:
            for i in list(where.get(parent, [])):
                where.setdefault(child, []).append(len(self._placements))
                self._placements.append((child, i, at))
        # Objects: (link, FCL object, placement index or None for the floor, pose in the link)
        self._objects = [
            (link, fcl.CollisionObject(geometry), i, at)
            for link, geometry, at in shapes
            for i in where.get(link, [])
        ]
        if floor_z_m is not None:
            floor = fcl.CollisionObject(
                fcl.Box(20.0, 20.0, 1.0),
                _fcl_transform(fcl, _transform(np.eye(3), [0.0, 0.0, floor_z_m - 0.5])),
            )
            self._objects.append((FLOOR, floor, None, None))
        never = {frozenset(p) for p in joined}
        self._pairs = [
            (i, j)
            for i, j in itertools.combinations(range(len(self._objects)), 2)
            if self._objects[i][0] != self._objects[j][0]
            and frozenset((self._objects[i][0], self._objects[j][0])) not in never
        ]
        q = chain.vector({n: reference.get(n, 0.0) for n in chain.names})
        touching = {frozenset(p) for p in self.touching(q)}
        self._pairs = [
            (i, j)
            for i, j in self._pairs
            if frozenset((self._objects[i][0], self._objects[j][0])) not in touching
        ]
        self.ignored = sorted(tuple(sorted(p)) for p in never | touching)

    @classmethod
    def from_urdf(
        cls,
        urdf: str | Path,
        config: ArmConfig,
        base: str = "base_link",
        tip: str = "end_link",
        package_roots: Mapping[str, str | Path] | None = None,
        sag: bool = False,
    ) -> CollisionModel:
        """``urdf``: the URDF file (its meshes are found from where it is);
        ``sag``: check where the B601-DM's links sag to (SagModel)."""
        try:
            import fcl
        except ImportError as exc:
            raise ConfigError("self-collision needs python-fcl (pip install python-fcl)") from exc
        path = Path(urdf)
        try:
            root = ET.fromstring(path.read_text())
        except (OSError, ET.ParseError) as exc:
            raise ConfigError(f"cannot read URDF {urdf}: {exc}") from exc
        chain = Chain.from_urdf(path, config, base, tip)
        on_chain = {link for link, _ in chain.frames(np.zeros(len(chain.names)))}

        roots = dict(package_roots or {})
        wanted = {m.group(1) for m in _PACKAGE.finditer(path.read_text())} - set(roots)
        roots.update(package_roots_near(path, wanted))

        def mesh_file(name: str) -> Path:
            match = _PACKAGE.match(name)
            if match:
                if match.group(1) not in roots:
                    raise ConfigError(f"URDF mesh {name}: no folder for package {match.group(1)}")
                return Path(roots[match.group(1)]) / name[match.end() :]
            if name.startswith("file://"):
                return Path(name[len("file://") :])
            return path.parent / name

        # Links off the chain: hung from a placed link (fixed: as they are;
        # moving, like the fingers: at both ends of their travel)
        attached, joined = [], set()
        placed = set(on_chain)
        joints = list(root.iter("joint"))
        for j in joints:
            joined.add((j.find("parent").get("link"), j.find("child").get("link")))
        progress = True
        while progress:
            progress = False
            for j in joints:
                parent, child = j.find("parent").get("link"), j.find("child").get("link")
                if parent not in placed or child in placed:
                    continue
                origin, kind = _origin(j.find("origin")), j.get("type")
                axis_el, limit = j.find("axis"), j.find("limit")
                axis = np.array(
                    [
                        float(v)
                        for v in (axis_el.get("xyz") if axis_el is not None else "1 0 0").split()
                    ]
                )
                axis = axis / np.linalg.norm(axis)
                ends = [0.0]
                if kind in ("prismatic", "revolute") and limit is not None:
                    ends = [float(limit.get("lower", 0)), float(limit.get("upper", 0))]
                for end in ends:
                    if kind == "prismatic":
                        motion = _transform(np.eye(3), axis * end)
                    elif kind in ("revolute", "continuous"):
                        motion = _transform(rotation_about(axis * end), np.zeros(3))
                    else:
                        motion = np.eye(4)
                    attached.append((child, parent, origin @ motion))
                placed.add(child)
                progress = True

        shapes = []
        meshes: dict[Path, object] = {}
        for link in root.iter("link"):
            name = link.get("name")
            if name not in placed:
                continue
            for collision in link.findall("collision"):
                geometry = collision.find("geometry")
                shape = geometry[0] if geometry is not None and len(geometry) else None
                if shape is None:
                    continue
                at = _origin(collision.find("origin"))
                if shape.tag == "mesh":
                    file = mesh_file(shape.get("filename", ""))
                    scale = np.array([float(v) for v in shape.get("scale", "1 1 1").split()])
                    key = (file, tuple(scale))
                    if key not in meshes:
                        if file.suffix.lower() != ".stl":
                            raise ConfigError(f"URDF collision mesh {file}: only STL is read")
                        try:
                            vertices, triangles = read_stl(file)
                        except OSError as exc:
                            raise ConfigError(
                                f"URDF collision mesh {file}: {exc.strerror or exc}"
                            ) from exc
                        model = fcl.BVHModel()
                        model.beginModel(len(vertices), len(triangles))
                        model.addSubModel(vertices * scale, triangles)
                        model.endModel()
                        meshes[key] = model
                    shapes.append((name, meshes[key], at))
                elif shape.tag == "box":
                    size = [float(v) for v in shape.get("size").split()]
                    shapes.append((name, fcl.Box(*size), at))
                elif shape.tag == "cylinder":
                    radius, length = float(shape.get("radius")), float(shape.get("length"))
                    shapes.append((name, fcl.Cylinder(radius, length), at))
                elif shape.tag == "sphere":
                    shapes.append((name, fcl.Sphere(float(shape.get("radius"))), at))
                else:
                    raise ConfigError(f"URDF link {name}: collision {shape.tag} is not supported")
        if not shapes:
            raise ConfigError(f"URDF {urdf}: no <collision> shapes")
        reference = config.poses.get("rest", {})
        sag_model = SagModel.from_urdf(path, chain) if sag else None
        return cls(chain, shapes, attached, joined, reference, config.floor_z_m, sag_model)

    # Checks

    def touching(self, q: np.ndarray) -> list[tuple[str, str]]:
        """The checked link pairs that touch at chain positions ``q``."""
        self._place(q if self.sag is None else self.sag.actual(q))
        fcl = self._fcl
        found = []
        for i, j in self._pairs:
            a, b = self._objects[i], self._objects[j]
            if fcl.collide(a[1], b[1], fcl.CollisionRequest(), fcl.CollisionResult()):
                pair = (a[0], b[0])
                if pair not in found:
                    found.append(pair)
        return found

    def check_motion(
        self,
        start: Mapping[str, float],
        goal: Mapping[str, float],
        max_velocity: Mapping[str, float],
    ) -> str | None:
        """Why the motion from ``start`` to ``goal`` (joint rad; joints not
        given stay at start) would make links touch, or None."""
        s = self.chain.vector(start)
        d = self.chain.vector({**start, **{n: v for n, v in goal.items() if n in start}}) - s
        if not np.any(d):
            return None
        speed = np.array([max_velocity[n] for n in self.chain.names])
        duration = float(np.max(np.abs(d) / speed))
        samples = max(1, math.ceil(float(np.max(np.abs(d))) / STEP_RAD))
        allowed = {frozenset(p) for p in self.touching(s)}
        for k in range(1, samples + 1):
            t = duration * k / samples
            q = s + np.clip(d, -speed * t, speed * t)
            for pair in self.touching(q):
                if frozenset(pair) not in allowed:
                    return self.describe(pair, q)
        return None

    def check_path(self, path: Sequence[np.ndarray]) -> str | None:
        """Why the chain positions ``path`` (close together, the first the
        start) would make links touch, or None."""
        allowed = {frozenset(p) for p in self.touching(path[0])}
        for q in path[1:]:
            for pair in self.touching(q):
                if frozenset(pair) not in allowed:
                    return self.describe(pair, q)
        return None

    def describe(self, pair: tuple[str, str], q: np.ndarray) -> str:
        a, b = pair
        where = ", ".join(f"{n} {v:+.2f}" for n, v in zip(self.chain.names, q, strict=True))
        if FLOOR in pair:
            link = b if a == FLOOR else a
            return f"{link} would go below the floor (z {self.floor_z_m:g} m) at {where} rad"
        return f"{a} would hit {b} (URDF collision shapes) at {where} rad"

    # Internals

    def _place(self, q: np.ndarray) -> None:
        frames = dict(self.chain.frames(q))
        world: list[np.ndarray] = []
        for link, parent, at in self._placements:
            world.append(frames[link] if parent is None else world[parent] @ at)
        for _, obj, i, at in self._objects:
            if i is not None:
                obj.setTransform(_fcl_transform(self._fcl, world[i] @ at))


def _fcl_transform(fcl, t: np.ndarray):
    return fcl.Transform(t[:3, :3], t[:3, 3])
