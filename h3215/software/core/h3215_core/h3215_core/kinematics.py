"""Leg kinematics read from the robot's MJCF: where the feet are, and the joint angles that put them
somewhere else. numpy only, so it runs on the robot as it does on a laptop.

The model (h3215_description/mjcf/h3215.xml) gives each leg's chain by the naming convention at
its top: the bodies from the base to the foot, their offsets, joint axes and ranges, and the site
"leg_<i>_foot". Its "home" keyframe gives the standing pose, which body poses are measured from;
the base height follows from it, with the feet on the desk. Nothing here knows how many legs or
joints there are.

Frames: the base frame has x forward, y left, z up, its origin between the hips. The world frame
is the base frame in the standing pose, moved down to the desk: z = 0 is the desk.
"""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

STL = np.dtype([("normal", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def default_model() -> Path:
    """The model in this repository, else the installed h3215_description's."""
    repo = Path(__file__).resolve().parents[5] / "h3215" / "hardware" / "h3215_description"
    model = repo / "mjcf" / "h3215.xml"
    if model.exists():
        return model
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("h3215_description")) / "mjcf" / "h3215.xml"


def rotation(axis, angle):
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def rpy(roll, pitch, yaw):
    """Body orientation from roll (about x), pitch (about y) and yaw (about z), applied in that order.
    With z up, a positive pitch lowers the nose and a positive roll lowers the right side."""
    return rotation((0, 0, 1), yaw) @ rotation((0, 1, 0), pitch) @ rotation((1, 0, 0), roll)


def _defaults(root):
    """{class: {element tag: attributes}} of the MJCF's <default> classes, each with what it
    inherits from the classes it is nested in ("main" is the top one)."""
    out = {}

    def walk(node, inherited):
        own = {tag: dict(attrs) for tag, attrs in inherited.items()}
        for child in node:
            if child.tag != "default":
                own[child.tag] = {**own.get(child.tag, {}), **child.attrib}
        out[node.get("class", "main")] = own
        for child in node.findall("default"):
            walk(child, own)

    for top in root.findall("default"):
        walk(top, {})
    return out


def _floats(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, float)


def _quat(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


@dataclass
class Link:
    """A body of a leg: where it sits on its parent, and the hinge it turns on (if any)."""
    name: str
    pos: np.ndarray
    rot: np.ndarray
    joint: str | None = None
    axis: np.ndarray | None = None
    low: float = -math.pi
    high: float = math.pi


@dataclass
class Leg:
    name: str                                # "leg_1"
    links: list[Link]                        # from the base out
    foot: np.ndarray                         # the foot site, in the last link's frame
    joints: list[str] = field(default_factory=list)

    def __post_init__(self):
        self.joints = [link.joint for link in self.links if link.joint]
        self.low = np.array([link.low for link in self.links if link.joint])
        self.high = np.array([link.high for link in self.links if link.joint])

    def forward(self, q):
        """Foot position in the base frame, and each joint's position and axis there."""
        p, r, k = np.zeros(3), np.eye(3), 0
        points, axes = [], []
        for link in self.links:
            p = p + r @ link.pos
            r = r @ link.rot
            if link.joint:
                points.append(p)
                axes.append(r @ link.axis)
                r = r @ rotation(link.axis, q[k])
                k += 1
        return p + r @ self.foot, np.array(points), np.array(axes)

    def inverse(self, target, q, iterations=30, tolerance=1e-5):
        """Joint angles putting the foot at `target` (base frame), starting from `q`. Damped least
        squares within the joint ranges: an unreachable target gets the closest reachable foot."""
        q = np.array(q, float)
        for _ in range(iterations):
            foot, points, axes = self.forward(q)
            error = target - foot
            if np.linalg.norm(error) < tolerance:
                break
            jac = np.cross(axes, foot - points).T  # d foot / d q
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-6 * np.eye(3), error)
            q = np.clip(q + step, self.low, self.high)
        return q


class Robot:
    """The legs of the robot in an MJCF, its standing pose, and the shape of its base."""

    def __init__(self, xml=None, stand="home"):
        xml = Path(xml or default_model())
        root = ET.parse(xml).getroot()
        self._defaults = _defaults(root)
        base = root.find("worldbody/body")
        self._parents = {child: parent for parent in base.iter("body") for child in parent.findall("body")}
        self.joint_order = [j.get("name") for j in base.iter("joint")]  # MuJoCo's qpos order
        self.legs = []
        for site in base.iter("site"):
            name = site.get("name", "")
            if re.fullmatch(r"leg_\d+_foot", name):
                chain = self._chain(base, site)
                foot = _floats(site.get("pos"), (0, 0, 0))
                self.legs.append(Leg(name.removesuffix("_foot"), chain, foot))
        self.legs.sort(key=lambda leg: int(leg.name.split("_")[1]))

        key = root.find(f"keyframe/key[@name='{stand}']")
        qpos = _floats(key.get("qpos"), ()) if key is not None else None
        values = dict(zip(self.joint_order, qpos[7:])) if qpos is not None else {}
        self.stand = [np.array([values.get(j, 0.0) for j in leg.joints]) for leg in self.legs]
        # Where each foot stands, in the world frame: the base origin is as high as it takes for
        # the lowest foot ball to touch the desk (the keyframe's base pose is ignored).
        self.feet = np.array([leg.forward(q)[0] for leg, q in zip(self.legs, self.stand)])
        radius = max((self._foot_radius(base, leg.name) for leg in self.legs), default=0.0)
        self.height = float(radius - self.feet[:, 2].min())  # base origin above the desk
        self.feet[:, 2] += self.height
        # The base's collision shape, as points in its frame: it must stay above the desk.
        self.base_points = self._collision_points(root, xml, base)

    def _attrs(self, element, body):
        """An element's attributes with those its class gives (its own class, else the childclass
        of the nearest body that sets one)."""
        cls, b = element.get("class"), body
        while cls is None and b is not None:
            cls, b = b.get("childclass"), self._parents.get(b)
        return {**self._defaults.get(cls or "main", {}).get(element.tag, {}), **element.attrib}

    def _chain(self, base, site):
        body = next(b for b in base.iter("body") if site in b.findall("site"))
        chain = []
        while body is not base:
            pos = _floats(body.get("pos"), (0, 0, 0))
            rot = _quat(_floats(body.get("quat"), (1, 0, 0, 0)))
            joint = body.find("joint")
            attrs = self._attrs(joint, body) if joint is not None else {}
            if joint is not None and attrs.get("type", "hinge") == "hinge":
                low, high = _floats(attrs.get("range"), (-math.pi, math.pi))
                axis = _floats(attrs.get("axis"), (0, 0, 1))
                chain.append(Link(body.get("name"), pos, rot, joint.get("name"), axis / np.linalg.norm(axis), low, high))
            else:
                chain.append(Link(body.get("name"), pos, rot))
            body = self._parents[body]
        return chain[::-1]

    def _foot_radius(self, base, leg):
        for body in base.iter("body"):
            for geom in body.findall("geom"):
                if geom.get("name") == f"{leg}_foot_collision":
                    return float(_floats(self._attrs(geom, body).get("size"), (0,))[0])
        return 0.0

    def _collision_points(self, root, xml, base):
        """Points on the base's *_collision geoms (meshes and boxes), in the base frame; None
        when it has none of those."""
        compiler = root.find("compiler")
        meshdir = xml.parent / (compiler.get("meshdir", "") if compiler is not None else "")
        meshes = {m.get("name"): m for m in root.iter("mesh")}
        points = []
        for geom in base.findall("geom"):
            if not geom.get("name", "").endswith("_collision"):
                continue
            attrs = self._attrs(geom, base)
            kind = attrs.get("type", "sphere")
            if kind == "mesh" and attrs.get("mesh") in meshes:
                mesh = meshes[attrs["mesh"]]
                scale = _floats(mesh.get("scale") or self._defaults.get("main", {}).get("mesh", {}).get("scale"), (1, 1, 1))
                data = (meshdir / mesh.get("file")).read_bytes()
                count = int.from_bytes(data[80:84], "little")
                local = np.frombuffer(data, STL, count=count, offset=84)["v"].reshape(-1, 3) * scale
            elif kind == "box":
                size = _floats(attrs.get("size"), (0, 0, 0))
                local = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * size
            else:
                continue
            rot = _quat(_floats(attrs.get("quat"), (1, 0, 0, 0)))
            points.append(local @ rot.T + _floats(attrs.get("pos"), (0, 0, 0)))
        return np.unique(np.concatenate(points), axis=0) if points else None

    def clearance(self, body):
        """How high the lowest point of the base is above the desk with the body at `body`
        (offset from standing, as in solve()); None if the model gives no base shape."""
        if self.base_points is None:
            return None
        r = rpy(*body[3:])
        return float(self.height + body[2] + (self.base_points @ r[2]).min())

    def solve(self, body, feet, guess=None):
        """Joint angles for a body pose and foot positions.

        body: (x, y, z, roll, pitch, yaw) of the base, from its standing pose (m, rad).
        feet: each foot's position in the world frame, (n, 3).
        guess: joint angles per leg to start from (the last solution keeps the motion smooth).
        Returns the joint angles per leg, and how far each foot is from its target (m).
        """
        r = rpy(*body[3:])
        origin = np.array([body[0], body[1], self.height + body[2]])
        guess = guess if guess is not None else self.stand
        angles, misses = [], []
        for leg, foot, q in zip(self.legs, feet, guess):
            local = r.T @ (foot - origin)
            q = leg.inverse(local, q)
            angles.append(q)
            misses.append(np.linalg.norm(leg.forward(q)[0] - local))
        return angles, np.array(misses)

    def by_name(self, angles):
        return {j: float(a) for leg, q in zip(self.legs, angles) for j, a in zip(leg.joints, q)}
