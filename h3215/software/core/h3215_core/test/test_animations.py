"""The animations on the robot's model and on other bodies: they only move the body, so changing
the legs must not break them. Needs numpy only.

    cd h3215/software/core/h3215_core && python -m pytest test/test_animations.py
"""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from h3215_core.animations import ANIMATIONS, DESK, REACH, SPEED, Pet, Player
from h3215_core.kinematics import Robot, default_model

DT = 0.04  # s: coarser than the robot's 50 Hz, to keep the test quick


def variant(tmp_path, drop=(), tibia=1.0):
    """The model with some legs removed and the tibias stretched, written next to the test."""
    tree = ET.parse(default_model())
    root = tree.getroot()
    compiler = root.find("compiler")
    compiler.set("meshdir", str((default_model().parent / compiler.get("meshdir", "")).resolve()))
    base = root.find("worldbody/body")
    joints = [j.get("name") for j in base.iter("joint")]
    for leg in drop:
        base.remove(base.find(f"body[@name='leg_{leg}_link_1']"))
    kept = [j.get("name") for j in base.iter("joint")]
    for key in root.iter("key"):
        qpos = key.get("qpos").split()
        values = dict(zip(joints, qpos[7:]))
        key.set("qpos", " ".join(qpos[:7] + [values[j] for j in kept]))
    for site in base.iter("site"):
        if site.get("name", "").endswith("_foot"):
            site.set("pos", " ".join(str(float(v) * tibia) for v in site.get("pos").split()))
    path = tmp_path / "variant.xml"
    tree.write(path)
    return Robot(path)


def play(robot, names):
    """Plays the animations; checks every step that the feet stay put, the base clears the desk,
    the joints stay in range and move no faster than SPEED."""
    player = Player(robot)
    for name in names:
        player.play(name)
    last = [q.copy() for q in player.angles]
    scales = []
    while player.busy:
        player.update(DT)
        assert player.miss < REACH
        clearance = robot.clearance(player.played)
        assert clearance is None or clearance >= DESK - 1e-6
        for leg, q, q0 in zip(robot.legs, player.angles, last):
            assert np.all(q >= leg.low - 1e-9) and np.all(q <= leg.high + 1e-9)
            assert np.abs(q - q0).max() / DT <= SPEED * 1.1
        last = [q.copy() for q in player.angles]
        scales.append(player.scale)
    return min(scales)


def test_model():
    robot = Robot()
    assert len(robot.legs) == 6 and robot.height > 0
    assert robot.base_points is not None and robot.clearance(np.zeros(6)) > DESK
    for name in ANIMATIONS:
        play(robot, [name])


@pytest.mark.parametrize("drop, tibia", [((2, 5), 1.0), ((), 1.3)])
def test_other_bodies(tmp_path, drop, tibia):
    """Four legs, or longer tibias: the same animations, played as large as each body allows."""
    robot = variant(tmp_path, drop, tibia)
    assert len(robot.legs) == 6 - len(drop)
    for name in ANIMATIONS:
        play(robot, [name])


def test_pet():
    pet = Pet(seed=1)
    for step in range(int(60 / DT)):
        if step == int(10 / DT):
            pet.see_face()
        if step == int(30 / DT):
            pet.battery(0.1)
        targets = pet.update(DT)
    assert set(targets) == {j for leg in pet.robot.legs for j in leg.joints}
    assert pet.asleep or pet.current is not None
