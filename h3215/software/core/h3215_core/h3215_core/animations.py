"""Pet animations: what the robot does on the desk when it isn't walking.

An animation moves only the body: its offset from the standing pose (x, y, z in m; roll, pitch,
yaw in rad) as a function of time. The legs follow: Robot.solve() finds the joint angles that keep
every foot where it stands, for whatever legs the model has. So the animations keep working when
the body or the legs change: where the legs can't follow, or the base would touch the desk, the
Player plays the animation smaller, as much as it takes. Leg gestures (a wave, a tap) aren't
animations: they are for IK targets or a learned policy.

Every animation starts and ends in the standing pose, so any can follow any other, and a slow
breath runs under all of them.

    from h3215_core.animations import Pet
    pet = Pet()
    pet.play("nod")              # or let it choose: idle animations come by themselves
    pet.see_face()               # events: see_face, lose_face, touched, battery
    targets = pet.update(0.02)   # every control step: {joint name: angle (rad)}

Angles are the model's joint angles (see the top of h3215_description/mjcf/h3215.xml); the servo
calibration maps them to the servos.

The robot looks with its body: the camera is fixed in the front of it, so looking up is the front
rising (a negative pitch), looking left a positive yaw.
"""
from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .kinematics import Robot

MM, DEG = 0.001, math.pi / 180
TURN = 12  # deg: how far the body turns with its feet planted (the coxas turn about twice that)
REACH = 0.0005  # m: a foot farther than this from where it stands is out of reach
DESK = 0.005  # m: the base's lowest point stays this high above the desk
FIT_STEPS = 7  # halvings when an animation must be played smaller: within 1% of the most that fits
# rad/s: no joint moves faster; where an animation would need it, the body lags behind instead.
# An STS3215 turns 4.7 rad/s without load, about 2-3 carrying the robot.
SPEED = 3.0


# ---------------------------------------------------------------- timing curves
def smooth(x):
    """0 to 1 with zero speed at both ends."""
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def spring(x):
    """0 to 1 overshooting by 7% on the way: lively, like a small animal moving. Like smooth(), it
    starts and ends at rest, so the servos never get a kick."""
    x = min(max(x, 0.0), 1.0)
    return smooth(x) + 6 * x * x * (1 - x) ** 2


def window(t, start, end, rise=0.3, fall=0.3, curve=smooth):
    """0 before start, up to 1 over `rise` seconds, 1 until the fall, back to 0 at `end`."""
    if t <= start or t >= end:
        return 0.0
    return min(curve((t - start) / rise), smooth((end - t) / fall))


def keys(t, points, curve=smooth):
    """Value at t through (time, value) points, eased between each pair."""
    if t <= points[0][0]:
        return points[0][1]
    for (t0, v0), (t1, v1) in zip(points, points[1:]):
        if t <= t1:
            return v0 + (v1 - v0) * curve((t - t0) / (t1 - t0))
    return points[-1][1]


def wave(t, hz, phase=0.0):
    return math.sin(2 * math.pi * (hz * t + phase))


# ---------------------------------------------------------------- body poses
def body(**offsets):
    """A body offset from standing: body(z=-10 * MM, pitch=5 * DEG)."""
    p = np.zeros(6)
    for k, v in offsets.items():
        p["x y z roll pitch yaw".split().index(k)] = v
    return p


@dataclass
class Animation:
    name: str
    duration: float  # s
    about: str
    pose: Callable[[float], np.ndarray]  # time (s) -> body offset


# ---------------------------------------------------------------- the animations
def breathe(t):
    """Under everything: a slow breath, the body rising 2 mm and the nose a little."""
    b = wave(t, 0.28)
    return body(z=2 * MM * b, pitch=-0.6 * DEG * b)


def idle(t):
    return body()


def look_around(t):
    yaw = keys(t, [(0, 0), (1.0, TURN), (2.2, TURN), (3.4, -TURN), (4.6, -TURN), (5.6, 0)], spring)
    tilt = 7 * (window(t, 1.1, 2.2, 0.3, 0.3) - window(t, 3.6, 4.6, 0.3, 0.3))
    up = window(t, 0.2, 5.6, 0.5, 0.5)
    return body(yaw=yaw * DEG, roll=-tilt * DEG, pitch=-6 * DEG * up, x=5 * MM * up)


def curious_tilt(t):
    """Like a puppy hearing a new sound: nose up, head tilted one way, then the other."""
    up = window(t, 0, 3.9, 0.4, 0.5)
    tilt = keys(t, [(0, 0), (0.3, 0), (0.75, 13), (1.6, 13), (2.35, -9), (3.1, -9), (3.6, 0)], spring)
    return body(pitch=-8 * DEG * up, roll=tilt * DEG, x=10 * MM * up, z=6 * MM * up)


def look_up(t):
    """Looks up at you: the rear crouches and the front rises."""
    up = window(t, 0, 4.0, 0.7, 0.8, spring)
    nod = 1.5 * DEG * wave(t, 1.2) * window(t, 1.2, 3.0, 0.3, 0.3)
    return body(pitch=-16 * DEG * up + nod, x=-12 * MM * up, z=-8 * MM * up)


def happy_wiggle(t):
    """Wags its whole body, like a tail, and bounces."""
    on = window(t, 0, 3.6, 0.3, 0.5)
    w = wave(t, 1.8)
    return body(
        yaw=6 * DEG * w * on,
        y=6 * MM * wave(t, 1.8, 0.25) * on,
        roll=3 * DEG * w * on,
        z=(4 * MM * w**2 + 4 * MM) * on,
        pitch=-4 * DEG * on,
    )


def tap_tap(t):
    """Excited: quick bounces with the nose down, rocking side to side as if drumming."""
    on = window(t, 0, 3.0, 0.3, 0.4)
    beat = window(t, 0.3, 2.7, 0.2, 0.2)
    return body(
        pitch=-5 * DEG * on,
        x=-8 * MM * on,
        z=4 * MM * on * wave(t, 1.5) ** 2,
        roll=2.5 * DEG * wave(t, 1.5) * beat,
    )


def stretch(t):
    """Stretches like a cat: front down and back, then the rear, then a little shake."""
    bow = window(t, 0, 2.4, 0.8, 0.6)
    rear = window(t, 2.2, 4.4, 0.8, 0.6)
    tremble = 0.6 * DEG * wave(t, 7) * (window(t, 0.8, 1.9, 0.2, 0.2) + window(t, 3.0, 3.9, 0.2, 0.2))
    p = body(pitch=11 * DEG * bow - 9 * DEG * rear + tremble, x=-14 * MM * bow + 14 * MM * rear, z=-14 * MM * (bow + rear))
    return p + shake(t - 4.6) * window(t, 4.5, 6.3, 0.15, 0.1)


def shake(t):
    """Shakes itself like a wet dog: quick rolls that die down."""
    if t < 0:
        return body()
    fade = math.exp(-1.8 * t) * smooth(t / 0.4)
    return body(roll=4.5 * DEG * wave(t, 3.5) * fade, yaw=2 * DEG * wave(t, 3.5, 0.25) * fade, z=3 * MM * fade)


def nod(t):
    """Yes: two nods."""
    return body(pitch=keys(t, [(0, 0), (0.3, 6), (0.6, -4), (0.9, 6), (1.2, -3), (1.6, 0)]) * DEG)


def no(t):
    """No: shakes its head (the whole body turns) side to side."""
    return body(yaw=TURN * 0.7 * DEG * wave(t, 1.8) * window(t, 0, 1.8, 0.2, 0.4))


def startle(t):
    """Something surprised it: a quick jump back into a crouch, a freeze, then it relaxes."""
    back = keys(t, [(0, 0), (0.4, 1), (1.4, 1), (3.0, 0)], spring)
    tremble = 0.8 * DEG * wave(t, 9) * window(t, 0.4, 1.4, 0.1, 0.3)
    return body(x=-15 * MM * back, z=-12 * MM * back, pitch=-7 * DEG * back + tremble)


def sad(t):
    """Low battery: sinks, hangs its head and sighs."""
    down = window(t, 0, 6.0, 1.5, 1.5)
    sigh = keys(t, [(0, 0), (2.2, 0), (2.9, 1), (4.0, 0)])
    return body(z=(-28 * MM + 8 * MM * sigh) * down, pitch=9 * DEG * down, x=-6 * MM * down)


def dance(t):
    """Dances in place: sways, turns and bounces to the beat."""
    on = window(t, 0, 6.0, 0.6, 0.6)
    beat = 1.6
    bounce = max(0.0, wave(t, beat)) * window(t, 0.6, 5.4, 0.3, 0.3)
    return body(
        roll=4 * DEG * wave(t, beat / 2) * on,
        yaw=6 * DEG * wave(t, beat / 4) * on,
        z=5 * MM * on + 5 * MM * bounce,
    )


# Sinks this far, or as close to the desk as the base can get (the Player keeps it clear).
SLEEP_DROP = 50 * MM


def sleep(t, duration=12.0):
    """Crouches low, sleeps breathing slowly, then gets up with a stretch."""
    down = keys(t, [(0, 0), (2.5, 1), (duration - 2.5, 1), (duration - 0.8, 0)])
    breath = wave(t, 0.18) * window(t, 2.5, duration - 2.5, 1.0, 1.0)
    head = 4 * DEG * down
    wake = window(t, duration - 1.6, duration, 0.6, 0.8, spring)
    return body(z=-SLEEP_DROP * down + 3 * MM * breath, pitch=head - 7 * DEG * wake, x=-4 * MM * down)


def _make(name, duration, fn):
    return Animation(name, duration, (fn.__doc__ or "").strip(), fn)


ANIMATIONS = {a.name: a for a in [
    _make("idle", 1.5, idle),
    _make("look_around", 5.7, look_around),
    _make("curious_tilt", 3.9, curious_tilt),
    _make("look_up", 4.0, look_up),
    _make("happy_wiggle", 3.6, happy_wiggle),
    _make("tap_tap", 3.0, tap_tap),
    _make("stretch", 6.3, stretch),
    _make("shake", 1.8, shake),
    _make("nod", 1.6, nod),
    _make("no", 1.8, no),
    _make("startle", 3.0, startle),
    _make("sad", 6.0, sad),
    _make("dance", 6.0, dance),
    _make("sleep", 12.0, sleep),
]}


# ---------------------------------------------------------------- playing them
BLEND = 0.5  # s: an animation cut short fades into the next over this long


class Player:
    """Plays animations one after the other over the breath, and gives the joint angles."""

    def __init__(self, robot=None, breathing=True):
        self.robot = robot or Robot()
        self.queue = deque()
        self.current, self.t, self.clock = None, 0.0, 0.0
        self.breathing = breathing
        self.angles = [q.copy() for q in self.robot.stand]
        self.last = self.start = body()
        self.played = body()  # the body offset the angles give
        self.miss = 0.0  # worst foot miss of the last update, m
        self.scale = 1.0  # how much of the last pose fit: below 1 the body did less than asked

    def play(self, name, now=False):
        """Queue an animation, or with now=True cut the current one short and play this next."""
        if now:
            self.queue.clear()
            self.current = None
        self.queue.append(ANIMATIONS[name])

    @property
    def busy(self):
        return self.current is not None or bool(self.queue)

    def pose(self):
        """The body offset asked for now."""
        p = body()
        if self.current is not None:
            p = self.current.pose(self.t)
            k = smooth(self.t / BLEND)  # from where the last animation left off
            p = p * k + self.start * (1 - k)
        self.last = p
        if self.breathing:
            p = p + breathe(self.clock)
        return p

    def update(self, dt):
        """Advance by dt seconds: {joint name: angle} to send to the servos."""
        self.clock += dt
        self.t += dt
        if self.current is not None and self.t >= self.current.duration:
            self.current = None
        if self.current is None and self.queue:
            self.current, self.t, self.start = self.queue.popleft(), 0.0, self.last
        offset = self.pose()
        angles, self.miss, self.scale = self.fit(offset)
        speed = max(float(np.abs(a - b).max()) for a, b in zip(angles, self.angles)) / dt
        if speed > SPEED:
            # Too fast for the servos: the body goes part of the way, and catches up later.
            offset = self.played + (offset * self.scale - self.played) * SPEED / speed
            angles, self.miss, k = self.fit(offset)
            self.scale *= k
        else:
            offset = offset * self.scale
        self.angles, self.played = angles, offset
        return self.robot.by_name(self.angles)

    def fit(self, offset):
        """Joint angles for a body offset, scaled down as little as it takes for every foot to
        stay where it stands and the base to stay above the desk. Returns the angles, the worst
        foot miss and the scale that fits."""
        angles, miss, ok = self._try(offset)
        if ok:
            return angles, miss, 1.0
        best = self._try(offset * 0.0)[:2]  # standing always fits
        low, high = 0.0, 1.0
        for _ in range(FIT_STEPS):
            k = (low + high) / 2
            angles, miss, ok = self._try(offset * k)
            if ok:
                low, best = k, (angles, miss)
            else:
                high = k
        return best[0], best[1], low

    def _try(self, offset):
        angles, misses = self.robot.solve(offset, self.robot.feet, self.angles)
        clearance = self.robot.clearance(offset)
        miss = float(misses.max())
        return angles, miss, miss < REACH and (clearance is None or clearance >= DESK)


class Pet(Player):
    """A Player that behaves on its own: idle animations every so often, reactions to events.

    It picks idle animations at random, more often when it is in a good mood. Seeing your face
    makes it look up and wiggle; a touch makes it happy; a low battery makes it sad, then sleepy.
    """

    IDLE = {"look_around": 3, "curious_tilt": 2, "stretch": 1, "tap_tap": 1, "shake": 1, "nod": 1, "dance": 0.5}

    def __init__(self, robot=None, seed=None):
        super().__init__(robot)
        self.random = random.Random(seed)
        self.mood = 0.5   # 0 sad .. 1 happy
        self.energy = 1.0  # battery, 0 .. 1
        self.next_idle = self.random.uniform(2, 5)
        self.asleep = False

    def see_face(self):
        self.mood = min(1.0, self.mood + 0.2)
        if not self.asleep:
            self.play("look_up", now=True)
            self.play("happy_wiggle" if self.mood > 0.6 else "curious_tilt")

    def lose_face(self):
        self.play("look_around")

    def touched(self):
        self.mood = min(1.0, self.mood + 0.3)
        if self.asleep:
            self.asleep = False
            self.play("startle", now=True)
        else:
            self.play("happy_wiggle", now=True)

    def battery(self, level):
        """Battery charge, 0 to 1."""
        if level < 0.2 <= self.energy:
            self.play("sad", now=True)
            self.play("sleep")
        self.energy = level

    def update(self, dt):
        if not self.busy:
            self.next_idle -= dt
            if self.next_idle <= 0:
                self.play(self._pick())
                self.next_idle = self.random.uniform(3, 10) * (1.5 - self.mood)
            self.mood += (0.5 - self.mood) * dt / 60  # moods fade in a minute or so
        self.asleep = self.current is not None and self.current.name == "sleep"
        return super().update(dt)

    def _pick(self):
        if self.energy < 0.2:
            return "sleep"
        names = list(self.IDLE)
        weights = [w * (1 + self.mood if n in ("dance", "tap_tap") else 1) for n, w in self.IDLE.items()]
        return self.random.choices(names, weights)[0]
