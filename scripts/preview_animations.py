# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mujoco>=3.2", "pillow", "imageio[ffmpeg]"]
# ///
"""Watch the pet animations (h3215/software/core/h3215_core/h3215_core/animations.py) on the
simulated robot. From the repository folder, on any PC with uv:

    uv run scripts/preview_animations.py                               every animation, checked
    uv run scripts/preview_animations.py --video animations.mp4        every animation, as a video
    uv run scripts/preview_animations.py nod dance --view              some, in MuJoCo's viewer
    uv run scripts/preview_animations.py --pet 90 --video pet.mp4      the pet on its own for 90 s,
                                                                       with a face, a touch and a low battery

The robot is h3215/hardware/h3215_description/mjcf/h3215.xml on a floor, with an STS3215 on each
joint as training has them (h3215_train/robot.py): position actuators with the servo's torque
track the joint angles at 50 Hz, as the robot's control loop will. Each animation gets a
line of checks: how much of it this body could play (the Player plays it smaller where the legs
can't follow or the base would touch the desk), its fastest joint (an STS3215 turns at most about
4.7 rad/s, less under load), the worst tracking error, how far the planted feet slipped, and what
touched: parts of the robot, or the body and the desk.
"""
import argparse
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "h3215" / "software" / "core" / "h3215_core"))
from h3215_core.animations import ANIMATIONS, Pet, Player  # noqa: E402
from h3215_core.kinematics import Robot, default_model  # noqa: E402

MODEL = default_model()

CONTROL_DT = 0.02  # s, 50 Hz like the robot
FPS = 30
SIZE = (480, 640)  # video height, width


# STS3215 (h3215/software/training/src/h3215_train/robot.py). The model has no actuators:
# training adds them, and so does this script.
ARMATURE = 0.028  # kg*m^2
VISCOUS_DAMPING = 0.60  # N*m*s/rad
FRICTIONLOSS = 0.052  # N*m
STIFFNESS = 110.0  # N*m/rad
STALL_TORQUE = 2.94  # N*m


def scene(desk=False):
    """The model on a floor under a sky, an STS3215 on each joint. With desk, the floor is a
    warm wooden top under soft room light, for the videos."""
    spec = mujoco.MjSpec.from_file(str(MODEL))
    sky = ([0.93, 0.91, 0.87], [0.55, 0.53, 0.50]) if desk else ([0.3, 0.5, 0.7], [0, 0, 0])
    spec.add_texture(
        name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=sky[0], rgb2=sky[1], width=512, height=3072,
    )
    ground = ([0.62, 0.45, 0.30], [0.60, 0.43, 0.28], [0.55, 0.39, 0.25]) if desk else (
        [0.2, 0.3, 0.4], [0.1, 0.2, 0.3], [0.8, 0.8, 0.8])
    spec.add_texture(
        name="groundplane", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        mark=mujoco.mjtMark.mjMARK_EDGE, rgb1=ground[0], rgb2=ground[1], markrgb=ground[2], width=300, height=300,
    )
    material = spec.add_material(
        name="groundplane", texuniform=True, texrepeat=[2, 2] if desk else [5, 5], reflectance=0.08 if desk else 0.2
    )
    material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "groundplane"
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], material="groundplane")
    light = spec.worldbody.add_light(pos=[0, 0, 1.5], dir=[0, 0, -1])
    if hasattr(mujoco, "mjtLightType"):  # MuJoCo 3.3 and later
        light.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    else:
        light.directional = True
    spec.visual.headlight.diffuse = [0.6] * 3
    spec.visual.headlight.ambient = [0.3] * 3
    spec.visual.headlight.specular = [0] * 3
    for joint in spec.joints:
        if joint.type != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        joint.armature, joint.frictionloss = ARMATURE, FRICTIONLOSS
        # A number before MuJoCo 3.5, coefficients of a polynomial since.
        joint.damping = [VISCOUS_DAMPING, 0, 0] if np.ndim(joint.damping) else VISCOUS_DAMPING
        actuator = spec.add_actuator(name=joint.name, trntype=mujoco.mjtTrn.mjTRN_JOINT, target=joint.name)
        actuator.set_to_position(kp=STIFFNESS)
        actuator.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
        actuator.forcerange = [-STALL_TORQUE, STALL_TORQUE]
    return spec.compile()


class Sim:
    def __init__(self, player, desk=False):
        self.model = scene(desk)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        self.data.ctrl[:] = [self.data.qpos[self.model.jnt_qposadr[self.model.actuator_trnid[u, 0]]] for u in range(self.model.nu)]
        mujoco.mj_forward(self.model, self.data)
        self.player = player
        m = self.model
        self.actuators = {m.joint(m.actuator_trnid[u, 0]).name: u for u in range(m.nu)}
        self.qadr = {name: m.joint(name).qposadr[0] for name in self.actuators}
        self.feet = [m.site(f"{leg.name}_foot").id for leg in player.robot.legs]
        self.substeps = round(CONTROL_DT / m.opt.timestep)
        self.floor = m.geom("floor").id
        self.base = m.body("base").id
        self.last = None
        self.stats = {}

    def step(self):
        """One control step: new targets, then physics until the next."""
        targets = self.player.update(CONTROL_DT)
        for name, q in targets.items():
            self.data.ctrl[self.actuators[name]] = q
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
        self._check(targets)

    def _check(self, targets):
        name = self.player.current.name if self.player.current else "(breathing)"
        s = self.stats.get(name)
        if s is None or s["ended"]:
            s = self.stats[name] = dict(
                speed=0.0, error=0.0, slip=0.0, scale=1.0, touch=False, self=set(), ended=False,
                start=self.data.site_xpos[self.feet][:, :2].copy(),
            )
            for other in self.stats.values():
                if other is not s:
                    other["ended"] = True
        if self.last is not None:
            speed = max(abs(q - self.last[j]) for j, q in targets.items()) / CONTROL_DT
            s["speed"] = max(s["speed"], speed)
        self.last = targets
        s["error"] = max(s["error"], max(abs(self.data.qpos[self.qadr[j]] - q) for j, q in targets.items()))
        s["scale"] = min(s["scale"], self.player.scale)
        drift = np.linalg.norm(self.data.site_xpos[self.feet][:, :2] - s["start"], axis=1)
        s["slip"] = max(s["slip"], float(drift.max(initial=0.0)))
        for c in self.data.contact[: self.data.ncon]:
            bodies = {self.model.geom_bodyid[c.geom1], self.model.geom_bodyid[c.geom2]}
            if self.floor in (c.geom1, c.geom2):
                s["touch"] |= self.base in bodies
            else:
                s["self"].add(" - ".join(sorted(self.model.body(b).name for b in bodies)))

    def report(self):
        print(f"{'animation':14s} {'played':>7s} {'fastest joint':>14s} {'tracking':>9s} {'foot slip':>10s}  touching")
        for name, s in self.stats.items():
            print(
                f"{name:14s} {s['scale'] * 100:6.0f}% {s['speed']:9.1f} rad/s {np.degrees(s['error']):6.1f} deg"
                f" {s['slip'] * 1000:7.1f} mm  {', '.join(sorted(s['self']) + (['body on the desk'] if s['touch'] else []))}"
            )


def video(sim, seconds, path, events=()):
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont

    renderer = mujoco.Renderer(sim.model, *SIZE)
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = 0.6, 145, -16
    camera.lookat[:] = sim.data.qpos[:3]
    font = ImageFont.load_default(size=22)
    small = ImageFont.load_default(size=15)
    writer = imageio.get_writer(path, fps=FPS, codec="libx264", quality=6, macro_block_size=16)
    t, next_frame, caption = 0.0, 0.0, ""
    events = sorted(events)
    while t < seconds:
        while events and events[0][0] <= t:
            _, label, fire = events.pop(0)
            fire()
            caption = label
        sim.step()
        t += CONTROL_DT
        if t >= next_frame:
            next_frame += 1 / FPS
            camera.lookat[:] = 0.95 * camera.lookat + 0.05 * sim.data.qpos[:3]
            camera.lookat[2] = 0.07
            renderer.update_scene(sim.data, camera)
            image = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(image)
            current = sim.player.current
            if current and current.name != "idle":
                draw.text((16, 12), current.name.replace("_", " "), font=font, fill=(40, 40, 48))
                draw.text((16, 42), current.about.split("\n")[0][:84], font=small, fill=(70, 70, 80))
            if caption:
                draw.text((16, SIZE[0] - 34), caption, font=font, fill=(150, 60, 20))
            writer.append_data(np.asarray(image))
    writer.close()
    print(f"wrote {path} ({seconds:.0f} s)")


def view(sim, seconds, events=()):
    import mujoco.viewer

    events = sorted(events)
    with mujoco.viewer.launch_passive(sim.model, sim.data) as v:
        start, t = time.time(), 0.0
        while v.is_running() and t < seconds:
            while events and events[0][0] <= t:
                _, label, fire = events.pop(0)
                print(f"{t:5.1f} s: {label}")
                fire()
            sim.step()
            t += CONTROL_DT
            v.sync()
            time.sleep(max(0.0, start + t - time.time()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help=f"animations to play (default: all): {', '.join(ANIMATIONS)}")
    ap.add_argument("--pet", type=float, metavar="SECONDS", help="leave the pet on its own this long instead")
    ap.add_argument("--video", type=Path, help="write an MP4 here")
    ap.add_argument("--view", action="store_true", help="play in MuJoCo's viewer")
    ap.add_argument("--seed", type=int, default=3, help="the pet's random choices")
    args = ap.parse_args()

    robot = Robot()
    events = []
    if args.pet:
        player = Pet(robot, seed=args.seed)
        seconds = args.pet
        events = [
            (seconds * 0.25, "a face appears", player.see_face),
            (seconds * 0.45, "someone touches it", player.touched),
            (seconds * 0.65, "battery at 15%", lambda: player.battery(0.15)),
        ]
    else:
        player = Player(robot)
        names = args.names or [n for n in ANIMATIONS if n != "idle"]
        for name in names:
            player.play(name)
            player.play("idle")
        seconds = sum(ANIMATIONS[n].duration + ANIMATIONS["idle"].duration for n in names)

    sim = Sim(player, desk=bool(args.video))
    if args.video:
        video(sim, seconds, args.video, events)
    elif args.view:
        view(sim, seconds, events)
    else:
        while sim.player.busy:
            sim.step()
    sim.report()


if __name__ == "__main__":
    main()
