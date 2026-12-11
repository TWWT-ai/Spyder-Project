r"""Animate the Spyder with servo-like joint motion that stops where real parts would collide.

Run from this folder:
  python animate_spyder.py                      plays the built-in move sequence in a window, on a loop
  python animate_spyder.py --sliders            drive all 18 joints with sliders; blocked joints stop
  python animate_spyder.py --sequence moves.json    play your own moves (format below)
  python animate_spyder.py --direct --gif previews/spyder_animate.gif    save the sequence as a GIF
  python animate_spyder.py --sweep              print how far each joint turns from home, past its limits, before parts touch

The body is held in the air. Every joint moves like a hobby servo: it speeds up, cruises at the
servo speed from spyder.urdf and slows down into its target. Before each step the collision guard
places the real part meshes (every shell of main.stl, screws included) at the next pose and checks
them with FCL. A joint whose next step would make parts of different links touch stops at the last
clear angle, found to about 0.05 deg; the touching parts turn red and the console names them. The
other joints carry on, and a stopped joint moves again as soon as its target lets it back away.

A sequence file is a JSON list of moves. Each move sets targets in degrees and waits until every
joint has arrived or stopped, then holds for "hold" seconds:
  [{"set": {"fr_coxa_yaw": 40, "mr_coxa_yaw": -40}, "hold": 0.5},
   {"set": {"all": 0}}]
"all" sets every joint. Joints a move does not name keep their current target.

Needs python-fcl (pip install python-fcl) in addition to requirements.txt.
"""
from pathlib import Path
import argparse
import json
import math
import time

import numpy as np
import pybullet as p

import simulate_spyder as sim
from build_spyder import read_stl, split_shells

ROOT = Path(__file__).resolve().parent
CONFIG = json.loads((ROOT / "spyder.json").read_text(encoding="utf-8"))
CONTROL_STEP = 1 / 120  # s: the guard checks every step of every moving joint at this rate.
SERVO_ACCELERATION = 40.0  # rad/s^2: about 0.13 s to full speed; illustrative, not a measured servo value.
BISECTIONS = 7  # Halvings of a blocked step: 5.2 rad/s / 120 Hz / 2^7 is under 0.02 deg.
HIGHLIGHT = [0.95, 0.1, 0.1, 1]
GIF_CAMERA_YAW = 125  # deg
ARRIVED = math.radians(0.05)

DEFAULT_SEQUENCE = [
    {"set": {"all": 0}, "hold": 0.3},
    # One leg through each joint, one joint at a time.
    {"set": {"fr_coxa_yaw": 45}, "hold": 0.2},
    {"set": {"fr_coxa_yaw": -45}, "hold": 0.2},
    {"set": {"fr_coxa_yaw": 0, "fr_femur_pitch": -60}, "hold": 0.2},
    {"set": {"fr_femur_pitch": 60}, "hold": 0.2},
    {"set": {"fr_femur_pitch": 0, "fr_tibia_pitch": 50}, "hold": 0.2},
    {"set": {"fr_tibia_pitch": -90}, "hold": 0.5},
    {"set": {"fr_tibia_pitch": 0}, "hold": 0.2},
    # Neighbouring legs swing towards each other until their parts meet.
    {"set": {"fr_coxa_yaw": -55, "mr_coxa_yaw": 55}, "hold": 1.5},
    {"set": {"fr_coxa_yaw": 0, "mr_coxa_yaw": 0}, "hold": 0.2},
    # A wave down the left side, all three joints moving together.
    {"set": {"fl_coxa_yaw": 30, "fl_femur_pitch": -50, "fl_tibia_pitch": 40}, "hold": 0.1},
    {"set": {"ml_coxa_yaw": -30, "ml_femur_pitch": -50, "ml_tibia_pitch": 40,
             "fl_coxa_yaw": 0, "fl_femur_pitch": 0, "fl_tibia_pitch": 0}, "hold": 0.1},
    {"set": {"rl_coxa_yaw": -30, "rl_femur_pitch": -50, "rl_tibia_pitch": 40,
             "ml_coxa_yaw": 0, "ml_femur_pitch": 0, "ml_tibia_pitch": 0}, "hold": 0.1},
    {"set": {"all": 0}, "hold": 0.5},
]


def matrix(position, orientation):
    transform = np.eye(4)
    transform[:3, :3] = np.array(p.getMatrixFromQuaternion(orientation)).reshape(3, 3)
    transform[:3, 3] = position
    return transform


def rotation(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    transform = np.eye(4)
    transform[:3, :3] = np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k
    return transform


class CollisionGuard:
    """Exact mesh contact between the robot's moving bodies, from joint angles alone."""

    def __init__(self, spyder):
        import fcl  # Imported here so the other simulation scripts do not need it.

        self.fcl = fcl
        robot = spyder.id
        spyder.pose({name: 0.0 for name in spyder.joints})
        body_world = matrix(*spyder.body_pose())
        world = {"body": body_world}
        rigid = {"body": "body"}  # Each link's rigid body: the nearest link behind a revolute joint.
        self.chain = []  # (joint, parent body, child body, child at zero relative to parent, axis)
        for index in range(p.getNumJoints(robot)):
            info = p.getJointInfo(robot, index)
            link, parent = info[12].decode(), info[16]
            parent_link = "body" if parent < 0 else p.getJointInfo(robot, parent)[12].decode()
            world[link] = matrix(*p.getLinkState(robot, index, computeForwardKinematics=True)[4:6])
            if info[2] == p.JOINT_REVOLUTE:
                rigid[link] = link
                parent_body = rigid[parent_link]
                # Bullet gives the axis in the link's inertial frame; the URDF link frame is wanted.
                inertial = np.array(p.getMatrixFromQuaternion(p.getDynamicsInfo(robot, index)[4])).reshape(3, 3)
                self.chain.append((info[1].decode(), parent_body, link,
                                   np.linalg.inv(world[parent_body]) @ world[link], inertial @ np.array(info[13])))
            else:
                rigid[link] = rigid[parent_link]
        self.bodies = ["body"] + [child for _, _, child, _, _ in self.chain]
        self.downstream = {}  # Bodies that move when a joint turns.
        for joint, _, child, _, _ in reversed(self.chain):
            moved = {child}
            for other, parent, grandchild, _, _ in self.chain:
                if parent == child:
                    moved |= self.downstream[other]
            self.downstream[joint] = moved

        self.objects = {body: [] for body in self.bodies}
        self.label, self.visual = {}, {}
        self.models = []
        for group in list(CONFIG["groups"]) + ["body"]:
            triangles = read_stl(ROOT / "meshes" / "spyder" / f"{group}.stl")
            shells = split_shells(triangles * 1000)  # split_shells merges points 0.001 apart: work in mm.
            for leg in (["body"] if group == "body" else sim.LEGS):
                link = "body" if group == "body" else f"{leg}_{CONFIG['groups'][group]['link']}"
                body = rigid[link]
                fixed = np.linalg.inv(world[body]) @ world[link]
                visual = "body_shell_visual" if group == "body" else f"{leg}_{group}_visual"
                name = "body" if group == "body" else f"{leg}_{group}"
                for shell in shells:
                    points = triangles[shell].reshape(-1, 3) @ fixed[:3, :3].T + fixed[:3, 3]
                    model = fcl.BVHModel()
                    model.beginModel(len(points), len(shell))
                    model.addSubModel(points, np.arange(len(points)).reshape(-1, 3))
                    model.endModel()
                    self.models.append(model)
                    self.objects[body].append(fcl.CollisionObject(model, fcl.Transform()))
                    self.label[id(model)], self.visual[id(model)] = name, spyder.links[visual]
        self.managers = {}
        for body, objects in self.objects.items():
            manager = fcl.DynamicAABBTreeCollisionManager()
            manager.registerObjects(objects)
            manager.setup()
            self.managers[body] = manager
        self.placed = {}
        self.ignored = set()
        # Parts already touching at home (none in the current design) are not counted as collisions.
        home = self.contacts({name: 0.0 for name in spyder.joints}, every=True)
        self.ignored = {tuple(sorted(contact[:2])) for contact in home}

    def transforms(self, angles):
        result = {"body": np.eye(4)}
        for joint, parent, child, zero, axis in self.chain:
            result[child] = result[parent] @ zero @ rotation(axis, angles.get(joint, 0.0))
        return result

    def place(self, angles):
        """Move every body that changed; return the bodies that moved."""
        moved = []
        for body, transform in self.transforms(angles).items():
            previous = self.placed.get(body)
            if previous is not None and np.allclose(previous, transform, atol=1e-12):
                continue
            self.placed[body] = transform
            pose = self.fcl.Transform(transform[:3, :3], transform[:3, 3])
            for item in self.objects[body]:
                item.setTransform(pose)
            self.managers[body].update()
            moved.append(body)
        return moved

    def contacts(self, angles, joints=None, every=False):
        """Touching parts at these angles, as (part, part, visual link, visual link) tuples.

        With `joints`, only the bodies those joints move are checked against the rest, which is
        enough when the pose before the move was clear. Without `every`, each pair of bodies
        reports at most its first contact.
        """
        self.place(angles)
        movers = set(self.bodies) if joints is None else set().union(*(self.downstream[j] for j in joints))
        pairs = {tuple(sorted((a, b))) for a in movers for b in self.bodies if a != b}
        many = 100000 if every or self.ignored else 1
        found = []
        for a, b in sorted(pairs):
            request = self.fcl.CollisionRequest(num_max_contacts=many, enable_contact=True)
            data = self.fcl.CollisionData(request, self.fcl.CollisionResult())
            self.managers[a].collide(self.managers[b], data, self.fcl.defaultCollisionCallback)
            for contact in data.result.contacts:
                pair = (self.label[id(contact.o1)], self.label[id(contact.o2)])
                if tuple(sorted(pair)) in self.ignored:
                    continue
                found.append(pair + (self.visual[id(contact.o1)], self.visual[id(contact.o2)]))
                if not every:
                    break
        return found

    def limit(self, safe, proposed):
        """Advance joints from a clear pose towards `proposed`; stop any joint whose step makes contact.

        Returns the new angles and {joint: (part, part, visual, visual)} for joints that stopped.
        """
        result, stopped = dict(safe), {}
        for joint in proposed:
            if abs(proposed[joint] - result[joint]) < 1e-12:
                continue
            free, blocked = result[joint], proposed[joint]
            trial = {**result, joint: blocked}
            hit = self.contacts(trial, [joint])
            if not hit:
                result = trial
                continue
            for _ in range(BISECTIONS):
                middle = (free + blocked) / 2
                found = self.contacts({**result, joint: middle}, [joint])
                if found:
                    blocked, hit = middle, found
                else:
                    free = middle
            result[joint] = free
            stopped[joint] = hit[0]
        self.place(result)
        return result, stopped


class ServoMotion:
    """Each joint speeds up, cruises at the servo speed and slows into its target."""

    def __init__(self, spyder, acceleration=SERVO_ACCELERATION):
        self.speed = spyder.speed
        self.limits = spyder.limits
        self.acceleration = acceleration
        self.velocity = {name: 0.0 for name in spyder.joints}

    def clamp(self, name, angle):
        lower, upper = self.limits[name]
        return min(max(angle, lower), upper)

    def step(self, angles, targets, dt):
        """Next angles towards the targets, limited by servo speed and acceleration."""
        proposed = {}
        for name, angle in angles.items():
            error = self.clamp(name, targets[name]) - angle
            if abs(error) < ARRIVED:
                proposed[name], self.velocity[name] = angle + error, 0.0
                continue
            wanted = math.copysign(min(self.speed[name], math.sqrt(2 * self.acceleration * abs(error))), error)
            change = self.acceleration * dt
            velocity = min(max(wanted, self.velocity[name] - change), self.velocity[name] + change)
            if velocity * dt * math.copysign(1, error) >= abs(error):  # Would reach or pass the target.
                proposed[name], self.velocity[name] = angle + error, 0.0
            else:
                proposed[name], self.velocity[name] = angle + velocity * dt, velocity
        return proposed

    def stop(self, name):
        self.velocity[name] = 0.0


def load_sequence(path, joints):
    moves = DEFAULT_SEQUENCE if path is None else json.loads(Path(path).read_text(encoding="utf-8"))
    result = []
    for move in moves:
        targets = {}
        for name, degrees in move.get("set", {}).items():
            names = joints if name == "all" else [name]
            if name != "all" and name not in joints:
                raise ValueError(f"Unknown joint {name!r} in the sequence; use one of {sorted(joints)} or 'all'")
            targets.update({joint: math.radians(float(degrees)) for joint in names})
        result.append((targets, float(move.get("hold", 0.0))))
    return result


class Highlighter:
    """Turns touching parts red and restores their colours when they come apart."""

    def __init__(self, spyder):
        self.robot = spyder.id
        self.colours = {data[1]: data[7] for data in p.getVisualShapeData(spyder.id)}
        self.lit = set()

    def show(self, links):
        for link in self.lit - links:
            p.changeVisualShape(self.robot, link, rgbaColor=self.colours[link])
        for link in links - self.lit:
            p.changeVisualShape(self.robot, link, rgbaColor=HIGHLIGHT)
        self.lit = set(links)


def gif_frame(width=480, height=360):
    """One GIF frame, looking at the right-hand legs where the built-in sequence makes contact."""
    from PIL import Image

    view = p.computeViewMatrixFromYawPitchRoll([0, 0, sim.HELD_HEIGHT - 0.05], 0.8, GIF_CAMERA_YAW, -28, 0, 2)
    projection = p.computeProjectionMatrixFOV(45, width / height, 0.01, 5)
    pixels = p.getCameraImage(width, height, view, projection, renderer=p.ER_TINY_RENDERER, shadow=1)[2]
    return Image.fromarray(np.asarray(pixels, dtype=np.uint8).reshape(height, width, 4)).convert("RGB")


def degrees(angle):
    return f"{math.degrees(angle):.1f} deg"


def animate(*, direct=False, sequence=None, sliders=False, seconds=None, gif=None, loop=None, quiet=False):
    """Play a sequence (or follow sliders) with the collision guard; return the stops that happened."""
    sim.connect(direct, False)
    try:
        if not direct:
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
        spyder = sim.Spyder(position=(0, 0, sim.HELD_HEIGHT), fixed_base=True)
        print("Loading the collision meshes for the guard...")
        started = time.time()
        guard = CollisionGuard(spyder)
        print(f"Guard ready: {sum(len(o) for o in guard.objects.values())} parts on {len(guard.bodies)} moving "
              f"bodies in {time.time() - started:.1f} s.")
        if guard.ignored:
            print("Already touching at home, ignored:", ", ".join(f"{a}/{b}" for a, b in sorted(guard.ignored)))
        if not direct:
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
            p.resetDebugVisualizerCamera(0.75, 35, -28, [0, 0, 0.2])
        motion = ServoMotion(spyder)
        highlighter = None if direct and gif is None else Highlighter(spyder)
        angles = {name: 0.0 for name in spyder.joints}
        targets = dict(angles)
        moves = [] if sliders else load_sequence(sequence, list(spyder.joints))
        slider_ids = sim.add_joint_sliders(spyder, {}) if sliders and not direct else {}
        loop = (not direct) if loop is None else loop
        move_index, hold_left, events, frames = -1, 0.0, [], []
        active_stops, frame_every, label = {}, max(1, round(1 / 15 / CONTROL_STEP)), None
        step, limit = 0, None if seconds is None else math.ceil(seconds / CONTROL_STEP)
        while p.isConnected() and (limit is None or step < limit):
            tick = time.time()
            if slider_ids:
                targets = sim.read_sliders(slider_ids)
            else:
                settled = all(abs(targets[n] - angles[n]) < ARRIVED or n in active_stops for n in angles) \
                    and all(v == 0.0 for v in motion.velocity.values())
                if settled:
                    hold_left -= CONTROL_STEP
                    if hold_left <= 0:
                        move_index += 1
                        if move_index >= len(moves):
                            if not loop:
                                break
                            move_index = 0
                        update, hold_left = moves[move_index]
                        targets.update(update)
            proposed = motion.step(angles, targets, CONTROL_STEP)
            # A stopped joint still pushing the same way stays where it is without a new check.
            held = {}
            for name, (contact, direction) in active_stops.items():
                if (proposed[name] - angles[name]) * direction > 0:
                    proposed[name] = angles[name]
                    motion.stop(name)
                    held[name] = (contact, direction)
            before = dict(angles)
            angles, stopped = guard.limit(angles, proposed)
            for name, contact in stopped.items():
                motion.stop(name)
                held[name] = (contact, math.copysign(1, proposed[name] - before[name]))
                if name not in active_stops:
                    events.append({"joint": name, "angle_deg": math.degrees(angles[name]),
                                   "target_deg": math.degrees(targets[name]), "parts": contact[:2]})
                    if not quiet:
                        print(f"{name} stopped at {degrees(angles[name])} (target {degrees(targets[name])}): "
                              f"{contact[0]} touches {contact[1]}")
            if held.keys() != active_stops.keys() and not direct:
                if label is not None:
                    p.removeUserDebugItem(label)
                    label = None
                if held:
                    text = "; ".join(f"{n} stopped: {c[0]} / {c[1]}" for n, (c, _) in held.items())
                    label = p.addUserDebugText(text, [0, 0, 0.45], [0.9, 0.1, 0.1], 1.1)
            active_stops = held
            spyder.pose(angles)
            if highlighter:
                highlighter.show({link for c, _ in active_stops.values() for link in c[2:]})
            if gif is not None and step % frame_every == 0:
                frames.append(gif_frame())
            step += 1
            if not direct:
                time.sleep(max(0.0, CONTROL_STEP - (time.time() - tick)))
        if gif is not None and frames:
            gif = Path(gif)
            gif.parent.mkdir(parents=True, exist_ok=True)
            frames[0].save(gif, save_all=True, append_images=frames[1:], duration=round(1000 / 15), loop=0)
            print(f"Saved animation: {gif.resolve()} ({len(frames)} frames)")
        return events
    except KeyboardInterrupt:
        return []
    except p.error:
        if p.isConnected():
            raise
        return []
    finally:
        if p.isConnected():
            p.disconnect()


def sweep(step_deg=0.5, reach_deg=180.0):
    """From home, turn each joint alone each way, past its limits, until parts first touch.

    Returns {joint: ((lowest clear angle, parts), (highest clear angle, parts))} in degrees;
    parts is None when the joint reached `reach_deg` without contact.
    """
    sim.connect(True, False)
    try:
        spyder = sim.Spyder(position=(0, 0, sim.HELD_HEIGHT), fixed_base=True)
        guard = CollisionGuard(spyder)
        home = {name: 0.0 for name in spyder.joints}
        results = {}
        print(f"{'joint':16s} {'clear from (deg), first contact':44s} {'clear to (deg), first contact':44s} URDF limits")
        for name in spyder.joints:
            ends = []
            for sign in (-1, 1):
                angles, contact = dict(home), None
                for angle in np.arange(step_deg, reach_deg + 1e-9, step_deg):
                    angles, stopped = guard.limit(angles, {name: sign * math.radians(angle)})
                    if stopped:
                        contact = stopped[name][:2]
                        break
                ends.append((math.degrees(angles[name]), contact))
            results[name] = tuple(ends)
            lower, upper = (math.degrees(value) for value in spyder.limits[name])
            text = [f"{value:7.1f} " + (f"{contact[0]} / {contact[1]}" if contact else "none")
                    for value, contact in ends]
            print(f"{name:16s} {text[0]:44s} {text[1]:44s} {lower:.0f} .. {upper:.0f}")
        return results
    finally:
        p.disconnect()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sliders", action="store_true", help="Drive the joints with sliders instead of a sequence")
    parser.add_argument("--sequence", type=Path, help="JSON file of moves (default: the built-in sequence)")
    parser.add_argument("--direct", action="store_true", help="Run without a window; plays the sequence once")
    parser.add_argument("--seconds", type=float, help="Stop after this much animation time")
    parser.add_argument("--gif", type=Path, help="Save the animation as a GIF (15 frames per second)")
    parser.add_argument("--sweep", action="store_true", help="Print how far each joint turns from home, past its limits, before parts touch")
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be finite and positive")
    if args.sliders and args.direct:
        parser.error("--sliders needs the window; leave out --direct")
    try:
        if args.sweep:
            sweep()
        else:
            animate(direct=args.direct, sequence=args.sequence, sliders=args.sliders, seconds=args.seconds,
                    gif=args.gif)
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
