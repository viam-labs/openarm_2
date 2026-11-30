"""Gesture choreography for a bimanual OpenArm 2.0.

Poses are right-arm joint angles in degrees, joints 1-7. The left arm gets the
mirror image (``mirror``), so two-arm gestures are symmetric about the body.

Right-arm joint directions (the left arm is mirrored):

* j1 + raises the arm forward. 90 is horizontal, 180 is straight up.
* j2 + swings the arm out to the side.
* j3 twists the upper arm. + turns the elbow bend outward, - turns it inward.
* j4 + bends the elbow.
* j5 twists the forearm.
* j6 + tips the hand down when the forearm points forward.
* j7 yaws the hand.

Choreographed gestures are joint keyframes. Each keyframe is one eased joint
move, so a back-and-forth stroke slows at each end like a real wave. They are
checked against the body, head camera, and the other arm in the tests, from a
start near the hanging rest pose. Planned gestures (``planned=True``) send
their poses to the motion service as hand-pose goals instead, so the planner
picks a collision-free path.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

from openarm_viam import description as model

Pose = tuple[float, ...]

# Left joint = sign * right joint for a mirror-image pose. Joints the v2 left
# preset reflects across Y change sign; the elbow (joint4) is not reflected.
MIRROR_SIGNS = (-1.0, -1.0, -1.0, 1.0, -1.0, -1.0, -1.0)
REST: Pose = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
GRIPPER_ACTIONS = ("open", "close")
# A gripper step is "open", "close", or an open amount from 0 (closed) to 1 (open).
GripperAction = str | float
# A slight elbow bend keeps a pointing arm off its straight-arm singularity.
POINT_ELBOW_DEG = 12.0
MAX_REPEAT = 10


def mirror(pose: Sequence[float]) -> Pose:
    if len(pose) != model.ARM_JOINTS:
        raise ValueError(f"a pose has {model.ARM_JOINTS} joints, got {len(pose)}")
    return tuple(sign * value for sign, value in zip(MIRROR_SIGNS, pose))


@dataclass(frozen=True)
class Step:
    """One keyframe. ``right``/``left`` are each arm's own joint angles in degrees.

    An arm left as ``None`` holds still. ``speed`` multiplies the arm's configured
    joint speeds. ``hold_s`` waits after both arms arrive. Gripper moves run at the
    same time as the arm moves, so a hand can open while the arm swings.
    """

    right: Pose | None = None
    left: Pose | None = None
    speed: float = 1.0
    hold_s: float = 0.0
    right_gripper: GripperAction | None = None
    left_gripper: GripperAction | None = None

    def __post_init__(self) -> None:
        for action in (self.right_gripper, self.left_gripper):
            if action is not None:
                gripper_amount(action)
        if self.speed <= 0:
            raise ValueError("step speed must be positive")


def gripper_amount(action: GripperAction) -> float:
    """Open amount for a gripper action: "open" is 1, "close" is 0."""

    if isinstance(action, str):
        if action not in GRIPPER_ACTIONS:
            raise ValueError(f"gripper action must be one of {GRIPPER_ACTIONS} or an amount from 0 to 1")
        return model.GRIPPER_OPEN if action == "open" else model.GRIPPER_CLOSED
    amount = float(action)
    if not model.GRIPPER_CLOSED <= amount <= model.GRIPPER_OPEN:
        raise ValueError("a gripper amount must be between 0 (closed) and 1 (open)")
    return amount


def both(
    pose: Sequence[float],
    *,
    speed: float = 1.0,
    hold_s: float = 0.0,
    grippers: GripperAction | None = None,
    right_gripper: GripperAction | None = None,
    left_gripper: GripperAction | None = None,
) -> Step:
    """Right arm at ``pose`` and the left arm at its mirror image.

    ``grippers`` applies to both hands. ``right_gripper``/``left_gripper`` set one hand.
    """

    return Step(
        right=tuple(pose),
        left=mirror(pose),
        speed=speed,
        hold_s=hold_s,
        right_gripper=right_gripper if right_gripper is not None else grippers,
        left_gripper=left_gripper if left_gripper is not None else grippers,
    )


def right(
    pose: Sequence[float], *, speed: float = 1.0, hold_s: float = 0.0, gripper: GripperAction | None = None
) -> Step:
    return Step(right=tuple(pose), speed=speed, hold_s=hold_s, right_gripper=gripper)


def left(
    pose: Sequence[float], *, speed: float = 1.0, hold_s: float = 0.0, gripper: GripperAction | None = None
) -> Step:
    """Left arm at the mirror image of the right-arm ``pose``."""

    return Step(left=mirror(pose), speed=speed, hold_s=hold_s, left_gripper=gripper)


@dataclass(frozen=True)
class Gesture:
    name: str
    description: str
    steps: tuple[Step, ...]
    cycle: tuple[Step, ...] = ()
    repeat: int = 1
    finish: tuple[Step, ...] = ()
    planned: bool = False
    options: tuple[str, ...] = ()

    def sequence(self, repeat: int | None = None) -> list[Step]:
        count = self.repeat if repeat is None else repeat
        if count < 1 or count > MAX_REPEAT:
            raise ValueError(f"repeat must be between 1 and {MAX_REPEAT}")
        return [*self.steps, *(self.cycle * count), *self.finish]

    def sides(self) -> set[str]:
        used: set[str] = set()
        for step in (*self.steps, *self.cycle, *self.finish):
            if step.right is not None or step.right_gripper is not None:
                used.add("right")
            if step.left is not None or step.left_gripper is not None:
                used.add("left")
        return used

    def uses_grippers(self) -> bool:
        return any(
            step.right_gripper is not None or step.left_gripper is not None
            for step in (*self.steps, *self.cycle, *self.finish)
        )


def pointing_pose(direction: Sequence[float], elbow_deg: float = POINT_ELBOW_DEG) -> Pose:
    """Right-arm joints whose forearm and hand point along ``direction``.

    ``direction`` is in the right arm's base frame: +X forward, +Y left, +Z up.
    Joints 1, 2, and 4 do the work. The elbow bends ``elbow_deg`` in the
    shoulder's pitch plane and joint 1 leans back by the same amount.
    """

    dx, dy, dz = _unit(direction)
    elbow = math.radians(elbow_deg)
    lateral = -dy / math.cos(elbow)
    if abs(lateral) > 1.0:
        raise ValueError("that direction is out of reach for the arm")
    abduction = math.asin(lateral)
    # Forearm = (P cos a + Q sin a, -sin b cos e, P sin a - Q cos a),
    # P = sin e and Q = cos b cos e, so a = atan2(Q, P) + atan2(dz, dx).
    phase = math.atan2(math.cos(abduction) * math.cos(elbow), math.sin(elbow))
    flexion = phase + math.atan2(dz, dx)
    lower, upper = model.arm_joints("right")[0].lower, model.arm_joints("right")[0].upper
    while flexion > upper:
        flexion -= 2 * math.pi
    while flexion < lower:
        flexion += 2 * math.pi
    pose = (math.degrees(flexion), math.degrees(abduction), 0.0, elbow_deg, 0.0, 0.0, 0.0)
    if not within_limits("right", pose):
        raise ValueError("that direction is out of reach for the arm")
    return pose


def pointing_pose_for(side: str, direction: Sequence[float], elbow_deg: float = POINT_ELBOW_DEG) -> Pose:
    """Joints for ``side`` that point along ``direction`` in that arm's base frame."""

    if model.side_name(side) == "right":
        return pointing_pose(direction, elbow_deg)
    dx, dy, dz = direction
    return mirror(pointing_pose((dx, -dy, dz), elbow_deg))


def pointing_gesture(name: str, description: str, side: str, pose: Sequence[float], **kwargs) -> Gesture:
    """Planned gesture: ``side`` closes its gripper and points with joints ``pose``.

    ``pose`` is in that arm's own joint convention (already mirrored for the left).
    """

    side = model.side_name(side)
    step = Step(
        right=tuple(pose) if side == "right" else None,
        left=tuple(pose) if side == "left" else None,
        speed=1.5,
        hold_s=1.5,
        right_gripper="close" if side == "right" else None,
        left_gripper="close" if side == "left" else None,
    )
    return Gesture(name=name, description=description, steps=(step,), planned=True, **kwargs)


def shoulder_mm(side: str) -> tuple[float, float, float]:
    """Joint-2 center in the description body frame (+X forward, +Y left, +Z up), mm.

    Joint 1 turns about Y and every shoulder offset is along Y, so this point
    does not move with the arm.
    """

    specs = model.arm_joints(side)
    mount = model.mount_mm(side)
    lateral = (specs[0].origin[1] + specs[1].origin[1]) * 1000.0
    return (mount[0], mount[1] + lateral, mount[2])


def body_to_description(x: float, y: float, z: float) -> tuple[float, float, float]:
    """Viam body/world frame (+X right, +Y forward) to the description frame (+X forward, +Y left)."""

    return (y, -x, z)


def within_limits(side: str, pose: Sequence[float], tolerance_deg: float = 1e-6) -> bool:
    for spec, value in zip(model.arm_joints(side), pose):
        angle = math.radians(value)
        if angle < spec.lower - math.radians(tolerance_deg) or angle > spec.upper + math.radians(tolerance_deg):
            return False
    return True


def _unit(vector: Sequence[float]) -> tuple[float, float, float]:
    x, y, z = (float(value) for value in vector)
    length = math.sqrt(x * x + y * y + z * z)
    if length < 1e-9:
        raise ValueError("direction must be non-zero")
    return (x / length, y / length, z / length)


# Pointing directions in the right arm's base frame: +X forward, +Y left, +Z up.
FORWARD = (1.0, 0.0, -0.12)
OUT_RIGHT = (0.55, -0.83, -0.1)

# --- Keyframes (right arm, degrees) ---------------------------------------
# Hello pose: upper arm out to the side, forearm up.
_WAVE_UP = (10.0, 75.0, 90.0, 90.0, 0.0, 0.0, 0.0)
_WAVE_OUT = (10.0, 75.0, 90.0, 68.0, 0.0, 22.0, 0.0)
_WAVE_IN = (10.0, 75.0, 90.0, 112.0, 0.0, -22.0, 0.0)

# Forearms forward at chest height. j3 swings the hands in and j7 keeps them
# parallel. Together leaves about 120 mm between the hands.
_CLAP_APART = (45.0, 4.0, 0.0, 70.0, 0.0, 0.0, -8.0)
_CLAP_TOGETHER = (45.0, 4.0, -34.0, 70.0, 0.0, 0.0, -32.0)

# Arms wide, then wrapped in front without the hands meeting.
_HUG_OPEN = (45.0, 65.0, 0.0, 25.0, 0.0, 0.0, 0.0)
_HUG_WRAP = (70.0, 18.0, -40.0, 70.0, 0.0, 0.0, 0.0)

# Hands hovering by the hips, then a quick draw to aim forward.
_HOLSTER = (-8.0, 14.0, 0.0, 25.0, 0.0, 0.0, 0.0)
_AIM = (82.0, 2.0, 0.0, 12.0, 0.0, 0.0, 0.0)
_RECOIL = (92.0, 2.0, 0.0, 26.0, 0.0, -30.0, 0.0)

# Elbows bent, forearms swung outward, hands tipped up.
_SHRUG = (10.0, 12.0, 40.0, 85.0, 0.0, -30.0, 0.0)

# Arms raised in a V, pumping at the shoulder.
_CHEER_UP = (155.0, 30.0, 0.0, 5.0, 0.0, 0.0, 0.0)
_CHEER_DIP = (130.0, 30.0, 0.0, 35.0, 0.0, 0.0, 0.0)

# Double-biceps flex: upper arms out, forearms folded up.
_FLEX = (0.0, 80.0, 90.0, 112.0, 0.0, 0.0, 0.0)
_FLEX_SQUEEZE = (0.0, 80.0, 90.0, 125.0, 0.0, -25.0, 0.0)

# Beckon: forearm forward, then curl the elbow and wrist up.
_BECKON_OUT = (30.0, 5.0, 0.0, 60.0, 0.0, 0.0, 0.0)
_BECKON_IN = (30.0, 5.0, 0.0, 95.0, 0.0, -35.0, 0.0)

# Hands up beside the face and in front of it. j5 spins the hand for jazz hands;
# j7 + tips it forward toward whoever is watching.
_HANDS_UP = (30.0, 60.0, 30.0, 115.0, 0.0, 0.0, 0.0)
_JAZZ_A = (30.0, 60.0, 30.0, 115.0, 30.0, 0.0, 0.0)
_JAZZ_B = (30.0, 60.0, 30.0, 115.0, -30.0, 0.0, 0.0)
_BYE_FOLD = (30.0, 60.0, 30.0, 115.0, 0.0, 0.0, 18.0)
_BYE_OPEN = (30.0, 60.0, 30.0, 115.0, 0.0, 0.0, -6.0)

# Claws up in front of the chest; the arms breathe out a little between snaps.
_CRAB = (30.0, 25.0, 10.0, 115.0, 0.0, 0.0, 0.0)
_CRAB_OUT = (30.0, 33.0, 10.0, 115.0, 0.0, 0.0, 0.0)

# Hand puppet straight out in front of the right shoulder. The gripper is the
# mouth; j6 - tips the head up. Turning it inward brings the forearm past the torso.
_TALK = (35.0, 0.0, 0.0, 60.0, 0.0, 0.0, 0.0)
_TALK_UP = (35.0, 0.0, 0.0, 60.0, 0.0, -12.0, 0.0)

# Grabby hands: reach forward open, pull back closed.
_GIMME_OUT = (65.0, 6.0, 0.0, 30.0, 0.0, 0.0, 0.0)
_GIMME_IN = (55.0, 6.0, 0.0, 60.0, 0.0, -10.0, 0.0)


def _wave(name: str, description: str, step) -> Gesture:
    return Gesture(
        name=name,
        description=description,
        steps=(step(_WAVE_UP, speed=1.6),),
        cycle=(step(_WAVE_OUT, speed=2.6), step(_WAVE_IN, speed=2.6)),
        repeat=3,
        finish=(step(_WAVE_UP, speed=2.6),),
    )


GESTURES: dict[str, Gesture] = {
    gesture.name: gesture
    for gesture in (
        _wave("wave", "Both arms raise and wave", both),
        _wave("wave-left", "The left arm raises and waves", left),
        _wave("wave-right", "The right arm raises and waves", right),
        Gesture(
            name="clap",
            description="Forearms forward, hands swing together and apart. Stops just short of contact",
            steps=(both(_CLAP_APART, speed=1.5),),
            cycle=(both(_CLAP_TOGETHER, speed=2.6), both(_CLAP_APART, speed=2.6)),
            repeat=3,
        ),
        Gesture(
            name="hug",
            description="Arms open wide, wrap in front, hold, and open again",
            steps=(both(_HUG_OPEN, speed=1.5), both(_HUG_WRAP, speed=1.4, hold_s=1.5)),
            finish=(both(_HUG_OPEN, speed=1.4),),
        ),
        pointing_gesture(
            "point",
            "Right arm points straight ahead. Pass 'target' to point at a spot, 'arm' to pick the arm",
            "right",
            pointing_pose_for("right", FORWARD),
            options=("target", "arm"),
        ),
        pointing_gesture(
            "point-left",
            "Left arm points out to the robot's left",
            "left",
            pointing_pose_for("left", (OUT_RIGHT[0], -OUT_RIGHT[1], OUT_RIGHT[2])),
        ),
        pointing_gesture(
            "point-right",
            "Right arm points out to the robot's right",
            "right",
            pointing_pose_for("right", OUT_RIGHT),
        ),
        Gesture(
            name="gunslinger",
            description="Hands at the hips, quick draw to aim, two shots of recoil, then holster",
            steps=(both(_HOLSTER, speed=1.5, hold_s=0.6, grippers="close"), both(_AIM, speed=3.2)),
            cycle=(both(_RECOIL, speed=3.5), both(_AIM, speed=2.5, hold_s=0.2)),
            repeat=2,
            finish=(both(_HOLSTER, speed=2.0, hold_s=0.4),),
        ),
        Gesture(
            name="shrug",
            description="Elbows bent, forearms swing outward with the hands tipped up",
            steps=(both(_SHRUG, speed=1.8, hold_s=1.2),),
        ),
        Gesture(
            name="cheer",
            description="Both arms up in a V and pump",
            steps=(both(_CHEER_UP, speed=1.8),),
            cycle=(both(_CHEER_DIP, speed=2.6), both(_CHEER_UP, speed=2.6)),
            repeat=2,
        ),
        Gesture(
            name="flex",
            description="Double-biceps pose with two squeezes",
            steps=(both(_FLEX, speed=1.6),),
            cycle=(both(_FLEX_SQUEEZE, speed=2.4), both(_FLEX, speed=2.4)),
            repeat=2,
            finish=(both(_FLEX_SQUEEZE, speed=2.4, hold_s=0.8),),
        ),
        Gesture(
            name="come-here",
            description="Right hand beckons toward the robot",
            steps=(right(_BECKON_OUT, speed=1.6),),
            cycle=(right(_BECKON_IN, speed=2.6), right(_BECKON_OUT, speed=2.6)),
            repeat=3,
        ),
        Gesture(
            name="jazz-hands",
            description="Hands up by the face, spinning while the grippers flutter",
            steps=(both(_HANDS_UP, speed=1.8, grippers="open"),),
            cycle=(both(_JAZZ_A, speed=3.5, grippers=0.35), both(_JAZZ_B, speed=3.5, grippers="open")),
            repeat=4,
            finish=(both(_HANDS_UP, speed=3.0, hold_s=0.3),),
        ),
        Gesture(
            name="bye-bye",
            description="Right hand up, opening and closing like a toddler's wave",
            steps=(right(_HANDS_UP, speed=1.6, gripper="open"),),
            cycle=(right(_BYE_FOLD, speed=2.6, gripper=0.1), right(_BYE_OPEN, speed=2.6, gripper="open")),
            repeat=4,
        ),
        Gesture(
            name="crab",
            description="Claws up in front, snapping one gripper and then the other",
            steps=(both(_CRAB, speed=1.6, grippers="open"),),
            cycle=(
                both(_CRAB_OUT, speed=2.4, right_gripper="close", left_gripper="open"),
                both(_CRAB, speed=2.4, right_gripper="open", left_gripper="close"),
            ),
            repeat=3,
            finish=(both(_CRAB, speed=2.4, grippers="open"),),
        ),
        Gesture(
            name="talk",
            description="Right hand is a puppet: the gripper opens and closes like a mouth",
            steps=(right(_TALK, speed=1.6, gripper="close"),),
            cycle=(right(_TALK_UP, speed=3.0, gripper=0.6), right(_TALK, speed=3.0, gripper="close")),
            repeat=5,
        ),
        Gesture(
            name="gimme",
            description="Both hands reach forward open and pull back closed",
            steps=(both(_GIMME_OUT, speed=1.6, grippers="open"),),
            cycle=(both(_GIMME_IN, speed=2.4, grippers="close"), both(_GIMME_OUT, speed=2.4, grippers="open")),
            repeat=3,
        ),
    )
}
