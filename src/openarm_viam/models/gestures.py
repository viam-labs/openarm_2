"""Generic service that performs gestures with a pair of OpenArm arms.

``{"command": "<gesture>"}`` runs one gesture from :mod:`openarm_viam.gestures`.
Choreographed gestures stream eased joint keyframes to both arms at once.
Planned gestures (the pointing family) send hand-pose goals to the motion
service when one is configured, so the move out is collision-checked. Every
gesture returns to its start joints with a joint move.
"""

from __future__ import annotations

import asyncio
import math
import random
from dataclasses import dataclass
from typing import Any, ClassVar, Iterable, Mapping, Sequence

from typing_extensions import Self
from viam.components.arm import Arm, JointPositions
from viam.components.gripper import Gripper
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import Pose, PoseInFrame, ResourceName
from viam.proto.service.motion import CollisionSpecification, Constraints
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.services.generic import Generic
from viam.services.motion import Motion
from viam.utils import ValueTypes, struct_to_dict

from openarm_viam import description as model
from openarm_viam import gestures as library
from openarm_viam.gestures import Gesture

SIDES = ("right", "left")
RETURN_MODES = ("start", "neutral", "none")
# Speed multiplier for the move back to the start or neutral pose.
RETURN_SPEED = 1.5
# Joints within this many degrees of a planned goal are already there.
_PLAN_SKIP_DEG = 0.05
# Shoulder links whose coarse collision boxes touch the torso box. The real
# shoulder only rolls 10 degrees inward, so those pairs are allowed when planning.
_SHOULDER_LINKS = ("link1", "link2")


@dataclass(frozen=True)
class _Options:
    speed_scale: float
    repeat: int | None
    return_to: str
    plan: bool
    wait: bool


@dataclass
class _Run:
    gesture: str
    task: asyncio.Task
    background: bool
    stopped: bool = False


class Gestures(Generic, EasyResource):
    """Wave, clap, hug, point, and more with the left and right OpenArm arms."""

    MODEL: ClassVar[str] = "viam-labs:openarm-2:gestures"  # type: ignore[assignment]

    def __init__(self, name: str):
        super().__init__(name)
        self.arms: dict[str, Arm] = {}
        self.arm_names: dict[str, str] = {}
        self.grippers: dict[str, Gripper] = {}
        self.motion: Motion | None = None
        self.body_frame = "body"
        self.plan_timeout_s = 30.0
        self.speed_scale = 1.0
        self.return_to = "start"
        self._run: _Run | None = None
        self._start_lock = asyncio.Lock()
        self._last_random: str | None = None

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        service = cls(config.name)
        service.reconfigure(config, dependencies)
        return service

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> tuple[Sequence[str], Sequence[str]]:
        settings = _settings(struct_to_dict(config.attributes))
        required = [settings["right_arm"], settings["left_arm"]]
        required += [name for name in (settings["right_gripper"], settings["left_gripper"], settings["motion"]) if name]
        return required, []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        settings = _settings(struct_to_dict(config.attributes))
        self._cancel_run()
        self.arm_names = {"right": settings["right_arm"], "left": settings["left_arm"]}
        self.arms = {side: _dependency(dependencies, Arm, name) for side, name in self.arm_names.items()}
        self.grippers = {
            side: _dependency(dependencies, Gripper, settings[f"{side}_gripper"])
            for side in SIDES
            if settings[f"{side}_gripper"]
        }
        motion = settings["motion"]
        self.motion = _dependency(dependencies, Motion, motion) if motion else None
        self.body_frame = settings["body_frame"]
        self.plan_timeout_s = settings["plan_timeout_s"]
        self.speed_scale = settings["speed_scale"]
        self.return_to = settings["return_to"]

    async def do_command(
        self, command: Mapping[str, ValueTypes], *, timeout: float | None = None, **kwargs
    ) -> Mapping[str, ValueTypes]:
        name = command.get("command")
        if name == "list":
            return self._list()
        if name == "stop":
            stopped = await self._stop(halt=True)
            return {"ok": True, "command": "stop", "stopped": stopped}
        if name == "random":
            gesture = self._random(command)
        elif name == "point" and (command.get("target") is not None or command.get("arm") is not None):
            gesture = _point_at(command)
        elif isinstance(name, str) and name in library.GESTURES:
            gesture = library.GESTURES[name]
        else:
            raise ValueError(
                f"unsupported DoCommand {name!r}; use 'list', 'stop', 'random', or a gesture: "
                + ", ".join(library.GESTURES)
            )
        options = self._options(gesture, command, strict_plan=name != "random")
        return await self._start(str(name), gesture, options)

    async def get_status(self, *, timeout: float | None = None, **kwargs) -> Mapping[str, ValueTypes]:
        # No nulls here: a None does not survive the trip to a client, which reads 0.
        run = self._run
        running = run is not None and not run.task.done()
        return {
            "running": running,
            "gesture": run.gesture if run is not None and running else "",
            "planning": self.motion is not None,
        }

    async def close(self):
        await self._stop(halt=False)

    # --- command handling -------------------------------------------------

    def _list(self) -> dict[str, ValueTypes]:
        return {
            "gestures": [
                {
                    "name": gesture.name,
                    "description": gesture.description,
                    "arms": [side for side in SIDES if side in gesture.sides()],
                    "planned": gesture.planned,
                    "grippers": gesture.uses_grippers(),
                    "options": list(gesture.options),
                }
                for gesture in library.GESTURES.values()
            ],
            "commands": ["list", "stop", "random", *library.GESTURES],
            "planning": self.motion is not None,
        }

    def _random(self, command: Mapping[str, ValueTypes]) -> Gesture:
        choices = command.get("choices")
        if choices is None:
            names = list(library.GESTURES)
        elif isinstance(choices, (list, tuple)) and choices:
            names = [str(choice) for choice in choices]
        else:
            raise ValueError("choices must be a non-empty list of gesture names")
        unknown = [name for name in names if name not in library.GESTURES]
        if unknown:
            raise ValueError(f"unknown gestures in choices: {', '.join(unknown)}")
        # Avoid playing the same gesture twice in a row when there is a choice.
        pool = [name for name in names if name != self._last_random] or names
        choice = random.choice(pool)
        self._last_random = choice
        return library.GESTURES[choice]

    def _options(self, gesture: Gesture, command: Mapping[str, ValueTypes], *, strict_plan: bool) -> _Options:
        speed_scale = float(command.get("speed_scale", self.speed_scale))  # type: ignore[arg-type]
        if speed_scale <= 0:
            raise ValueError("speed_scale must be positive")
        repeat = command.get("repeat")
        if repeat is not None:
            repeat = int(repeat)  # type: ignore[arg-type]
            if not 1 <= repeat <= library.MAX_REPEAT:
                raise ValueError(f"repeat must be between 1 and {library.MAX_REPEAT}")
        return_to = str(command.get("return_to", self.return_to))
        if return_to not in RETURN_MODES:
            raise ValueError(f"return_to must be one of {', '.join(RETURN_MODES)}")
        plan = command.get("plan")
        if plan is None or (not strict_plan and not gesture.planned):
            use_planner = gesture.planned and self.motion is not None
        else:
            use_planner = bool(plan)
            if use_planner and not gesture.planned:
                planned = [name for name, item in library.GESTURES.items() if item.planned]
                raise ValueError(
                    f"{gesture.name} is choreographed in joint space; plan applies to {', '.join(planned)}"
                )
            if use_planner and self.motion is None:
                raise ValueError("plan needs the 'motion' attribute set to a motion service name")
        return _Options(
            speed_scale=speed_scale,
            repeat=repeat,
            return_to=return_to,
            plan=use_planner,
            wait=bool(command.get("wait", True)),
        )

    async def _start(self, command_name: str, gesture: Gesture, options: _Options) -> dict[str, ValueTypes]:
        async with self._start_lock:
            # An interrupted gesture stops its own arms before this one starts.
            await self._stop(halt=False)
            task = asyncio.create_task(self._perform(gesture, options), name=f"gesture-{gesture.name}")
            run = _Run(gesture=gesture.name, task=task, background=not options.wait)
            self._run = run
            task.add_done_callback(lambda _task: self._finished(run))
        summary: dict[str, ValueTypes] = {
            "command": command_name,
            "gesture": gesture.name,
            "planned": options.plan,
        }
        if not options.wait:
            return {"ok": True, **summary, "started": True}
        try:
            result = await task
        except asyncio.CancelledError:
            if run.stopped:
                return {"ok": False, **summary, "cancelled": True}
            raise
        return {"ok": True, **summary, **result}

    def _finished(self, run: _Run) -> None:
        if self._run is run:
            self._run = None
        if run.task.cancelled():
            return
        error = run.task.exception()
        if error is not None and run.background:
            self.logger.error("gesture %s failed: %s", run.gesture, error)

    def _cancel_run(self) -> None:
        run = self._run
        if run is not None and not run.task.done():
            run.stopped = True
            run.task.cancel()

    async def _stop(self, *, halt: bool) -> bool:
        """Cancel the running gesture, if any. ``halt`` also stops both arms."""

        run = self._run
        active = run is not None and not run.task.done()
        self._cancel_run()
        if run is not None and active:
            await asyncio.wait([run.task])
        if halt:
            await self._halt(self.arms)
        return active

    async def _halt(self, sides: Iterable[str]) -> None:
        results = await asyncio.gather(
            *(self.arms[side].stop() for side in sides if side in self.arms), return_exceptions=True
        )
        for result in results:
            if isinstance(result, Exception):
                self.logger.warning("stopping an arm after a gesture failed: %s", result)

    # --- performing -------------------------------------------------------

    async def _perform(self, gesture: Gesture, options: _Options) -> dict[str, ValueTypes]:
        loop = asyncio.get_running_loop()
        began = loop.time()
        sides = [side for side in SIDES if side in gesture.sides()]
        start = {side: await self._joints(side) for side in sides}
        grippers = {side: await self._gripper_state(side) for side in sides if side in self.grippers}
        changed: set[str] = set()
        try:
            for step in gesture.sequence(options.repeat):
                targets = _targets(step)
                if options.plan:
                    arms = self._plan_to(targets)
                else:
                    arms = self._move_together(targets, step.speed * options.speed_scale)
                # Hands and arms move together, so a gripper can snap during a swing.
                await _together([self._grip(step, grippers, changed), arms])
                if step.hold_s > 0:
                    await self._hold(step.hold_s)
            if options.return_to != "none":
                # Returns are joint moves, even after a planned step: they land on the
                # exact start joints, and the planner cannot reliably reach the fully
                # extended hanging pose with the arm's coarse collision boxes.
                home = start if options.return_to == "start" else {side: library.REST for side in sides}
                await self._move_together(home, RETURN_SPEED * options.speed_scale)
                await self._restore_grippers(grippers, changed)
        except BaseException:
            await self._halt(sides)
            raise
        return {"returned_to": options.return_to, "duration_s": round(loop.time() - began, 2)}

    async def _hold(self, seconds: float) -> None:
        await asyncio.sleep(seconds)

    async def _joints(self, side: str) -> list[float]:
        return list((await self.arms[side].get_joint_positions()).values)

    async def _move_together(self, targets: Mapping[str, Sequence[float]], speed_scale: float) -> None:
        await _together(
            self.arms[side].move_to_joint_positions(
                JointPositions(values=list(pose)), extra={"speed_scale": speed_scale}
            )
            for side, pose in targets.items()
        )

    async def _plan_to(self, targets: Mapping[str, Sequence[float]]) -> None:
        """One planned move per arm, in turn, so each plan sees the other arm where it is."""

        motion = self.motion
        if motion is None:
            raise RuntimeError("no motion service is configured")
        for side in SIDES:
            goal = targets.get(side)
            if goal is None:
                continue
            current = await self._joints(side)
            if max(abs(now - want) for now, want in zip(current, goal)) < _PLAN_SKIP_DEG:
                continue
            name = self.arm_names[side]
            moved = await motion.move(
                component_name=name,
                destination=planned_destination(side, name, current, goal),
                constraints=self._plan_constraints(),
                timeout=self.plan_timeout_s,
            )
            if moved is False:
                raise RuntimeError(f"motion service did not move {name}")

    def _plan_constraints(self) -> Constraints | None:
        """Let the shoulder links overlap the torso box, as they do at rest."""

        if not self.body_frame:
            return None
        allows = [
            CollisionSpecification.AllowedFrameCollisions(
                frame1=self.body_frame, frame2=f"{self.arm_names[side]}:openarm_{side}_{link}"
            )
            for side in SIDES
            for link in _SHOULDER_LINKS
        ]
        return Constraints(collision_specification=[CollisionSpecification(allows=allows)])

    async def _gripper_state(self, side: str) -> float | None:
        """Open amount before the gesture, or None to leave this gripper alone."""

        gripper = self.grippers[side]
        try:
            if (await gripper.is_holding_something()).is_holding_something:
                return None
            inputs = await gripper.get_current_inputs()
        except Exception as error:  # a gripper without inputs is left alone
            self.logger.debug("gripper %s state unavailable: %s", side, error)
            return None
        return float(inputs[0]) if inputs else None

    async def _grip(self, step: library.Step, grippers: Mapping[str, float | None], changed: set[str]) -> None:
        actions = []
        for side, action in (("right", step.right_gripper), ("left", step.left_gripper)):
            if action is None or grippers.get(side) is None:
                continue
            actions.append(_set_gripper(self.grippers[side], action))
            changed.add(side)
        await _together(actions)

    async def _restore_grippers(self, grippers: Mapping[str, float | None], changed: set[str]) -> None:
        """Put each gripper the gesture used back to its opening from before the gesture."""

        actions = []
        for side in sorted(changed):
            before = grippers.get(side)
            if before is None:
                continue
            actions.append(_set_gripper(self.grippers[side], min(1.0, max(0.0, before))))
        await _together(actions)


async def _set_gripper(gripper: Gripper, action: library.GripperAction) -> None:
    """``open``/``close`` call open() and grab(). An amount uses go_to_inputs.

    A gripper that does not take inputs gets open() or grab(), whichever is nearer.
    """

    if action == "open":
        await gripper.open()
        return
    if action == "close":
        await gripper.grab()
        return
    amount = library.gripper_amount(action)
    try:
        await gripper.go_to_inputs([amount])
    except Exception:
        await (gripper.open() if amount >= 0.5 else gripper.grab())


def planned_destination(
    side: str, arm_name: str, current_deg: Sequence[float], goal_deg: Sequence[float]
) -> PoseInFrame:
    """Flange goal for ``goal_deg``, in the arm's own end-effector frame.

    The pose is relative to where the flange is now, so it does not depend on
    how the arm is mounted in the world. Both poses come from the same URDF the
    motion service plans with.
    """

    start = model.arm_transform(side, [math.radians(value) for value in current_deg])
    goal = model.arm_transform(side, [math.radians(value) for value in goal_deg])
    relative = model.relative_transform(start, goal)
    o_x, o_y, o_z, theta = model.viam_orientation_vector(relative)
    return PoseInFrame(
        reference_frame=arm_name,
        pose=Pose(
            x=relative[0][3] * 1000.0,
            y=relative[1][3] * 1000.0,
            z=relative[2][3] * 1000.0,
            o_x=o_x,
            o_y=o_y,
            o_z=o_z,
            theta=theta,
        ),
    )


def _point_at(command: Mapping[str, ValueTypes]) -> Gesture:
    """``point`` with a ``target`` (mm, body/world frame) and/or an ``arm``."""

    target = command.get("target")
    arm = command.get("arm")
    if target is None:
        side = model.side_name(str(arm))
        direction = library.FORWARD
        if side == "left":
            direction = (direction[0], -direction[1], direction[2])
        description = f"The {side} arm points straight ahead"
    else:
        if not isinstance(target, Mapping) or any(key not in target for key in ("x", "y", "z")):
            raise ValueError("target must be {'x': ..., 'y': ..., 'z': ...} in millimeters")
        spot = library.body_to_description(float(target["x"]), float(target["y"]), float(target["z"]))  # type: ignore[arg-type]
        side = model.side_name(str(arm)) if arm is not None else ("left" if spot[1] > 0 else "right")
        shoulder = library.shoulder_mm(side)
        direction = tuple(want - origin for want, origin in zip(spot, shoulder))
        description = f"The {side} arm points at the target"
    try:
        pose = library.pointing_pose_for(side, direction)
    except ValueError as error:
        raise ValueError(f"the {side} arm cannot point there: {error}") from error
    return library.pointing_gesture("point", description, side, pose)


def _targets(step: library.Step) -> dict[str, Sequence[float]]:
    targets: dict[str, Sequence[float]] = {}
    if step.right is not None:
        targets["right"] = step.right
    if step.left is not None:
        targets["left"] = step.left
    return targets


async def _together(coroutines: Iterable[Any]) -> None:
    """Run moves concurrently. If one fails, cancel the rest before raising."""

    tasks = [asyncio.ensure_future(coroutine) for coroutine in coroutines]
    if not tasks:
        return
    try:
        await asyncio.gather(*tasks)
    except BaseException:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        raise


def _dependency(dependencies: Mapping[ResourceName, ResourceBase], subtype: Any, name: str) -> Any:
    try:
        return dependencies[subtype.get_resource_name(name)]
    except KeyError as error:
        raise ValueError(f"gestures dependency {name!r} is missing") from error


def _settings(attributes: Mapping[str, Any]) -> dict[str, Any]:
    def name(key: str, required: bool) -> str:
        value = attributes.get(key)
        if value is None or value == "":
            if required:
                raise ValueError(f"{key} is required, for example '{key.replace('_', '-')}'")
            return ""
        if not isinstance(value, str):
            raise ValueError(f"{key} must be a resource name")
        return value

    speed_scale = float(attributes.get("speed_scale", 1.0))
    if speed_scale <= 0:
        raise ValueError("speed_scale must be positive")
    return_to = str(attributes.get("return_to", "start"))
    if return_to not in RETURN_MODES:
        raise ValueError(f"return_to must be one of {', '.join(RETURN_MODES)}")
    plan_timeout_s = float(attributes.get("plan_timeout_s", 30.0))
    if plan_timeout_s <= 0:
        raise ValueError("plan_timeout_s must be positive")
    body_frame = attributes.get("body_frame", "body")
    if not isinstance(body_frame, str):
        raise ValueError("body_frame must be a frame name, or an empty string to turn it off")
    return {
        "right_arm": name("right_arm", True),
        "left_arm": name("left_arm", True),
        "right_gripper": name("right_gripper", False),
        "left_gripper": name("left_gripper", False),
        "motion": name("motion", False),
        "body_frame": body_frame,
        "plan_timeout_s": plan_timeout_s,
        "speed_scale": speed_scale,
        "return_to": return_to,
    }
