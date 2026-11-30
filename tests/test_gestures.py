import asyncio
import math
import random

import pytest
from viam.components.arm import Arm
from viam.components.gripper import Gripper
from viam.proto.app.robot import ComponentConfig
from viam.proto.component.arm import JointPositions
from viam.services.motion import Motion
from viam.utils import dict_to_struct

from openarm_viam import description as model
from openarm_viam import gestures as library
from openarm_viam.gestures import GESTURES, REST, Step, mirror, pointing_pose_for, within_limits
from openarm_viam.models.gestures import Gestures, planned_destination

# --- Geometry helpers (description body frame: +X forward, +Y left, +Z up, mm) ---

# Torso box and head camera from the fragment, converted to the description frame.
BODY_BOX = ((-125.0, 125.0), (-100.0, 100.0), (0.0, 740.0))
HEAD_BOX = ((106.0, 134.0), (-62.5, 62.5), (805.0, 835.0))


def _chain_mm(side, joints_deg):
    """Shoulder, elbow, wrist, and grasp point in the body frame."""

    specs = model.arm_joints(side)
    mount = model.LEFT_MOUNT_M if side == "left" else model.RIGHT_MOUNT_M
    transform = model._translation(*mount)
    origins = []
    for spec, angle in zip(specs, joints_deg):
        transform = model._matmul(transform, model._translation(*spec.origin))
        origins.append(tuple(transform[row][3] * 1000.0 for row in range(3)))
        transform = model._matmul(transform, model._rotation_about(spec.axis, math.radians(angle)))
    grasp = model._matmul(transform, model._translation(model.EE_MOUNT_M[0] + model.GRASP_M[0], 0.0, model.GRASP_M[2]))
    tcp = tuple(grasp[row][3] * 1000.0 for row in range(3))
    return {"shoulder": origins[1], "elbow": origins[3], "wrist": origins[5], "tcp": tcp}


def _samples(side, joints_deg, *, include_upper=True):
    chain = _chain_mm(side, joints_deg)
    segments = [(chain["elbow"], chain["wrist"]), (chain["wrist"], chain["tcp"])]
    if include_upper:
        segments.insert(0, (chain["shoulder"], chain["elbow"]))
    return [tuple(a[i] + (b[i] - a[i]) * k / 10 for i in range(3)) for a, b in segments for k in range(11)]


def _box_distance(point, box):
    return math.sqrt(sum(max(lo - v, 0.0, v - hi) ** 2 for v, (lo, hi) in zip(point, box)))


def _clearances(right_deg, left_deg):
    # The upper arm starts inside the torso box at the mount, so only distal links count there.
    distal = _samples("right", right_deg, include_upper=False) + _samples("left", left_deg, include_upper=False)
    right_points = _samples("right", right_deg)
    left_points = _samples("left", left_deg)
    return {
        "body": min(_box_distance(point, BODY_BOX) for point in distal),
        "head": min(_box_distance(point, HEAD_BOX) for point in right_points + left_points),
        "arms": min(math.dist(a, b) for a in right_points for b in left_points),
        "low": min(point[2] for point in right_points + left_points),
    }


def _hand_axis(side, joints_deg):
    transform = model.arm_transform(side, [math.radians(value) for value in joints_deg])
    return (-transform[0][2], -transform[1][2], -transform[2][2])


def _unit(vector):
    length = math.sqrt(sum(value * value for value in vector))
    return tuple(value / length for value in vector)


# --- Gesture library ---------------------------------------------------------


def test_every_keyframe_is_within_joint_limits():
    for gesture in GESTURES.values():
        for step in gesture.sequence():
            if step.right is not None:
                assert within_limits("right", step.right), (gesture.name, step.right)
            if step.left is not None:
                assert within_limits("left", step.left), (gesture.name, step.left)


def test_mirror_flips_the_pose_across_the_body():
    pose = (40.0, 25.0, -30.0, 70.0, 20.0, -15.0, 10.0)
    right = _chain_mm("right", pose)
    left = _chain_mm("left", mirror(pose))
    for key in right:
        assert left[key][0] == pytest.approx(right[key][0], abs=1e-6)
        assert left[key][1] == pytest.approx(-right[key][1], abs=1e-6)
        assert left[key][2] == pytest.approx(right[key][2], abs=1e-6)
    right_axis = _hand_axis("right", pose)
    left_axis = _hand_axis("left", mirror(pose))
    assert left_axis == pytest.approx((right_axis[0], -right_axis[1], right_axis[2]), abs=1e-9)


def test_two_arm_steps_are_mirror_images():
    # Mirrored steps take the same time on both arms, so the arms move in sync.
    for gesture in GESTURES.values():
        for step in gesture.sequence():
            if step.right is not None and step.left is not None:
                assert step.left == pytest.approx(mirror(step.right)), gesture.name


def test_gesture_paths_clear_the_body_head_and_other_arm():
    rest = _clearances(REST, mirror(REST))
    for gesture in GESTURES.values():
        right, left = REST, mirror(REST)
        path = [*gesture.sequence(), Step(right=REST, left=mirror(REST))]
        worst = {"body": math.inf, "head": math.inf, "arms": math.inf, "low": math.inf}
        for step in path:
            right_goal = step.right if step.right is not None else right
            left_goal = step.left if step.left is not None else left
            # The eased path is a straight line in joint space.
            for k in range(21):
                alpha = k / 20
                right_now = [a + (b - a) * alpha for a, b in zip(right, right_goal)]
                left_now = [a + (b - a) * alpha for a, b in zip(left, left_goal)]
                for key, value in _clearances(right_now, left_now).items():
                    worst[key] = min(worst[key], value)
            right, left = right_goal, left_goal
        # The hanging forearm sits 53 mm outside the torso box; no gesture gets closer.
        assert worst["body"] >= rest["body"] - 1.0, (gesture.name, worst)
        assert worst["head"] >= 100.0, (gesture.name, worst)
        assert worst["arms"] >= 100.0, (gesture.name, worst)
        assert worst["low"] >= rest["low"] - 1.0, (gesture.name, worst)


def test_clap_and_hug_bring_the_hands_close_without_contact():
    clap = _clearances(GESTURES["clap"].cycle[0].right, GESTURES["clap"].cycle[0].left)
    assert 100.0 <= clap["arms"] <= 140.0
    hug = _clearances(GESTURES["hug"].steps[1].right, GESTURES["hug"].steps[1].left)
    assert 100.0 <= hug["arms"] <= 140.0


def test_wave_raises_the_hand_above_the_shoulder():
    for name, side in (("wave-right", "right"), ("wave-left", "left")):
        gesture = GESTURES[name]
        assert gesture.sides() == {side}
        up = gesture.steps[0].right if side == "right" else gesture.steps[0].left
        chain = _chain_mm(side, up)
        assert chain["tcp"][2] > chain["shoulder"][2] + 200.0
    assert GESTURES["wave"].sides() == {"right", "left"}


def test_pointing_pose_points_the_hand_along_the_direction():
    for side in ("right", "left"):
        for direction in ((1.0, 0.0, -0.12), (0.55, -0.83, -0.1), (0.6, -0.2, 0.5), (0.8, 0.1, -0.4)):
            if side == "left":
                direction = (direction[0], -direction[1], direction[2])
            pose = pointing_pose_for(side, direction)
            assert within_limits(side, pose)
            assert _hand_axis(side, pose) == pytest.approx(_unit(direction), abs=1e-9)
    with pytest.raises(ValueError, match="out of reach"):
        # Across the body: the right shoulder only swings 10 degrees inward.
        pointing_pose_for("right", (0.8, 0.5, 0.0))


def test_point_gestures_point_the_named_way():
    forward = _hand_axis("right", GESTURES["point"].steps[0].right)
    assert forward[0] > 0.95
    out_right = _hand_axis("right", GESTURES["point-right"].steps[0].right)
    assert out_right[1] < -0.8
    out_left = _hand_axis("left", GESTURES["point-left"].steps[0].left)
    assert out_left[1] > 0.8
    for name in ("point", "point-left", "point-right"):
        assert GESTURES[name].planned


def test_shoulder_is_the_joint2_center():
    for side in ("right", "left"):
        assert library.shoulder_mm(side) == pytest.approx(_chain_mm(side, REST)["shoulder"])


def test_orientation_vector_round_trip_matches_viam_zyz():
    rng = random.Random(4)
    for _ in range(500):
        joints = [rng.uniform(spec.lower, spec.upper) for spec in model.arm_joints("right")]
        transform = model.arm_transform("right", joints)
        ov = model.viam_orientation_vector(transform)
        if 1.0 - abs(ov[2]) < 1e-3:
            continue
        rebuilt = model.rotation_from_orientation_vector(*ov)
        for row in range(3):
            assert rebuilt[row][:3] == pytest.approx(transform[row][:3], abs=1e-9)
    # At the poles Viam sets lon = 0, so theta carries the whole spin.
    for theta in (0.0, 37.0, -120.0):
        for oz in (1.0, -1.0):
            rotation = model.rotation_from_orientation_vector(0.0, 0.0, oz, theta)
            assert model.viam_orientation_vector(rotation)[3] == pytest.approx(theta)
    # Known value: +Z pointing along +X with no spin is a +90 degree turn about Y.
    rotation = model.rotation_from_orientation_vector(1.0, 0.0, 0.0, 0.0)
    assert [row[2] for row in rotation[:3]] == pytest.approx([1.0, 0.0, 0.0], abs=1e-12)


def test_planned_destination_is_the_goal_flange_in_the_current_flange_frame():
    current = [10.0, 5.0, -20.0, 30.0, 10.0, -5.0, 15.0]
    goal = list(GESTURES["point"].steps[0].right)
    destination = planned_destination("right", "right-arm", current, goal)
    assert destination.reference_frame == "right-arm"
    pose = destination.pose
    relative = model.rotation_from_orientation_vector(pose.o_x, pose.o_y, pose.o_z, pose.theta)
    relative[0][3], relative[1][3], relative[2][3] = pose.x / 1000.0, pose.y / 1000.0, pose.z / 1000.0
    start = model.arm_transform("right", [math.radians(v) for v in current])
    expected = model.arm_transform("right", [math.radians(v) for v in goal])
    reached = model._matmul(start, relative)
    for row in range(3):
        assert reached[row] == pytest.approx(expected[row], abs=1e-9)


# --- Service -------------------------------------------------------------------


@pytest.fixture(autouse=True)
def instant_holds(monkeypatch):
    async def no_wait(self, seconds):
        await asyncio.sleep(0)

    monkeypatch.setattr(Gestures, "_hold", no_wait)


class StubArm:
    def __init__(self, joints=None, delay=0.0, fail=False, log=None):
        self.joints = list(joints or REST)
        self.delay = delay
        self.fail = fail
        self.log = log
        self.moves: list[tuple[list[float], dict | None]] = []
        self.stops = 0

    async def get_joint_positions(self, **kwargs):
        return JointPositions(values=list(self.joints))

    async def move_to_joint_positions(self, positions, *, extra=None, **kwargs):
        if self.fail:
            raise RuntimeError("motor fault")
        if self.delay:
            await asyncio.sleep(self.delay)
        self.moves.append((list(positions.values), extra))
        self.joints = list(positions.values)
        if self.log is not None:
            self.log.append("arm-done")

    async def stop(self, **kwargs):
        self.stops += 1


class StubGripper:
    def __init__(self, open_amount=1.0, holding=False, inputs=True, delay=0.0, log=None):
        self.open_amount = open_amount
        self.holding = holding
        self.inputs = inputs
        self.delay = delay
        self.log = log
        self.actions: list = []

    async def is_holding_something(self, **kwargs):
        return Gripper.HoldingStatus(is_holding_something=self.holding)

    async def get_current_inputs(self, **kwargs):
        return [self.open_amount]

    async def _act(self, action, amount):
        if self.log is not None:
            self.log.append("gripper-start")
        if self.delay:
            await asyncio.sleep(self.delay)
        self.actions.append(action)
        self.open_amount = amount

    async def grab(self, **kwargs):
        await self._act("grab", 0.0)
        return False

    async def open(self, **kwargs):
        await self._act("open", 1.0)

    async def go_to_inputs(self, values, **kwargs):
        if not self.inputs:
            raise NotImplementedError("no inputs")
        await self._act(("to", values[0]), values[0])


class StubMotion:
    """Records planned moves and lands each arm on the next queued joint target."""

    def __init__(self, arms, targets):
        self.arms = arms
        self.targets = {name: list(queue) for name, queue in targets.items()}
        self.moves = []
        self.kwargs = []

    async def move(self, component_name, destination, **kwargs):
        self.moves.append((component_name, destination))
        self.kwargs.append(kwargs)
        self.arms[component_name].joints = list(self.targets[component_name].pop(0))
        return True


def _service(arms=None, grippers=None, motion=None, **attributes):
    arms = arms or {"right": StubArm(), "left": StubArm()}
    config_attributes = {"right_arm": "right-arm", "left_arm": "left-arm", **attributes}
    dependencies = {
        Arm.get_resource_name("right-arm"): arms["right"],
        Arm.get_resource_name("left-arm"): arms["left"],
    }
    for side, gripper in (grippers or {}).items():
        config_attributes[f"{side}_gripper"] = f"{side}-gripper"
        dependencies[Gripper.get_resource_name(f"{side}-gripper")] = gripper
    if motion is not None:
        config_attributes["motion"] = "builtin"
        dependencies[Motion.get_resource_name("builtin")] = motion
    config = ComponentConfig(name="gestures")
    config.attributes.CopyFrom(dict_to_struct(config_attributes))
    return Gestures.new(config, dependencies), arms


def test_validate_config_lists_dependencies():
    config = ComponentConfig(name="gestures")
    config.attributes.CopyFrom(
        dict_to_struct(
            {"right_arm": "right-arm", "left_arm": "left-arm", "right_gripper": "right-gripper", "motion": "builtin"}
        )
    )
    required, optional = Gestures.validate_config(config)
    assert list(required) == ["right-arm", "left-arm", "right-gripper", "builtin"]
    assert list(optional) == []
    config.attributes.CopyFrom(dict_to_struct({"right_arm": "right-arm"}))
    with pytest.raises(ValueError, match="left_arm is required"):
        Gestures.validate_config(config)
    config.attributes.CopyFrom(dict_to_struct({"right_arm": "r", "left_arm": "l", "return_to": "home"}))
    with pytest.raises(ValueError, match="return_to"):
        Gestures.validate_config(config)


def test_list_names_every_gesture_and_random():
    async def run():
        service, _arms = _service()
        listed = await service.do_command({"command": "list"})
        names = [item["name"] for item in listed["gestures"]]
        assert names == list(GESTURES)
        for required in (
            "wave",
            "wave-left",
            "wave-right",
            "clap",
            "hug",
            "point",
            "point-left",
            "point-right",
            "gunslinger",
        ):
            assert required in names
        assert "random" in listed["commands"]
        assert listed["planning"] is False
        with pytest.raises(ValueError, match="unsupported DoCommand"):
            await service.do_command({"command": "moonwalk"})

    asyncio.run(run())


def test_wave_right_moves_only_the_right_arm_and_returns_to_start():
    async def run():
        start = [5.0, 3.0, 0.0, 10.0, 0.0, 0.0, 0.0]
        service, arms = _service(arms={"right": StubArm(start), "left": StubArm()}, speed_scale=0.5)
        result = await service.do_command({"command": "wave-right", "repeat": 1})
        assert result["ok"] is True
        assert result["gesture"] == "wave-right"
        assert result["planned"] is False
        assert result["returned_to"] == "start"
        gesture = GESTURES["wave-right"]
        expected = [step.right for step in gesture.sequence(1)] + [tuple(start)]
        assert [tuple(values) for values, _extra in arms["right"].moves] == [tuple(pose) for pose in expected]
        speeds = [extra["speed_scale"] for _values, extra in arms["right"].moves]
        assert speeds == pytest.approx([step.speed * 0.5 for step in gesture.sequence(1)] + [1.5 * 0.5])
        assert arms["left"].moves == []
        assert arms["right"].joints == start

    asyncio.run(run())


def test_return_to_neutral_or_none():
    async def run():
        start = [20.0, 10.0, 0.0, 30.0, 0.0, 0.0, 0.0]
        service, arms = _service(arms={"right": StubArm(start), "left": StubArm(mirror(start))})
        await service.do_command({"command": "shrug", "return_to": "neutral"})
        assert arms["right"].joints == list(REST)
        assert arms["left"].joints == pytest.approx(list(REST))
        await service.do_command({"command": "shrug", "return_to": "none"})
        assert arms["right"].joints == list(GESTURES["shrug"].steps[0].right)

    asyncio.run(run())


def test_point_is_planned_through_the_motion_service_and_restores_the_gripper():
    async def run():
        arms = {"right": StubArm(), "left": StubArm()}
        point = GESTURES["point"].steps[0].right
        motion = StubMotion({"right-arm": arms["right"], "left-arm": arms["left"]}, {"right-arm": [point]})
        gripper = StubGripper(open_amount=1.0)
        service, _ = _service(arms=arms, grippers={"right": gripper}, motion=motion)
        result = await service.do_command({"command": "point"})
        assert result["ok"] is True
        assert result["planned"] is True
        # The move out is planned; the return is a joint move to the exact start.
        assert [name for name, _destination in motion.moves] == ["right-arm"]
        first = motion.moves[0][1]
        assert first.reference_frame == "right-arm"
        assert first == planned_destination("right", "right-arm", list(REST), point)
        assert [values for values, _extra in arms["right"].moves] == [list(REST)]
        assert arms["left"].moves == []
        # The gripper goes back to exactly where it started.
        assert gripper.actions == ["grab", ("to", 1.0)]
        assert arms["right"].joints == list(REST)
        # Shoulder links may overlap the torso box; the call is bounded by plan_timeout_s.
        kwargs = motion.kwargs[0]
        assert kwargs["timeout"] == 30.0
        allowed = {
            (pair.frame1, pair.frame2) for spec in kwargs["constraints"].collision_specification for pair in spec.allows
        }
        assert allowed == {
            ("body", f"{side}-arm:openarm_{side}_{link}") for side in ("right", "left") for link in ("link1", "link2")
        }

        unchecked, _ = _service(
            arms=arms, motion=StubMotion({"right-arm": arms["right"]}, {"right-arm": [point]}), body_frame=""
        )
        await unchecked.do_command({"command": "point", "return_to": "none"})
        assert unchecked.motion.kwargs[0]["constraints"] is None

    asyncio.run(run())


def test_point_falls_back_to_joint_space_without_a_motion_service():
    async def run():
        service, arms = _service()
        result = await service.do_command({"command": "point-left", "return_to": "none"})
        assert result["planned"] is False
        assert arms["left"].joints == list(GESTURES["point-left"].steps[0].left)
        assert arms["right"].moves == []

    asyncio.run(run())


def test_plan_option_needs_a_motion_service_and_a_planned_gesture():
    async def run():
        service, _arms = _service()
        with pytest.raises(ValueError, match="motion"):
            await service.do_command({"command": "point", "plan": True})
        arms = {"right": StubArm(), "left": StubArm()}
        motion = StubMotion({"right-arm": arms["right"], "left-arm": arms["left"]}, {})
        planned, _ = _service(arms=arms, motion=motion)
        with pytest.raises(ValueError, match="choreographed"):
            await planned.do_command({"command": "wave", "plan": True})
        # plan: false keeps a planned gesture in joint space.
        result = await planned.do_command({"command": "point", "plan": False, "return_to": "none"})
        assert result["planned"] is False
        assert motion.moves == []

    asyncio.run(run())


def test_point_at_a_target_uses_the_arm_on_that_side():
    async def run():
        service, arms = _service()
        # Viam body frame: +X right, +Y forward. This target is front-left at chest height.
        target = {"x": -400.0, "y": 600.0, "z": 700.0}
        result = await service.do_command({"command": "point", "target": target, "return_to": "none"})
        assert result["ok"] is True
        assert arms["right"].moves == []
        pose = arms["left"].joints
        spot = library.body_to_description(target["x"], target["y"], target["z"])
        shoulder = library.shoulder_mm("left")
        expected = _unit([want - origin for want, origin in zip(spot, shoulder)])
        assert _hand_axis("left", pose) == pytest.approx(expected, abs=1e-6)

        await service.do_command({"command": "point", "arm": "left", "return_to": "none"})
        assert _hand_axis("left", arms["left"].joints)[0] > 0.95
        with pytest.raises(ValueError, match="cannot point there"):
            await service.do_command({"command": "point", "target": target, "arm": "right"})
        with pytest.raises(ValueError, match="target must be"):
            await service.do_command({"command": "point", "target": {"x": 1}})

    asyncio.run(run())


def test_a_gripper_holding_something_is_left_alone():
    async def run():
        gripper = StubGripper(open_amount=0.3, holding=True)
        service, _arms = _service(grippers={"right": gripper})
        await service.do_command({"command": "point-right"})
        assert gripper.actions == []

    asyncio.run(run())


def test_random_plays_a_gesture_from_the_choices_without_repeating():
    async def run():
        service, _arms = _service()
        first = await service.do_command(
            {"command": "random", "choices": ["shrug", "point-right"], "return_to": "none"}
        )
        second = await service.do_command(
            {"command": "random", "choices": ["shrug", "point-right"], "return_to": "none"}
        )
        assert first["command"] == "random"
        assert {first["gesture"], second["gesture"]} == {"shrug", "point-right"}
        only = await service.do_command({"command": "random", "choices": ["shrug"], "return_to": "none"})
        assert only["gesture"] == "shrug"
        with pytest.raises(ValueError, match="unknown gestures"):
            await service.do_command({"command": "random", "choices": ["moonwalk"]})
        # plan: true applies only when random lands on a planned gesture.
        with pytest.raises(ValueError, match="motion"):
            await service.do_command({"command": "random", "choices": ["point"], "plan": True})
        result = await service.do_command(
            {"command": "random", "choices": ["shrug"], "plan": True, "return_to": "none"}
        )
        assert result["planned"] is False

    asyncio.run(run())


def test_stop_cancels_a_background_gesture_and_stops_both_arms():
    async def run():
        arms = {"right": StubArm(delay=0.05), "left": StubArm(delay=0.05)}
        service, _ = _service(arms=arms)
        started = await service.do_command({"command": "wave", "wait": False})
        assert started == {"ok": True, "command": "wave", "gesture": "wave", "planned": False, "started": True}
        await asyncio.sleep(0.12)
        assert await service.get_status() == {"running": True, "gesture": "wave", "planning": False}
        stopped = await service.do_command({"command": "stop"})
        assert stopped == {"ok": True, "command": "stop", "stopped": True}
        assert arms["right"].stops >= 1 and arms["left"].stops >= 1
        assert await service.get_status() == {"running": False, "gesture": "", "planning": False}
        moves = len(arms["right"].moves)
        await asyncio.sleep(0.15)
        assert len(arms["right"].moves) == moves

    asyncio.run(run())


def test_a_new_gesture_replaces_the_running_one():
    async def run():
        arms = {"right": StubArm(delay=0.02), "left": StubArm(delay=0.02)}
        service, _ = _service(arms=arms)
        waving = asyncio.create_task(service.do_command({"command": "wave"}))
        await asyncio.sleep(0.05)
        shrug = await service.do_command({"command": "shrug", "return_to": "none"})
        assert shrug["ok"] is True
        replaced = await waving
        assert replaced["ok"] is False and replaced["cancelled"] is True
        assert arms["right"].joints == list(GESTURES["shrug"].steps[0].right)

    asyncio.run(run())


def test_a_failed_move_stops_both_arms():
    async def run():
        arms = {"right": StubArm(fail=True), "left": StubArm(delay=0.2)}
        service, _ = _service(arms=arms)
        with pytest.raises(RuntimeError, match="motor fault"):
            await service.do_command({"command": "clap"})
        assert arms["left"].moves == []
        assert arms["right"].stops == 1 and arms["left"].stops == 1

    asyncio.run(run())


def test_option_validation():
    async def run():
        service, _arms = _service()
        with pytest.raises(ValueError, match="speed_scale"):
            await service.do_command({"command": "wave", "speed_scale": 0})
        with pytest.raises(ValueError, match="repeat"):
            await service.do_command({"command": "wave", "repeat": 50})
        with pytest.raises(ValueError, match="return_to"):
            await service.do_command({"command": "wave", "return_to": "home"})

    asyncio.run(run())


def test_gesture_runs_on_the_fake_arm_and_gripper_models():
    from openarm_viam.models.arm import FakeArm
    from openarm_viam.models.gripper import FakeGripper

    def config(name, attributes):
        item = ComponentConfig(name=name)
        item.attributes.CopyFrom(dict_to_struct(attributes))
        return item

    async def run():
        right_arm = FakeArm.new(config("right-arm", {"side": "right"}), {})
        left_arm = FakeArm.new(config("left-arm", {"side": "left"}), {})
        gripper = FakeGripper.new(config("right-gripper", {"side": "right"}), {})
        await gripper.open()
        service, _ = _service(arms={"right": right_arm, "left": left_arm}, grippers={"right": gripper}, speed_scale=4.0)
        result = await service.do_command({"command": "point-right", "return_to": "none"})
        assert result["ok"] is True
        reached = list((await right_arm.get_joint_positions()).values)
        assert reached == pytest.approx(list(GESTURES["point-right"].steps[0].right), abs=1e-6)
        assert (await gripper.get_current_inputs()) == [0.0]
        # Returning to the start pose also reopens a gripper the gesture closed.
        await gripper.open()
        await service.do_command({"command": "point-right"})
        assert list((await right_arm.get_joint_positions()).values) == pytest.approx(reached, abs=1e-6)
        assert (await gripper.get_current_inputs()) == [1.0]
        await service.do_command({"command": "shrug", "return_to": "neutral", "speed_scale": 4.0})
        assert list((await right_arm.get_joint_positions()).values) == pytest.approx([0.0] * 7, abs=1e-6)
        assert list((await left_arm.get_joint_positions()).values) == pytest.approx([0.0] * 7, abs=1e-6)

    asyncio.run(run())


# --- Gripper gestures ------------------------------------------------------------


def test_gripper_actions_accept_amounts():
    assert library.gripper_amount("open") == 1.0
    assert library.gripper_amount("close") == 0.0
    assert library.gripper_amount(0.35) == 0.35
    with pytest.raises(ValueError, match="between 0"):
        Step(right_gripper=1.5)
    with pytest.raises(ValueError, match="gripper action"):
        Step(left_gripper="squeeze")


def test_gripper_gestures_are_listed_with_their_hands():
    async def run():
        service, _arms = _service()
        listed = {item["name"]: item for item in (await service.do_command({"command": "list"}))["gestures"]}
        for name in ("jazz-hands", "bye-bye", "crab", "talk", "gimme"):
            assert listed[name]["grippers"] is True
        assert listed["wave"]["grippers"] is False
        assert listed["talk"]["arms"] == ["right"]
        assert listed["crab"]["arms"] == ["right", "left"]

    asyncio.run(run())


def test_talk_opens_and_closes_the_mouth_then_restores_the_gripper():
    async def run():
        gripper = StubGripper(open_amount=1.0)
        service, arms = _service(grippers={"right": gripper})
        result = await service.do_command({"command": "talk", "repeat": 2})
        assert result["ok"] is True
        assert gripper.actions == ["grab", ("to", 0.6), "grab", ("to", 0.6), "grab", ("to", 1.0)]
        assert arms["left"].moves == []
        assert arms["right"].joints == list(REST)

    asyncio.run(run())


def test_crab_snaps_one_claw_and_then_the_other():
    async def run():
        right_gripper, left_gripper = StubGripper(), StubGripper()
        service, _arms = _service(grippers={"right": right_gripper, "left": left_gripper})
        await service.do_command({"command": "crab", "repeat": 1})
        assert right_gripper.actions == ["open", "grab", "open", "open", ("to", 1.0)]
        assert left_gripper.actions == ["open", "open", "grab", "open", ("to", 1.0)]

    asyncio.run(run())


def test_grippers_move_while_the_arms_move():
    async def run():
        log: list[str] = []
        arms = {"right": StubArm(delay=0.05, log=log), "left": StubArm()}
        gripper = StubGripper(delay=0.01, log=log)
        service, _ = _service(arms=arms, grippers={"right": gripper})
        await service.do_command({"command": "talk", "repeat": 1, "return_to": "none"})
        # The first step closes the mouth while the arm is still on its way.
        assert log.index("gripper-start") < log.index("arm-done")

    asyncio.run(run())


def test_gripper_without_inputs_falls_back_to_open_and_grab():
    async def run():
        gripper = StubGripper(open_amount=1.0, inputs=False)
        service, _arms = _service(grippers={"right": gripper})
        await service.do_command({"command": "talk", "repeat": 1})
        # 0.6 is nearer open, and the restore to 1.0 also falls back to open().
        assert gripper.actions == ["grab", "open", "grab", "open"]

    asyncio.run(run())


def test_gripper_gestures_still_move_the_arms_without_grippers():
    async def run():
        service, arms = _service()
        result = await service.do_command({"command": "gimme", "repeat": 1, "return_to": "none"})
        assert result["ok"] is True
        assert arms["right"].joints == list(GESTURES["gimme"].cycle[1].right)
        assert arms["left"].joints == pytest.approx(list(GESTURES["gimme"].cycle[1].left))

    asyncio.run(run())
