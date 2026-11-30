import json
import math
from pathlib import Path

from openarm_viam.description import gripper_tcp_mm, head_stereo_mm, mount_mm
from openarm_viam.fragment_config import bimanual_fragment

ROOT = Path(__file__).parents[1] / "fragments"


def _load(name: str) -> dict:
    return json.loads((ROOT / name).read_text())


def test_fragment_files_match_the_builder():
    assert _load("openarm-bimanual.json") == bimanual_fragment(fake=False)
    assert _load("openarm-bimanual-fake.json") == bimanual_fragment(fake=True)


def test_fragments_share_names_and_frames():
    hardware = _load("openarm-bimanual.json")
    fake = _load("openarm-bimanual-fake.json")
    hardware_components = {component["name"]: component for component in hardware["components"]}
    fake_components = {component["name"]: component for component in fake["components"]}
    assert set(hardware_components) == set(fake_components)
    assert set(hardware_components) == {
        "body",
        "head-stereo",
        "right-arm",
        "right-gripper",
        "right-camera",
        "left-arm",
        "left-gripper",
        "left-camera",
    }
    for name in hardware_components:
        assert hardware_components[name]["frame"] == fake_components[name]["frame"]

    assert hardware["services"] == fake["services"]
    assert hardware["services"][0]["api"] == "rdk:service:motion"
    gestures = hardware["services"][1]
    assert gestures["api"] == "rdk:service:generic"
    assert gestures["model"] == "viam-labs:openarm-2:gestures"
    assert gestures["attributes"]["right_arm"] == "right-arm"
    assert gestures["attributes"]["left_arm"] == "left-arm"
    assert gestures["attributes"]["motion"] == hardware["services"][0]["name"]
    assert {gestures["attributes"]["right_gripper"], gestures["attributes"]["left_gripper"]} <= set(hardware_components)
    assert hardware_components["body"]["api"] == "rdk:component:camera"
    assert "type" not in hardware_components["right-arm"]
    assert "can_interface" not in fake_components["right-arm"]["attributes"]
    assert hardware_components["right-arm"]["attributes"]["can_interface"] == "can0"
    assert hardware_components["left-arm"]["attributes"]["can_interface"] == "can1"
    assert hardware_components["right-arm"]["model"] == "viam-labs:openarm-2:arm"
    assert fake_components["right-arm"]["model"] == "viam-labs:openarm-2:fake-arm"
    assert fake_components["left-gripper"]["model"] == "viam-labs:openarm-2:fake-gripper"

    right_mount = mount_mm("right")
    left_mount = mount_mm("left")
    tcp = gripper_tcp_mm()
    head = head_stereo_mm()
    assert hardware_components["right-arm"]["frame"]["parent"] == "body"
    assert hardware_components["right-arm"]["frame"]["translation"] == {
        "x": -right_mount[1],
        "y": right_mount[0],
        "z": right_mount[2],
    }
    assert hardware_components["left-arm"]["frame"]["translation"] == {
        "x": -left_mount[1],
        "y": left_mount[0],
        "z": left_mount[2],
    }
    half = math.sqrt(2) / 2
    assert hardware_components["right-arm"]["frame"]["orientation"] == {
        "type": "quaternion",
        "value": {"w": half, "x": 0, "y": 0, "z": half},
    }
    assert (
        hardware_components["left-arm"]["frame"]["orientation"]
        == hardware_components["right-arm"]["frame"]["orientation"]
    )
    assert hardware_components["head-stereo"]["frame"]["parent"] == "body"
    assert hardware_components["head-stereo"]["frame"]["translation"] == {"x": -head[1], "y": head[0], "z": head[2]}
    assert hardware_components["head-stereo"]["frame"]["geometry"]["type"] == "box"
    head_orientation = hardware_components["head-stereo"]["frame"]["orientation"]["value"]
    assert head_orientation == {"x": 0, "y": 1, "z": 0, "th": -90}
    assert (
        hardware_components["head-stereo"]["frame"]["geometry"]["x"]
        > hardware_components["head-stereo"]["frame"]["geometry"]["y"]
    )
    assert hardware_components["right-gripper"]["frame"]["parent"] == "right-arm"
    assert hardware_components["right-gripper"]["frame"]["translation"] == {"x": tcp[0], "y": tcp[1], "z": tcp[2]}
    assert hardware_components["right-camera"]["frame"]["parent"] == "right-gripper"
    assert hardware_components["left-camera"]["frame"]["parent"] == "left-gripper"
    assert (
        hardware_components["body"]["frame"]["geometry"]["translation"]["z"]
        + hardware_components["body"]["frame"]["geometry"]["z"] / 2
        < head[2]
    )
