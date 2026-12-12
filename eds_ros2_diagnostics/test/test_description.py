# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
import copy
import json

import pytest

from conftest import BMS_DESC, ROBOT_DESC
from eds_ros2_diagnostics.description import DescriptionError, load_all, parse


def test_robot(robot):
    assert robot.name == "RobotJointController"
    assert (robot.can.request_id, robot.can.response_id) == (0x7E0, 0x7E8)
    assert (robot.p2_ms, robot.p2_star_ms) == (25, 5000)
    assert robot.resolve_did("Axis0MotorTemperature") == 0xA003
    assert robot.resolve_did("0xa003") == robot.resolve_did("A003") == 0xA003
    assert 0xA00101 in robot.dtcs
    with pytest.raises(DescriptionError):
        robot.resolve_did("0x1234")
    with pytest.raises(DescriptionError):
        robot.resolve_did("NoSuchDid")


def _doc():
    return json.loads(ROBOT_DESC.read_text())


def test_major_version_refused():
    d = _doc()
    d["description_version"] = "2.0.0"
    with pytest.raises(DescriptionError, match="not supported"):
        parse(d)


def test_doip_only_refused():
    d = _doc()
    d["transport"] = {"kind": "doip", "doip": {"logical_address": "0x0E80", "source_address": "0x0E00",
                                               "port": 13400, "discovery": True}}
    with pytest.raises(DescriptionError):
        parse(d)


def test_missing_key_refused():
    d = _doc()
    del d["dtcs"]
    with pytest.raises(DescriptionError):
        parse(d)


def test_two_ecus_same_pair_refused(tmp_path):
    d = _doc()
    d2 = copy.deepcopy(d)
    d2["ecu"]["name"] = "Joint2"
    p1, p2 = tmp_path / "a.json", tmp_path / "b.json"
    p1.write_text(json.dumps(d))
    p2.write_text(json.dumps(d2))
    with pytest.raises(DescriptionError, match="same CAN"):
        load_all([str(p1), str(p2)])
    with pytest.raises(DescriptionError, match="same ECU"):
        load_all([str(p1), str(p1)])
    d2["transport"]["can"]["request_id"] = "0x7E1"
    d2["transport"]["can"]["response_id"] = "0x7E9"
    p2.write_text(json.dumps(d2))
    assert [e.name for e in load_all([str(p1), str(p2)])] == ["RobotJointController", "Joint2"]


def test_bms_has_records(bms):
    t = bms.dtcs[0xD10100]
    assert len(t["snapshots"]) == 2 and len(t["extended_data"]) == 2
    assert BMS_DESC.exists()
