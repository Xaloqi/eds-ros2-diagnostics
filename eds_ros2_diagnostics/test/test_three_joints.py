# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""The three-joint launch file's descriptions (EDS examples/robot_arm_three_joints)."""
import ast
from pathlib import Path

from eds_ros2_diagnostics import description as descmod

PKG = Path(__file__).resolve().parent.parent
LAUNCH = PKG / "launch" / "robot_arm_three_joints.launch.py"


def _launch_constants():
    tree = ast.parse(LAUNCH.read_text())
    out = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            out[node.targets[0].id] = ast.literal_eval(node.value)
    return out


def _ecus():
    names = _launch_constants()["JOINT_DESCRIPTIONS"]
    return descmod.load_all([str(PKG / "config" / n) for n in names])


def test_launch_file_names_three_shipped_descriptions():
    names = _launch_constants()["JOINT_DESCRIPTIONS"]
    assert len(names) == 3
    for n in names:
        assert (PKG / "config" / n).is_file(), n


def test_three_ecus_with_their_own_ids():
    ecus = _ecus()          # load_all refuses two descriptions with one request/response pair
    assert [e.name for e in ecus] == ["RobotArmJoint1", "RobotArmJoint2", "RobotArmJoint3"]
    assert [(e.can.request_id, e.can.response_id) for e in ecus] == [
        (0x7E1, 0x7E9), (0x7E2, 0x7EA), (0x7E3, 0x7EB)]


def test_data_dids_resolve_in_every_joint():
    dids = _launch_constants()["DATA_DIDS"]
    for ecu in _ecus():
        assert [ecu.resolve_did(t) for t in dids] == [0xA000, 0xA003, 0xA004]


def test_joint_fault_has_a_snapshot_to_decode():
    # EDS#756: 0xA00101 stores a snapshot (0xA003, 0xA000) and an occurrence counter.
    for ecu in _ecus():
        dtc = ecu.dtcs[0xA00101]
        assert [s["dids"] for s in dtc["snapshots"]] == [["0xA003", "0xA000"]]
        assert [x["content"] for x in dtc["extended_data"]] == ["occurrence_counter"]
