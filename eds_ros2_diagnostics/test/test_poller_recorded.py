# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""The poller on frames recorded from EDS native_sim ECUs (fixtures/recorded_frames.json)."""
from conftest import ReplayTransport, recorded, recorded_phase
from eds_ros2_diagnostics import dtc as d
from eds_ros2_diagnostics.poller import EcuPoller
from eds_ros2_diagnostics.uds import UdsClient

ROBOT = "robot_joint_controller_ecu"


def kv(report):
    return dict(report.values)


def make(desc, table, **kw):
    tr = ReplayTransport(table)
    clock = iter(f"2026-12-12T18:00:{i:02d}.000Z" for i in range(60))
    p = EcuPoller(desc, UdsClient(tr, desc.p2_ms, desc.p2_star_ms), interface="vcan0",
                  clock_utc=lambda: next(clock), **kw)
    return p, tr


def test_boot_is_ok_with_no_dtc(robot):
    p, tr = make(robot, recorded_phase(ROBOT, "boot"))
    p.check_alive()
    p.poll_dtcs()
    reps = p.reports()
    assert len(reps) == 1
    ecu = reps[0]
    assert ecu.level == d.OK and ecu.message == "no DTC"
    assert ecu.name == "eds/RobotJointController"
    assert ecu.hardware_id == "RobotJointController@vcan0:0x7E0"
    v = kv(ecu)
    assert v["comm"] == "ok" and v["dtc.count"] == "0" and v["dtc.status_mask"] == "0xAF"
    assert v["description.generator"] == "Xaloqi EDS codegen 1.34.0"
    assert tr.sent == ["3E00", "1902AF"]


def test_supported_dtcs_match_description(robot):
    p, _ = make(robot, recorded_phase(ROBOT, "boot"))
    assert p.check_supported_dtcs() == []


def test_fault_is_error_with_status_keys(robot):
    p, tr = make(robot, recorded_phase(ROBOT, "fault"))
    p.poll_dtcs()
    ecu, dtc = p.reports()
    assert ecu.level == d.ERROR and ecu.message == "1 DTC: 1 failing"
    assert dtc.level == d.ERROR
    assert dtc.name == "eds/RobotJointController/dtc/0xA00101"
    assert dtc.message.startswith("failing: Axis 0 motor over-temperature")
    v = kv(dtc)
    assert v["dtc"] == "0xA00101" and v["status"] == "0x2B" and v["state"] == "failing"
    assert v["status.testFailed"] == "true" and v["status.confirmedDTC"] == "true"
    assert v["status.pendingDTC"] == "false" and v["status.testFailedSinceLastClear"] == "true"
    assert v["severity"] == "check_immediately" and v["severity_byte"] == "0x81"
    assert v["first_seen_utc"] == v["last_change_utc"]
    # The description gives this DTC no snapshot or extended data: nothing fetched.
    assert tr.sent == ["1902AF"]


def test_records_fetched_only_on_change(bms):
    table = recorded_phase("bms_ecu", "fault")
    p, tr = make(bms, table)
    p.poll_dtcs()
    p.poll_dtcs()
    p.poll_dtcs()
    assert tr.sent == ["1902AF", "1904D10100FF", "1906D10100FF", "1902AF", "1902AF"]
    # status changes 0x7F -> 0x2F: fetched again
    tr.table["1902AF"] = "5902FFD101002F"
    p.poll_dtcs()
    assert tr.sent[-3:] == ["1902AF", "1904D10100FF", "1906D10100FF"]


def test_bms_snapshot_and_extended_decoded(bms):
    p, _ = make(bms, recorded_phase("bms_ecu", "fault"))
    p.poll_dtcs()
    ecu, dtc = p.reports()
    v = kv(dtc)
    assert v["status"] == "0x7F" and v["state"] == "failing"
    # Snapshot 0x01 "pack": 0xDD00 holds the simulated pack's boot value, 25 degC.
    temp = [k for k in v if k.startswith("snapshot.0x01.") and v[k] == "25"]
    assert temp, v
    assert v[temp[0] + ".unit"] == "degC"
    assert any(k.startswith("snapshot.0x02.") for k in v)
    assert v["extended.0x01.occurrence_counter"] == "1"
    assert v["extended.0x10.app"] == "01"
    assert "snapshot.error" not in v and "extended.error" not in v


def test_heal_reports_not_present_once(robot):
    p, _ = make(robot, recorded_phase(ROBOT, "fault"))
    p.poll_dtcs()
    p.client._t.table["1902AF"] = "5902FF"
    p.poll_dtcs()
    ecu, dtc = p.reports()
    assert ecu.level == d.OK and ecu.message == "no DTC"
    assert dtc.level == d.OK and kv(dtc)["state"] == "not_present" and kv(dtc)["status"] == "0x00"
    assert kv(dtc)["last_change_utc"] != kv(dtc)["first_seen_utc"]
    p.poll_dtcs()
    assert len(p.reports()) == 1


def test_no_response_is_stale(robot):
    p, tr = make(robot, recorded_phase(ROBOT, "fault"))
    p.poll_dtcs()
    tr.silent = True
    p.poll_dtcs()
    ecu, dtc = p.reports()
    assert ecu.level == d.STALE and ecu.message.startswith("no response since 2026-12-12T18:00:00")
    assert dtc.level == d.STALE and kv(ecu)["comm"] == "no_response"


def test_dids_batched_and_decoded(robot):
    p, tr = make(robot, recorded(ROBOT, "boot"),
                 data_dids=[0xA000, 0xA001, 0xA002, 0xA003, 0xA004], dids_per_request=3)
    p.poll_dids()
    assert tr.sent == ["22A000A001A002", "22A003A004"]
    v = kv(p.reports()[0])
    assert v["did.Axis0Position"] == "-62.658" and v["did.Axis0Position.unit"] == "deg"
    assert v["did.Axis0Velocity"] == "3.00" and v["did.Axis0Velocity.unit"] == "rpm"
    assert v["did.Axis0MotorTemperature"] == "31" and v["did.Axis0MotorTemperature.unit"] == "degC"


def test_batch_refused_falls_back_to_single(robot):
    table = recorded(ROBOT, "boot")
    table["22A003A010"] = "7F2231"
    table["22A003"] = "62A00347"
    table["22A010"] = "7F2231"
    p, tr = make(robot, table, data_dids=[0xA003, 0xA010], dids_per_request=3)
    p.poll_dids()
    assert tr.sent == ["22A003A010", "22A003", "22A010"]
    v = kv(p.reports()[0])
    assert v["did.Axis0MotorTemperature"] == "31"
    assert v["did.Axis0PositionOffset.error"] == "negative_response 0x31"
    p.poll_dids()
    assert tr.sent[3:] == ["22A003", "22A010"]


def test_read_did_service_path(robot):
    p, tr = make(robot, recorded(ROBOT, "boot"))
    raw, values = p.read_did(0xF190)
    assert raw.decode() == "XALOQIROBOT000001"
    # 0xF190 has no encoding in the description (EDS#749): opaque hex bytes.
    assert values == [("did.RobotSerialNumber", "58 41 4C 4F 51 49 52 4F 42 4F 54 30 30 30 30 30 31")]
    assert tr.sent == ["22F190"]


def test_level_mapping_configurable(robot):
    lm = d.LevelMap(test_failed=d.WARN, pending_or_confirmed=d.OK, other=d.OK)
    p, _ = make(robot, recorded_phase(ROBOT, "fault"), level_map=lm)
    p.poll_dtcs()
    assert [r.level for r in p.reports()] == [d.WARN, d.WARN]


def test_states():
    assert d.state(0x2B) == "failing"
    assert d.state(0x24) == "pending"
    assert d.state(0x28) == "confirmed"
    assert d.state(0x20) == "healed"
    assert d.state(0x50) == "not_tested"
    assert d.state(0x00) == "passed"
    assert d.LevelMap().level(0x28) == d.WARN and d.LevelMap().level(0x20) == d.OK
