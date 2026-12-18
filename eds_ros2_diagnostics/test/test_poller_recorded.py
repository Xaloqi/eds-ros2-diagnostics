# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""The poller on frames recorded from EDS native_sim ECUs (fixtures/recorded_frames.json)."""
import pytest

from conftest import ReplayTransport, recorded, recorded_phase
from eds_ros2_diagnostics.allowlist import is_allowed
from eds_ros2_diagnostics import dtc as d
from eds_ros2_diagnostics.poller import EcuPoller
from eds_ros2_diagnostics.uds import UdsClient, UdsError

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
    assert v["description.generator"] == "Xaloqi EDS codegen 1.35.0"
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
    # Since v1.35.0 the description gives this DTC snapshot 0x01 and extended data 0x01:
    # fetched once, on the first sight of the DTC.
    assert tr.sent == ["1902AF", "1904A00101FF", "1906A00101FF"]
    assert v["snapshot.0x01.Axis0MotorTemperature"] == "86"
    assert v["snapshot.0x01.Axis0MotorTemperature.unit"] == "degC"
    assert v["snapshot.0x01.Axis0Position"] == "-18.000"
    assert v["extended.0x01.occurrence_counter"] == "1"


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
    # Since v1.35.0 the description gives 0xF190 an ascii encoding (EDS#749).
    assert values == [("did.RobotSerialNumber", "XALOQIROBOT000001")]
    assert tr.sent == ["22F186", "22F190"]       # the session check, then the read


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


# -- another tester's session: 22 F1 86 first, nothing else while it lasts ------

OTHER = recorded_phase(ROBOT, "other_tester")        # 22F186 -> 62F18603
BOOT = recorded(ROBOT, "boot")                        # 22F186 -> 62F18601, 1902AF, ...


class Mono:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make_mono(desc, table, **kw):
    mono = Mono()
    p, tr = make(desc, table, clock_mono=mono, **kw)
    return p, tr, mono


def test_cycle_starts_with_the_session_check_once(robot):
    p, tr, _ = make_mono(robot, BOOT, data_dids=[0xA000, 0xA001, 0xA002, 0xA003, 0xA004])
    p.poll()
    assert tr.sent == ["22F186", "22A000A001A002", "22A003A004", "1902AF"]
    v = kv(p.reports()[0])
    assert v["session"] == "0x01" and v["comm"] == "ok"


def test_other_session_sends_only_the_check(robot):
    table = dict(BOOT)
    table.update(OTHER)
    p, tr, mono = make_mono(robot, table, data_dids=[0xA000])
    p.poll()
    assert tr.sent == ["22F186"]
    ecu = p.reports()[0]
    assert ecu.level == d.WARN
    assert ecu.message == "ECU in extended session: another tester is active, polling paused"
    v = kv(ecu)
    assert v["comm"] == "paused_other_tester" and v["session"] == "0x03"


def test_pause_is_longer_than_s3(robot):
    assert robot.s3_ms == 5000
    p, tr, mono = make_mono(robot, dict(OTHER))
    assert p.backoff_s > robot.s3_ms / 1000.0
    p.poll()
    mono.t += p.backoff_s - 0.01
    p.poll()                       # still inside the pause: not even the check goes out
    p.poll(dtcs=False)
    assert tr.sent == ["22F186"]
    mono.t += 0.02
    p.poll()
    assert tr.sent == ["22F186", "22F186"]


def test_pause_without_s3_in_the_description_is_6_s(robot):
    import dataclasses
    p, _tr, _ = make_mono(dataclasses.replace(robot, s3_ms=0), dict(OTHER))
    assert p.backoff_s == 6.0


def test_resumes_when_the_session_has_timed_out(robot):
    p, tr, mono = make_mono(robot, dict(OTHER))
    p.poll()
    assert p.reports()[0].level == d.WARN
    tr.table.update(BOOT)                                  # S3 ran out: default again
    mono.t += p.backoff_s + 0.01
    p.poll()
    assert tr.sent == ["22F186", "22F186", "1902AF"]
    ecu = p.reports()[0]
    assert ecu.level == d.OK and kv(ecu)["comm"] == "ok" and kv(ecu)["session"] == "0x01"


def test_dtc_reports_are_stale_while_paused(robot):
    p, tr, mono = make_mono(robot, recorded_phase(ROBOT, "fault"))
    tr.table["22F186"] = "62F18601"
    p.poll()
    assert [r.level for r in p.reports()] == [d.ERROR, d.ERROR]
    tr.table["22F186"] = "62F18603"
    mono.t += 1.0
    p.poll()
    ecu, dtc = p.reports()
    assert ecu.level == d.WARN and dtc.level == d.STALE


def test_busy_nrc_pauses_too(robot):
    p, tr, _ = make_mono(robot, {"22F186": "7F2221"})
    p.poll()
    assert tr.sent == ["22F186"]
    ecu = p.reports()[0]
    assert ecu.level == d.WARN and ecu.message.startswith("ECU busy (NRC 0x21): another tester is active")


def test_no_answer_to_the_check_polls_nothing_else(robot):
    p, tr, _ = make_mono(robot, dict(BOOT), data_dids=[0xA000])
    tr.silent = True
    p.poll()
    assert tr.sent == ["22F186"]
    ecu = p.reports()[0]
    assert ecu.level == d.STALE and kv(ecu)["comm"] == "no_response"


def test_read_did_service_is_refused_while_paused(robot):
    p, tr, mono = make_mono(robot, {**BOOT, **OTHER})
    p.poll()
    with pytest.raises(UdsError, match="another tester is active"):
        p.read_did(0xF190)
    assert tr.sent == ["22F186"]
    tr.table.update(BOOT)
    mono.t += p.backoff_s + 0.01
    raw, _values = p.read_did(0xF190)                       # the check, then the read
    assert tr.sent == ["22F186", "22F186", "22F190"] and raw


def test_poll_only_sends_allowlisted_requests(robot):
    p, tr, _ = make_mono(robot, BOOT, data_dids=[0xA000, 0xA001, 0xA002])
    p.poll()
    assert all(is_allowed(bytes.fromhex(r)) for r in tr.sent)


# -- firmware older than EDS v1.34.0: no 0xF186 (#4) ---------------------------

OLD_FIRMWARE = recorded_phase("robot_joint_controller_ecu_v1_33_1", "boot")   # 22F186 -> 7F2231


def test_old_firmware_says_why_and_polls_nothing(robot):
    p, tr, mono = make_mono(robot, dict(OLD_FIRMWARE), data_dids=[0xA003])
    p.poll()
    mono.t += 1.0
    p.poll()
    # The check only, every cycle: no 19 02 and no DID read without it (#3).
    assert tr.sent == ["22F186", "22F186"]
    ecu = p.reports()[0]
    assert ecu.level == d.STALE
    assert ecu.message == "ECU does not serve 0xF186: EDS firmware older than v1.34.0"
    v = kv(ecu)
    assert v["comm"] == "f186_not_served" and "session" not in v


def test_old_firmware_read_did_names_the_cause(robot):
    p, _tr, _ = make_mono(robot, dict(OLD_FIRMWARE))
    with pytest.raises(UdsError, match="EDS firmware older than v1.34.0"):
        p.read_did(0xA003)


def test_other_nrc_on_the_check_keeps_the_generic_text(robot):
    p, _tr, _ = make_mono(robot, {"22F186": "7F2222"})
    p.poll()
    assert kv(p.reports()[0])["comm"] == "negative_response 0x22"
