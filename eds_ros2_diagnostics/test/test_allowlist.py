# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""The read-only guarantee: nothing outside the allowlist reaches the socket."""
import socket

import pytest

from conftest import ReplayTransport, recorded
from eds_ros2_diagnostics.allowlist import RequestNotAllowed, check_request, is_allowed
from eds_ros2_diagnostics.description import DescriptionError
from eds_ros2_diagnostics.isotp import IsotpTransport
from eds_ros2_diagnostics.poller import EcuPoller
from eds_ros2_diagnostics.uds import UdsClient

WRITES_AND_CLEARS = [
    "2EA01000000064",   # WriteDataByIdentifier
    "14FFFFFF",         # ClearDiagnosticInformation
    "3101FF02",         # RoutineControl (ClearFaultHistory)
    "2FA0200301",       # InputOutputControlByIdentifier
    "1003", "1002",     # DiagnosticSessionControl
    "1101",             # ECUReset
    "2701", "2702" + "00" * 16,  # SecurityAccess
    "8502", "8501",     # ControlDTCSetting
    "280303",           # CommunicationControl
    "3D14000100000400000000",  # WriteMemoryByAddress
    "3400441000000000001000",  # RequestDownload
    "2A0200",           # ReadDataByPeriodicIdentifier (changes ECU state)
    "2C01F300A00001",   # DynamicallyDefineDataIdentifier
    "86054000",         # ResponseOnEvent
    "23440000000000000010",  # ReadMemoryByAddress (needs security)
    "29",               # Authentication
    "1955",             # 0x19 sub-function not allowed
    "1914",             # 0x19 0x14 (DTC fault detection counter): not on the list
    "3E01",             # TesterPresent with a reserved sub-function
]


def test_allowed_shapes():
    for h in ["22A000", "22A000A001A002", "1902AF", "1904A00101FF", "1906A00101FF", "190A", "3E00", "3E80"]:
        check_request(bytes.fromhex(h))


@pytest.mark.parametrize("h", WRITES_AND_CLEARS)
def test_writes_and_clears_refused(h):
    with pytest.raises(RequestNotAllowed):
        check_request(bytes.fromhex(h))


def test_every_other_service_refused():
    for sid in range(256):
        if sid in (0x19, 0x22, 0x3E):
            continue
        for tail in (b"", b"\x00", b"\x01\x02\x03", b"\xff" * 6):
            assert not is_allowed(bytes([sid]) + tail), hex(sid)


def test_read_dtc_subfunctions_exact():
    allowed = {0x02: 3, 0x04: 6, 0x06: 6, 0x0A: 2}
    for sub in range(256):
        for length in range(2, 8):
            req = bytes([0x19, sub]) + b"\x00" * (length - 2)
            assert is_allowed(req) == (allowed.get(sub) == length), (hex(sub), length)


def test_malformed_reads_refused():
    for h in ["", "22", "22A0", "22A000A0", "1902", "190200FF", "190A00", "3E", "3E0000"]:
        assert not is_allowed(bytes.fromhex(h)), h
    assert not is_allowed(bytes([0x22]) + b"\xA0\x00" * 33)


class _RecordingSocket:
    def __init__(self, *a):
        self.sent = []
        self.opts = []
        self.bound = None

    def setsockopt(self, level, opt, value):
        self.opts.append((level, opt, value))

    def bind(self, addr):
        self.bound = addr

    def settimeout(self, t):
        pass

    def send(self, data):
        self.sent.append(bytes(data))

    def close(self):
        pass


@pytest.mark.parametrize("h", WRITES_AND_CLEARS)
def test_transport_never_writes_refused_requests(h):
    sock = _RecordingSocket()
    t = IsotpTransport("vcan0", 0x7E0, 0x7E8, socket_factory=lambda *a: sock)
    t.open()
    with pytest.raises(RequestNotAllowed):
        t.send(bytes.fromhex(h))
    assert sock.sent == []


@pytest.mark.parametrize("h", WRITES_AND_CLEARS)
def test_client_never_writes_refused_requests(h):
    tr = ReplayTransport()
    with pytest.raises(RequestNotAllowed):
        UdsClient(tr, 25, 5000).request(bytes.fromhex(h))
    assert tr.sent == []


def test_configured_writes_cannot_be_sent(robot):
    """The description lists 0x2E, 0x14, 0x31 and writable DIDs, and the ECU
    accepts them in its services table. A full poll cycle with every readable
    DID configured still sends only allowlisted requests."""
    import json
    from conftest import ROBOT_DESC
    services = {s["sid"] for s in json.loads(ROBOT_DESC.read_text())["services"]}
    assert {"0x2E", "0x14", "0x31", "0x2F", "0x11"} <= services
    writable = [d for d, v in robot.dids.items() if "write" in v["access"]]
    assert writable, "the example has writable DIDs"
    tr = ReplayTransport(recorded("robot_joint_controller_ecu", "fault"))
    tr.table.update({"22A010": "7F2231", "22A011": "7F2231", "22A012": "7F2231"})
    readable = [d for d in robot.dids if robot.readable(d)]
    p = EcuPoller(robot, UdsClient(tr, 25, 5000), interface="vcan0",
                  data_dids=[0xA000, 0xA001, 0xA002, 0xA003, 0xA004], dids_per_request=3)
    p.check_alive()
    p.poll_dtcs()
    p.poll_dids()
    for did in writable:
        try:
            p.read_did(did)
        except Exception:
            pass
    assert tr.sent and all(is_allowed(bytes.fromhex(r)) for r in tr.sent), tr.sent
    assert {r[:2] for r in tr.sent} <= {"22", "19", "3E"}
    assert readable


def test_unreadable_did_is_refused_by_configuration(robot):
    fake = dict(robot.dids[0xA010])
    fake["access"] = ["write"]
    robot.dids[0xA010] = fake
    with pytest.raises(DescriptionError):
        EcuPoller(robot, UdsClient(ReplayTransport(), 25, 5000), interface="vcan0", data_dids=[0xA010])


def test_no_other_module_writes_to_a_socket():
    """Only isotp.py calls .send( on a socket, and it checks the allowlist first."""
    import pathlib
    pkg = pathlib.Path(__file__).resolve().parent.parent / "eds_ros2_diagnostics"
    for f in pkg.glob("*.py"):
        text = f.read_text()
        if f.name == "isotp.py":
            body = text.split("def send(", 1)[1].split("def recv(", 1)[0]
            assert body.index("check_request(payload)") < body.index("self._sock.send(")
            continue
        assert "_sock.send(" not in text and "socket.socket(" not in text, f.name
    assert socket.CAN_ISOTP == 6
