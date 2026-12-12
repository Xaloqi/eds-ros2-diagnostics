# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Integration: the lifecycle node against EDS robot_joint_controller_ecu on
native_sim, over a virtual CAN interface in its own network namespace.

Skipped unless both are set:
    EDS_ECU_EXE     path to the ECU's zephyr.exe (SocketCAN variant, interface zcan0)
    EDS_CAN_IFACE   the vcan interface the ECU uses (zcan0)
Optional:
    EDS_BUS_LOAD_OUT  write the measured frames/s as JSON to this path

Sequence (about 90 s, the ECU's fault sets 56 s after boot):
  A  defaults (no data DIDs): ECU OK, no DTC; frames/s measured for 10 s;
     every request the bridge sends is on the allowlist
  B  reconfigured with the example's five live DIDs: values published;
     frames/s measured for 10 s; read_did service answers
  C  the ECU's simulated over-temperature sets DTC 0xA00101: ERROR
  D  heal: the bridge is deactivated (it owns the request/response pair while
     active), the TEST HARNESS, not the bridge, sends 10 03, 85 02,
     14 FF FF FF and keeps the session with 3E 80 frames; the bridge is
     activated again and publishes OK (DTC not present)
  E  the harness stops its keep-alive and the bridge is inactive for longer
     than S3 (the bridge's polling would restart the ECU's S3 timer); the
     session times out, DTC setting is on again, the DTC comes back: ERROR
"""

from __future__ import annotations

import json
import os
import socket
import struct
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import pytest

EXE = os.environ.get("EDS_ECU_EXE", "")
IFACE = os.environ.get("EDS_CAN_IFACE", "")

pytestmark = pytest.mark.skipif(
    not (EXE and IFACE and Path(EXE).exists()),
    reason="set EDS_ECU_EXE and EDS_CAN_IFACE to run the native_sim integration test")

rclpy = pytest.importorskip("rclpy")

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402
from lifecycle_msgs.msg import State as LcState  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from eds_ros2_diagnostics.allowlist import is_allowed  # noqa: E402
from eds_ros2_diagnostics.node import EdsDiagnosticsNode  # noqa: E402
from eds_ros2_diagnostics_interfaces.srv import ReadDid  # noqa: E402

DESC = str(Path(__file__).resolve().parent.parent / "config" /
           "robot_joint_controller_ecu.eds_description.json")
ECU_STATUS = "eds/RobotJointController"
DTC_STATUS = "eds/RobotJointController/dtc/0xA00101"
REQ, RSP = 0x7E0, 0x7E8
LIVE_DIDS = ["Axis0Position", "Axis0Velocity", "Axis0Torque", "Axis0MotorTemperature",
             "Axis0StatusBitmask"]
CAN_FRAME = struct.Struct("=IB3x8s")


class BusCounter:
    """Counts CAN frames on REQ/RSP with a raw socket; keeps the requests."""

    def __init__(self, iface):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((iface,))
        self.sock.settimeout(0.2)
        self.frames = []          # (t, can_id, data)
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                raw = self.sock.recv(16)
            except socket.timeout:
                continue
            can_id, dlc, data = CAN_FRAME.unpack(raw)
            if can_id in (REQ, RSP):
                self.frames.append((time.monotonic(), can_id, data[:dlc]))

    def window(self, t0, t1):
        return [f for f in self.frames if t0 <= f[0] < t1]

    def close(self):
        self._stop.set()
        self._t.join()
        self.sock.close()


def requests_in(frames):
    """Requests on REQ: (complete, payload). Single frames are complete; a first
    frame gives only its first 6 bytes (enough for the SID). FC and CF skipped."""
    out = []
    for _t, can_id, data in frames:
        if can_id != REQ or not data:
            continue
        pci = data[0] >> 4
        if pci == 0:
            out.append((True, bytes(data[1:1 + (data[0] & 0x0F)])))
        elif pci == 1:
            out.append((False, bytes(data[2:8])))
    return out


def assert_read_only(frames):
    reqs = requests_in(frames)
    assert reqs, "no request seen"
    for complete, payload in reqs:
        assert payload[0] in (0x19, 0x22, 0x3E), payload.hex()
        if complete:
            assert is_allowed(payload), payload.hex()


class Listener:
    def __init__(self, node):
        self.latest = {}
        self.lock = threading.Lock()
        node.create_subscription(DiagnosticArray, "/diagnostics", self._cb, 50)

    def _cb(self, msg):
        with self.lock:
            for st in msg.status:
                self.latest[st.name] = (time.monotonic(), st)

    def get(self, name, since=0.0):
        with self.lock:
            item = self.latest.get(name)
        if item and item[0] >= since:
            return item[1]
        return None

    def wait(self, name, pred, timeout, since=None):
        since = time.monotonic() if since is None else since
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            st = self.get(name, since)
            if st is not None and pred(st):
                return st
            time.sleep(0.05)
        last = self.get(name)
        raise AssertionError(f"{name}: condition not met in {timeout} s; last: "
                             f"{None if last is None else (last.level, last.message)}")


def kv(st):
    return {v.key: v.value for v in st.values}


def harness_heal(iface):
    """TEST HARNESS (not the bridge): clear the DTC with DTC setting off.
    The bridge's allowlist refuses every one of these requests."""
    s = socket.socket(socket.AF_CAN, socket.SOCK_DGRAM, socket.CAN_ISOTP)
    s.bind((iface, RSP, REQ))
    s.settimeout(1.0)
    try:
        for req, want in (("1003", "5003"), ("8502", "C502"), ("14FFFFFF", "54")):
            s.send(bytes.fromhex(req))
            r = s.recv(4095)
            assert r.hex().upper().startswith(want), (req, r.hex())
    finally:
        s.close()


class KeepAlive:
    """3E 80 as raw single frames, so no second ISO-TP socket listens on RSP
    while the bridge runs (it would send duplicate flow-control frames)."""

    def __init__(self, iface):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((iface,))
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        frame = CAN_FRAME.pack(REQ, 8, bytes([0x02, 0x3E, 0x80, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC]))
        while not self._stop.is_set():
            self.sock.send(frame)
            self._stop.wait(1.5)

    def stop(self):
        self._stop.set()
        self._t.join()
        self.sock.close()


def fps(frames, seconds):
    return round(len(frames) / seconds, 2)


def test_inject_error_heal_ok():
    workdir = tempfile.mkdtemp(prefix="eds-ecu-")
    ecu = subprocess.Popen([EXE], cwd=workdir, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t_boot = time.monotonic()
    rclpy.init()
    node = EdsDiagnosticsNode(parameter_overrides=[
        Parameter("descriptions", value=[DESC]),
        Parameter("interface", value=IFACE),
    ])
    lnode = rclpy.create_node("eds_test_listener")
    listener = Listener(lnode)
    client = lnode.create_client(ReadDid, "/eds_diagnostics/read_did")
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    ex.add_node(lnode)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    bus = BusCounter(IFACE)
    result = {}
    keep = None
    try:
        time.sleep(1.0)

        # A: defaults
        assert node.trigger_configure().name == "SUCCESS"
        assert node.trigger_activate().name == "SUCCESS"
        st = listener.wait(ECU_STATUS, lambda s: s.level == DiagnosticStatus.OK, 5)
        assert st.message == "no DTC" and kv(st)["comm"] == "ok"
        time.sleep(1.0)
        t0 = time.monotonic()
        time.sleep(10.0)
        win = bus.window(t0, t0 + 10.0)
        result["defaults_frames_per_s"] = fps(win, 10.0)
        assert_read_only(win)

        # B: the five live DIDs
        assert node.trigger_deactivate().name == "SUCCESS"
        assert node.trigger_cleanup().name == "SUCCESS"
        node.set_parameters([Parameter("data_dids", value=LIVE_DIDS)])
        assert node.trigger_configure().name == "SUCCESS"
        assert node.trigger_activate().name == "SUCCESS"
        st = listener.wait(ECU_STATUS, lambda s: "did.Axis0MotorTemperature" in kv(s), 5)
        v = kv(st)
        assert v["did.Axis0MotorTemperature.unit"] == "degC"
        assert v["did.Axis0Position.unit"] == "deg"
        time.sleep(1.0)
        t0 = time.monotonic()
        time.sleep(10.0)
        win = bus.window(t0, t0 + 10.0)
        result["five_dids_frames_per_s"] = fps(win, 10.0)
        assert_read_only(win)
        assert client.wait_for_service(timeout_sec=5.0)
        fut = client.call_async(ReadDid.Request(ecu="", did="Axis0MotorTemperature"))
        end = time.monotonic() + 5
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        r = fut.result()
        assert r.success and r.raw_hex and r.values[0].key == "did.Axis0MotorTemperature", r.message
        fut = client.call_async(ReadDid.Request(ecu="", did="0x1234"))
        while not fut.done():
            time.sleep(0.05)
        assert not fut.result().success

        # C: the simulated fault sets at 56 s after boot
        wait_s = max(5.0, 56.0 - (time.monotonic() - t_boot) + 10.0)
        st = listener.wait(DTC_STATUS, lambda s: s.level == DiagnosticStatus.ERROR, wait_s)
        v = kv(st)
        assert v["state"] == "failing" and v["status.testFailed"] == "true"
        st = listener.wait(ECU_STATUS, lambda s: s.level == DiagnosticStatus.ERROR, 3)
        assert st.message == "1 DTC: 1 failing"
        result["fault_seen_s_after_boot"] = round(time.monotonic() - t_boot, 1)

        # D: heal (harness while the bridge is inactive), keep the session alive
        assert node.trigger_deactivate().name == "SUCCESS"
        assert node._state_machine.current_state[0] == LcState.PRIMARY_STATE_INACTIVE  # noqa: SLF001
        harness_heal(IFACE)
        keep = KeepAlive(IFACE)
        assert node.trigger_activate().name == "SUCCESS"
        t_act = time.monotonic()
        st = listener.wait(ECU_STATUS, lambda s: s.level == DiagnosticStatus.OK, 5, since=t_act)
        assert st.message == "no DTC"
        st = listener.wait(DTC_STATUS, lambda s: kv(s)["state"] == "not_present", 5, since=t_act - 0.1)
        assert st.level == DiagnosticStatus.OK

        # E: the bridge's own polling restarts the ECU's S3 timer (any request
        # does), so it would hold the harness's extended session open. Stop
        # the keep-alive AND the bridge for longer than S3 (5 s in the
        # description); the session ends, DTC setting is on again, and the
        # bridge sees the DTC come back.
        keep.stop()
        keep = None
        assert node.trigger_deactivate().name == "SUCCESS"
        time.sleep(6.5)
        assert node.trigger_activate().name == "SUCCESS"
        listener.wait(DTC_STATUS, lambda s: s.level == DiagnosticStatus.ERROR, 5)

        assert node.trigger_deactivate().name == "SUCCESS"
        assert node.trigger_cleanup().name == "SUCCESS"
    finally:
        if keep is not None:
            keep.stop()
        bus.close()
        ecu.kill()
        ecu.wait()
        ex.shutdown()
        node.destroy_node()
        lnode.destroy_node()
        rclpy.shutdown()
    print("BUS LOAD", json.dumps(result))
    out = os.environ.get("EDS_BUS_LOAD_OUT")
    if out:
        Path(out).write_text(json.dumps(result, indent=1))
