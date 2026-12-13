# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Integration: one node, three EDS joint controllers on one virtual CAN interface.

The ECUs are EDS examples/robot_arm_three_joints (robot_joint_controller_ecu built
with -DROBOT_JOINT_CONFIG_DIR=joint1..3), the node is configured as
launch/robot_arm_three_joints.launch.py configures it, and the faults are set
and healed from the host with the ECUs' -joint_fault_file option (EDS#755,
native_sim only). The TEST HARNESS writes those files; the bridge sends nothing
but allowlisted reads.

Skipped unless both are set:
    EDS_JOINT_EXES  the three zephyr.exe paths, joint 1 to 3, separated by ':'
    EDS_CAN_IFACE   the vcan interface the ECUs use (zcan0)

Sequence (about 20 s):
  A  three ECU statuses eds/RobotArmJoint1..3: OK, no DTC, the launch file's DIDs
  B  fault on joint 2 only: its DTC 0xA00101 ERROR with the snapshot (motor
     temperature 100 degC) and occurrence counter 1; joints 1 and 3 stay OK
  C  joint 2 healed: testFailed clears, the DTC stays confirmed (WARN), the
     snapshot is the one from the failure
  D  joint 2 fails again: ERROR, occurrence counter 2
  Every request on the three request IDs is on the allowlist.
"""

from __future__ import annotations

import ast
import os
import socket
import struct
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import pytest

EXES = [p for p in os.environ.get("EDS_JOINT_EXES", "").split(":") if p]
IFACE = os.environ.get("EDS_CAN_IFACE", "")

pytestmark = pytest.mark.skipif(
    not (len(EXES) == 3 and IFACE and all(Path(p).exists() for p in EXES)),
    reason="set EDS_JOINT_EXES (three paths) and EDS_CAN_IFACE to run the three-joint test")

rclpy = pytest.importorskip("rclpy")

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from eds_ros2_diagnostics.allowlist import is_allowed  # noqa: E402
from eds_ros2_diagnostics.node import EdsDiagnosticsNode  # noqa: E402

PKG = Path(__file__).resolve().parent.parent
REQ_IDS = (0x7E1, 0x7E2, 0x7E3)
CAN_FRAME = struct.Struct("=IB3x8s")
OK, WARN, ERROR = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR


def launch_config():
    """JOINT_DESCRIPTIONS and DATA_DIDS of the launch file, so the test runs what it ships."""
    tree = ast.parse((PKG / "launch" / "robot_arm_three_joints.launch.py").read_text())
    c = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
         if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)}
    return [str(PKG / "config" / n) for n in c["JOINT_DESCRIPTIONS"]], c["DATA_DIDS"]


class Requests:
    """Every single-frame or first-frame request on the three request IDs."""

    def __init__(self, iface):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((iface,))
        self.sock.settimeout(0.2)
        self.seen = []                # (complete, payload)
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                can_id, dlc, data = CAN_FRAME.unpack(self.sock.recv(16))
            except socket.timeout:
                continue
            if can_id not in REQ_IDS or not dlc:
                continue
            if data[0] >> 4 == 0:
                self.seen.append((True, bytes(data[1:1 + (data[0] & 0x0F)])))
            elif data[0] >> 4 == 1:
                self.seen.append((False, bytes(data[2:8])))

    def close(self):
        self._stop.set()
        self._t.join()
        self.sock.close()


class Listener:
    def __init__(self, node):
        self.latest = {}
        self.lock = threading.Lock()
        node.create_subscription(DiagnosticArray, "/diagnostics", self._cb, 50)

    def _cb(self, msg):
        with self.lock:
            for st in msg.status:
                self.latest[st.name] = (time.monotonic(), st)

    def wait(self, name, pred, timeout):
        since, end = time.monotonic(), time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                item = self.latest.get(name)
            if item and item[0] >= since and pred(item[1]):
                return item[1]
            time.sleep(0.05)
        with self.lock:
            last = self.latest.get(name)
        raise AssertionError(f"{name}: not met in {timeout} s; last: "
                             f"{None if last is None else (last[1].level, last[1].message)}")


def kv(st):
    return {v.key: v.value for v in st.values}


def test_three_joints_fault_and_heal_on_one():
    descriptions, data_dids = launch_config()
    tmp = Path(tempfile.mkdtemp(prefix="eds-joints-"))
    ctl, ecus = {}, []
    for n, exe in enumerate(EXES, start=1):
        d = tmp / f"joint{n}"
        d.mkdir()
        ctl[n] = d / "fault"
        ctl[n].write_text("off\n")
        ecus.append(subprocess.Popen([exe, f"-joint_fault_file={ctl[n]}"], cwd=d,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    rclpy.init()
    node = EdsDiagnosticsNode(parameter_overrides=[
        Parameter("descriptions", value=descriptions),
        Parameter("interface", value=IFACE),
        Parameter("data_dids", value=data_dids),
    ])
    lnode = rclpy.create_node("eds_test_listener")
    listener = Listener(lnode)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    ex.add_node(lnode)
    threading.Thread(target=ex.spin, daemon=True).start()
    reqs = Requests(IFACE)
    dtc2 = "eds/RobotArmJoint2/dtc/0xA00101"
    try:
        time.sleep(1.0)
        assert node.trigger_configure().name == "SUCCESS"
        assert node.trigger_activate().name == "SUCCESS"

        # A
        for n in (1, 2, 3):
            st = listener.wait(f"eds/RobotArmJoint{n}", lambda s: s.level == OK, 5)
            v = kv(st)
            assert st.message == "no DTC" and v["comm"] == "ok", (n, st.message)
            assert v["did.Axis0MotorTemperature"] == "30" and v["did.Axis0MotorTemperature.unit"] == "degC"
            assert v["transport"].endswith(f"0x7E{n}/0x7E{8 + n:X}"), v["transport"]

        # B
        ctl[2].write_text("on\n")
        st = listener.wait(dtc2, lambda s: s.level == ERROR, 5)
        v = kv(st)
        assert v["status"] == "0x2B" and v["state"] == "failing"
        assert v["snapshot.0x01.Axis0MotorTemperature"] == "100"
        assert "snapshot.0x01.Axis0Position" in v
        assert v["extended.0x01.occurrence_counter"] == "1"
        listener.wait("eds/RobotArmJoint2", lambda s: s.level == ERROR, 3)
        for n in (1, 3):
            st = listener.wait(f"eds/RobotArmJoint{n}", lambda s: s.level == OK, 3)
            assert st.message == "no DTC"

        # C
        ctl[2].write_text("off\n")
        st = listener.wait(dtc2, lambda s: s.level == WARN, 5)
        v = kv(st)
        assert v["status.testFailed"] == "false" and v["status.confirmedDTC"] == "true", v["status"]
        assert v["snapshot.0x01.Axis0MotorTemperature"] == "100"
        listener.wait("eds/RobotArmJoint2", lambda s: s.level == WARN, 3)

        # D
        ctl[2].write_text("on\n")
        st = listener.wait(dtc2, lambda s: s.level == ERROR, 5)
        assert kv(st)["extended.0x01.occurrence_counter"] == "2"

        assert node.trigger_deactivate().name == "SUCCESS"
        assert node.trigger_cleanup().name == "SUCCESS"
        assert reqs.seen, "no request seen"
        for complete, payload in reqs.seen:
            assert payload[0] in (0x19, 0x22, 0x3E), payload.hex()
            if complete:
                assert is_allowed(payload), payload.hex()
    finally:
        reqs.close()
        for e in ecus:
            e.kill()
            e.wait()
        ex.shutdown()
        node.destroy_node()
        lnode.destroy_node()
        rclpy.shutdown()
