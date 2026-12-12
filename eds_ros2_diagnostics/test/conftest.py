# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Shared helpers. The unit tests import only the ROS-free modules, so they
also run with plain pytest outside a ROS workspace."""
import json
import sys
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PKG))

FIXTURES = Path(__file__).resolve().parent / "fixtures"
ROBOT_DESC = PKG / "config" / "robot_joint_controller_ecu.eds_description.json"
BMS_DESC = FIXTURES / "bms_ecu.eds_description.json"


class ReplayTransport:
    """Answers each request with a recorded response. Records what was sent."""

    def __init__(self, table=None):
        self.table = dict(table or {})
        self.sent = []
        self._pending = []
        self.silent = False

    def send(self, payload):
        from eds_ros2_diagnostics.allowlist import check_request
        check_request(payload)          # same guard as IsotpTransport.send
        req = bytes(payload).hex().upper()
        self.sent.append(req)
        if self.silent:
            return
        resp = self.table.get(req)
        if resp is None:
            raise AssertionError(f"no recorded response for {req}")
        for r in (resp if isinstance(resp, list) else [resp]):
            self._pending.append(bytes.fromhex(r))

    def recv(self, timeout_s):
        return self._pending.pop(0) if self._pending else None

    def drain(self):
        n = len(self._pending)
        self._pending.clear()
        return n


def recorded(ecu, phase):
    data = json.loads((FIXTURES / "recorded_frames.json").read_text())
    return {f["request"]: f["response"] for f in data[ecu] if f["phase"] in ("boot", phase)
            or f["phase"] == phase}


def recorded_phase(ecu, phase):
    data = json.loads((FIXTURES / "recorded_frames.json").read_text())
    return {f["request"]: f["response"] for f in data[ecu] if f["phase"] == phase}


@pytest.fixture
def robot():
    from eds_ros2_diagnostics.description import load
    return load(str(ROBOT_DESC))


@pytest.fixture
def bms():
    from eds_ros2_diagnostics.description import load
    return load(str(BMS_DESC))
