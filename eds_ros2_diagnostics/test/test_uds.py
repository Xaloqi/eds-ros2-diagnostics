# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
import pytest

from eds_ros2_diagnostics.uds import NegativeResponse, NoResponse, UdsClient, split_did_response


class _Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class _Scripted:
    """recv() returns scripted (delay, bytes) items; delay advances the clock."""

    def __init__(self, clock, items):
        self.clock, self.items, self.sent = clock, list(items), []

    def send(self, p):
        self.sent.append(bytes(p))

    def recv(self, timeout):
        if not self.items:
            self.clock.t += timeout
            return None
        delay, data = self.items[0]
        if delay > timeout:
            self.clock.t += timeout
            self.items[0] = (delay - timeout, data)
            return None
        self.items.pop(0)
        self.clock.t += delay
        return data

    def drain(self):
        return 0


def test_timeouts_from_description():
    c = UdsClient(None, 25, 5000, 50)
    assert c.p2_s == pytest.approx(0.075) and c.p2_star_s == pytest.approx(5.05)


def test_response_pending_extends_to_p2_star():
    clk = _Clock()
    tr = _Scripted(clk, [(0.01, bytes.fromhex("7F1978")), (3.0, bytes.fromhex("5902FF"))])
    assert UdsClient(tr, 25, 5000, 50, clock=clk).read_dtc_by_status_mask(0xAF) == bytes.fromhex("5902FF")


def test_timeout_after_p2():
    clk = _Clock()
    tr = _Scripted(clk, [(0.2, bytes.fromhex("5902FF"))])
    with pytest.raises(NoResponse):
        UdsClient(tr, 25, 5000, 50, clock=clk).read_dtc_by_status_mask(0xAF)


def test_stale_answers_dropped():
    clk = _Clock()
    tr = _Scripted(clk, [(0.001, bytes.fromhex("62A00347")), (0.001, bytes.fromhex("5902FF"))])
    c = UdsClient(tr, 25, 5000, 50, clock=clk)
    assert c.read_dtc_by_status_mask(0xAF) == bytes.fromhex("5902FF")
    assert c.stale_dropped == 1
    tr = _Scripted(clk, [(0.001, bytes.fromhex("62A00009")), (0.001, bytes.fromhex("62A00347"))])
    assert UdsClient(tr, 25, 5000, 50, clock=clk).read_dids([0xA003]) == bytes.fromhex("A00347")


def test_negative_response():
    clk = _Clock()
    tr = _Scripted(clk, [(0.001, bytes.fromhex("7F2231"))])
    with pytest.raises(NegativeResponse) as e:
        UdsClient(tr, 25, 5000, clock=clk).read_dids([0xA010])
    assert e.value.nrc == 0x31 and "requestOutOfRange" in str(e.value)


def test_split_did_response():
    body = bytes.fromhex("A000FFFF0B3EA001012CA002FFAB")
    assert split_did_response(body, [0xA000, 0xA001, 0xA002], [4, 2, 2]) == [
        bytes.fromhex("FFFF0B3E"), bytes.fromhex("012C"), bytes.fromhex("FFAB")]
    with pytest.raises(ValueError):
        split_did_response(body, [0xA000, 0xA002], [4, 2])
    with pytest.raises(ValueError):
        split_did_response(body + b"\x00", [0xA000, 0xA001, 0xA002], [4, 2, 2])


def test_read_active_session():
    clock = _Clock()
    tr = _Scripted(clock, [(0.001, bytes.fromhex("62F18603"))])
    c = UdsClient(tr, 25, 5000, clock=clock)
    assert c.read_active_session() == 0x03
    assert tr.sent == [bytes.fromhex("22F186")]


def test_read_active_session_wrong_length():
    clock = _Clock()
    tr = _Scripted(clock, [(0.001, bytes.fromhex("62F1860102"))])
    c = UdsClient(tr, 25, 5000, clock=clock)
    with pytest.raises(Exception, match="expected 1 data byte"):
        c.read_active_session()
