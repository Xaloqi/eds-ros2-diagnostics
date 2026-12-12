# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
import socket
import struct

import pytest

from eds_ros2_diagnostics.isotp import (CAN_EFF_FLAG, CAN_ISOTP_LL_OPTS, CAN_ISOTP_OPTS,
                                        SOL_CAN_ISOTP, IsotpTransport, isotp_options, ll_options)
from test_allowlist import _RecordingSocket


def test_option_structs():
    assert len(isotp_options(True, 0xCC)) == 12
    flags, _txt, _ext, txpad, _rxpad, _rxext = struct.unpack("=IIBBBB", isotp_options(True, 0xCC))
    assert flags == 0x004 and txpad == 0xCC
    assert struct.unpack("=IIBBBB", isotp_options(False, 0))[0] == 0
    assert ll_options(True, 64, True) == bytes([72, 64, 1])
    assert ll_options(False, 8, False) == bytes([16, 8, 0])
    with pytest.raises(ValueError):
        ll_options(True, 13, False)


def test_open_classic_binds_rx_then_tx():
    sock = _RecordingSocket()
    t = IsotpTransport("can0", 0x7E0, 0x7E8, socket_factory=lambda *a: sock)
    t.open()
    assert sock.bound == ("can0", 0x7E8, 0x7E0)
    assert sock.opts == [(SOL_CAN_ISOTP, CAN_ISOTP_OPTS, isotp_options(True, 0xCC))]
    t.send(b"\x22\xa0\x00")
    assert sock.sent == [b"\x22\xa0\x00"]


def test_open_fd_extended():
    sock = _RecordingSocket()
    t = IsotpTransport("can1", 0x18DA10F1, 0x18DAF110, tx_extended=True, rx_extended=True,
                       fd=True, fd_tx_dl=64, fd_brs=True, socket_factory=lambda *a: sock)
    t.open()
    assert sock.bound == ("can1", 0x18DAF110 | CAN_EFF_FLAG, 0x18DA10F1 | CAN_EFF_FLAG)
    assert (SOL_CAN_ISOTP, CAN_ISOTP_LL_OPTS, bytes([72, 64, 1])) in sock.opts


def test_sol_can_isotp_value():
    # linux/can.h: SOL_CAN_BASE 100; CAN_ISOTP 6
    assert SOL_CAN_ISOTP == 106 and socket.CAN_ISOTP == 6
