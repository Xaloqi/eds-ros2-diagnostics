# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Kernel ISO-TP transport (ISO 15765-2) through the Python standard library.

Uses socket.CAN_ISOTP (Python >= 3.7) and the Linux can-isotp module (in the
mainline kernel since 5.10). Segmentation, flow control and reassembly are
done by the kernel; this module only opens the socket, sets its options and
moves whole UDS messages.

send() is the only code in the package that writes to the bus, and it calls
allowlist.check_request() before every write.
"""

from __future__ import annotations

import errno
import socket
import struct
from typing import Callable, Optional

from .allowlist import check_request

# linux/can.h, linux/can/isotp.h. Python exposes CAN_ISOTP but not these.
SOL_CAN_BASE = 100
SOL_CAN_ISOTP = SOL_CAN_BASE + 6          # SOL_CAN_BASE + CAN_ISOTP
CAN_ISOTP_OPTS = 1
CAN_ISOTP_LL_OPTS = 5
CAN_ISOTP_TX_PADDING = 0x004
CAN_EFF_FLAG = 0x80000000
CAN_MTU = 16
CANFD_MTU = 72
CANFD_BRS = 0x01

SocketFactory = Callable[[int, int, int], "socket.socket"]


def isotp_options(tx_padding: bool, pad_byte: int) -> bytes:
    """struct can_isotp_options: u32 flags, u32 frame_txtime, u8 ext_address,
    u8 txpad_content, u8 rxpad_content, u8 rx_ext_address."""
    flags = CAN_ISOTP_TX_PADDING if tx_padding else 0
    return struct.pack("=IIBBBB", flags, 0, 0, pad_byte & 0xFF, 0, 0)


def ll_options(fd: bool, tx_dl: int, brs: bool) -> bytes:
    """struct can_isotp_ll_options: u8 mtu, u8 tx_dl, u8 tx_flags."""
    if not fd:
        return struct.pack("=BBB", CAN_MTU, 8, 0)
    if tx_dl not in (8, 12, 16, 20, 24, 32, 48, 64):
        raise ValueError(f"invalid CAN FD tx_dl {tx_dl}")
    return struct.pack("=BBB", CANFD_MTU, tx_dl, CANFD_BRS if brs else 0)


class IsotpTransport:
    """One ISO-TP socket for one ECU's physical request/response pair."""

    def __init__(
        self,
        interface: str,
        tx_id: int,
        rx_id: int,
        *,
        tx_extended: bool = False,
        rx_extended: bool = False,
        tx_padding: bool = True,
        pad_byte: int = 0xCC,
        fd: bool = False,
        fd_tx_dl: int = 8,
        fd_brs: bool = False,
        socket_factory: Optional[SocketFactory] = None,
    ) -> None:
        self.interface = interface
        self.tx_id = tx_id | (CAN_EFF_FLAG if tx_extended else 0)
        self.rx_id = rx_id | (CAN_EFF_FLAG if rx_extended else 0)
        self._tx_padding = tx_padding
        self._pad_byte = pad_byte
        self._fd = fd
        self._fd_tx_dl = fd_tx_dl
        self._fd_brs = fd_brs
        self._factory = socket_factory or socket.socket
        self._sock = None

    @property
    def is_open(self) -> bool:
        return self._sock is not None

    def open(self) -> None:
        if self._sock is not None:
            return
        sock = self._factory(socket.AF_CAN, socket.SOCK_DGRAM, socket.CAN_ISOTP)
        try:
            sock.setsockopt(SOL_CAN_ISOTP, CAN_ISOTP_OPTS,
                            isotp_options(self._tx_padding, self._pad_byte))
            if self._fd:
                sock.setsockopt(SOL_CAN_ISOTP, CAN_ISOTP_LL_OPTS,
                                ll_options(True, self._fd_tx_dl, self._fd_brs))
            # Python's address tuple for CAN_ISOTP is (interface, rx_id, tx_id).
            sock.bind((self.interface, self.rx_id, self.tx_id))
        except Exception:
            sock.close()
            raise
        self._sock = sock

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def send(self, payload: bytes) -> None:
        check_request(payload)
        if self._sock is None:
            raise OSError(errno.ENOTCONN, "ISO-TP socket not open")
        self._sock.settimeout(1.0)
        self._sock.send(bytes(payload))

    def recv(self, timeout_s: float) -> Optional[bytes]:
        """One whole message, or None when timeout_s passes first."""
        if self._sock is None:
            raise OSError(errno.ENOTCONN, "ISO-TP socket not open")
        self._sock.settimeout(max(timeout_s, 0.0005))
        try:
            return self._sock.recv(4095)
        except socket.timeout:
            return None

    def drain(self) -> int:
        """Drop late answers to earlier requests. Returns how many."""
        if self._sock is None:
            return 0
        dropped = 0
        self._sock.setblocking(False)
        try:
            while True:
                try:
                    self._sock.recv(4095)
                    dropped += 1
                except (BlockingIOError, socket.timeout):
                    break
                except OSError:
                    # e.g. a reception error reported by the kernel (ECOMM)
                    dropped += 1
                    if dropped > 64:
                        break
        finally:
            self._sock.setblocking(True)
        return dropped
