# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""A read-only UDS client (ISO 14229-1) on top of a transport.

The client never changes the diagnostic session, so it stays in the default
session and needs no 3E 80 keep-alive. Timeouts come from the description:
P2client = P2server_max + margin before the first answer, P2*client =
P2*server_max + margin after each 0x78 (response pending).
"""

from __future__ import annotations

import time
from typing import Callable, List, Optional, Protocol, Sequence

from .allowlist import check_request

NRC_RESPONSE_PENDING = 0x78
NRC_BUSY_REPEAT_REQUEST = 0x21
NRC_REQUEST_OUT_OF_RANGE = 0x31

#: ActiveDiagnosticSession: served by the EDS stack in every session, no
#: SecurityAccess (core/uds_services/service_0x22.c, core/uds_core_dids.c).
DID_ACTIVE_SESSION = 0xF186

NRC_NAMES = {
    0x10: "generalReject",
    0x11: "serviceNotSupported",
    0x12: "subFunctionNotSupported",
    0x13: "incorrectMessageLengthOrInvalidFormat",
    0x14: "responseTooLong",
    0x21: "busyRepeatRequest",
    0x22: "conditionsNotCorrect",
    0x31: "requestOutOfRange",
    0x33: "securityAccessDenied",
    0x78: "requestCorrectlyReceivedResponsePending",
    0x7E: "subFunctionNotSupportedInActiveSession",
    0x7F: "serviceNotSupportedInActiveSession",
}


class Transport(Protocol):
    def send(self, payload: bytes) -> None: ...
    def recv(self, timeout_s: float) -> Optional[bytes]: ...
    def drain(self) -> int: ...


class UdsError(Exception):
    pass


class NoResponse(UdsError):
    def __init__(self, request: bytes) -> None:
        super().__init__(f"no response to {request.hex().upper()}")
        self.request = request


class NegativeResponse(UdsError):
    def __init__(self, sid: int, nrc: int) -> None:
        name = NRC_NAMES.get(nrc, "unknown")
        super().__init__(f"negative response 0x{nrc:02X} ({name}) to service 0x{sid:02X}")
        self.sid = sid
        self.nrc = nrc


class UdsClient:
    def __init__(
        self,
        transport: Transport,
        p2_ms: int,
        p2_star_ms: int,
        margin_ms: int = 50,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._t = transport
        self.p2_s = (p2_ms + margin_ms) / 1000.0
        self.p2_star_s = (p2_star_ms + margin_ms) / 1000.0
        self._clock = clock
        self.requests_sent = 0
        self.stale_dropped = 0

    def request(self, req: bytes, match: Optional[Callable[[bytes], bool]] = None) -> bytes:
        """Send req, return the positive response. Raises NoResponse or
        NegativeResponse. Answers that do not belong to req are dropped."""
        req = bytes(req)
        check_request(req)
        self.stale_dropped += self._t.drain()
        self._t.send(req)
        self.requests_sent += 1
        deadline = self._clock() + self.p2_s
        while True:
            remaining = deadline - self._clock()
            if remaining <= 0:
                raise NoResponse(req)
            resp = self._t.recv(remaining)
            if resp is None:
                raise NoResponse(req)
            if len(resp) >= 3 and resp[0] == 0x7F and resp[1] == req[0]:
                if resp[2] == NRC_RESPONSE_PENDING:
                    deadline = self._clock() + self.p2_star_s
                    continue
                raise NegativeResponse(req[0], resp[2])
            if resp and resp[0] == (req[0] + 0x40) and (match is None or match(resp)):
                return resp
            self.stale_dropped += 1

    # -- the allowed services -------------------------------------------------

    def tester_present(self) -> None:
        """3E 00 (with a response): proves the ECU answers."""
        self.request(b"\x3e\x00", lambda r: len(r) >= 2 and r[1] == 0x00)

    def read_dids(self, dids: Sequence[int]) -> bytes:
        """22 <DID>...; returns the response without the 0x62."""
        if not dids:
            raise ValueError("no DID")
        req = bytes([0x22]) + b"".join(d.to_bytes(2, "big") for d in dids)
        first = dids[0].to_bytes(2, "big")
        return self.request(req, lambda r: r[1:3] == first)[1:]

    def read_active_session(self) -> int:
        """22 F1 86: the session type as 10 numbers it (01 default, 02
        programming, 03 extended, 04 safety system). Readable in any session."""
        body = self.read_dids([DID_ACTIVE_SESSION])
        if len(body) != 3:
            raise UdsError(f"22 F1 86: expected 1 data byte, got {max(0, len(body) - 2)}")
        return body[2]

    def read_dtc_by_status_mask(self, mask: int) -> bytes:
        return self.request(bytes([0x19, 0x02, mask & 0xFF]),
                            lambda r: len(r) >= 3 and r[1] == 0x02)

    def read_supported_dtcs(self) -> bytes:
        return self.request(b"\x19\x0a", lambda r: len(r) >= 3 and r[1] == 0x0A)

    def read_snapshots(self, dtc: int, record: int = 0xFF) -> bytes:
        code = dtc.to_bytes(3, "big")
        return self.request(bytes([0x19, 0x04]) + code + bytes([record]),
                            lambda r: len(r) >= 6 and r[1] == 0x04 and r[2:5] == code)

    def read_extended_data(self, dtc: int, record: int = 0xFF) -> bytes:
        code = dtc.to_bytes(3, "big")
        return self.request(bytes([0x19, 0x06]) + code + bytes([record]),
                            lambda r: len(r) >= 6 and r[1] == 0x06 and r[2:5] == code)


def split_did_response(body: bytes, dids: Sequence[int], lengths: Sequence[int]) -> List[bytes]:
    """Split the body of a multi-DID 0x62 (without the SID) into each DID's data,
    using the description's lengths. Raises ValueError on a mismatch."""
    out: List[bytes] = []
    pos = 0
    for did, length in zip(dids, lengths):
        if body[pos:pos + 2] != did.to_bytes(2, "big"):
            raise ValueError(f"expected DID 0x{did:04X} at byte {pos}")
        data = body[pos + 2:pos + 2 + length]
        if len(data) != length:
            raise ValueError(f"DID 0x{did:04X}: {len(data)} bytes, description says {length}")
        out.append(data)
        pos += 2 + length
    if pos != len(body):
        raise ValueError(f"{len(body) - pos} bytes left over")
    return out
