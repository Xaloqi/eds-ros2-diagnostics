# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""The read-only allowlist.

Every request the bridge puts on the bus passes check_request() first, in the
transport (the only code that writes to the socket) and again in the UDS
client. Nothing here is configurable: no parameter, description or service
call can add a service or sub-function.

Allowed (ISO 14229-1):

    0x22 ReadDataByIdentifier       22 <DID>{1..MAX_DIDS_PER_REQUEST}
    0x19 ReadDTCInformation         19 02 <mask>              reportDTCByStatusMask
                                    19 04 <DTC> <record>      reportDTCSnapshotRecordByDTCNumber
                                    19 06 <DTC> <record>      reportDTCExtDataRecordByDTCNumber
                                    19 0A                     reportSupportedDTC
    0x3E TesterPresent              3E 00 | 3E 80

Everything else is refused, including every service that writes, clears,
resets, controls I/O, runs routines, changes the session or unlocks security.
"""

from __future__ import annotations

SID_READ_DATA_BY_IDENTIFIER = 0x22
SID_READ_DTC_INFORMATION = 0x19
SID_TESTER_PRESENT = 0x3E

#: Sub-function of 0x19 -> exact request length in bytes.
READ_DTC_SUBFUNCTIONS = {
    0x02: 3,   # 19 02 <statusMask>
    0x04: 6,   # 19 04 <DTC 3> <snapshotRecordNumber>
    0x06: 6,   # 19 06 <DTC 3> <extDataRecordNumber>
    0x0A: 2,   # 19 0A
}

TESTER_PRESENT_REQUESTS = (b"\x3e\x00", b"\x3e\x80")

#: Upper bound on DIDs in one 0x22 request.
MAX_DIDS_PER_REQUEST = 32

ALLOWED_SIDS = frozenset(
    {SID_READ_DATA_BY_IDENTIFIER, SID_READ_DTC_INFORMATION, SID_TESTER_PRESENT}
)


class RequestNotAllowed(Exception):
    """Raised for any request outside the read-only allowlist."""


def check_request(request: bytes) -> None:
    """Raise RequestNotAllowed unless request is on the allowlist."""
    req = bytes(request)
    if not req:
        raise RequestNotAllowed("empty request")
    sid = req[0]
    if sid == SID_READ_DATA_BY_IDENTIFIER:
        n_did_bytes = len(req) - 1
        if n_did_bytes < 2 or n_did_bytes % 2 != 0:
            raise RequestNotAllowed(f"0x22 with a malformed DID list: {req.hex()}")
        if n_did_bytes // 2 > MAX_DIDS_PER_REQUEST:
            raise RequestNotAllowed(f"0x22 with more than {MAX_DIDS_PER_REQUEST} DIDs")
        return
    if sid == SID_READ_DTC_INFORMATION:
        if len(req) < 2 or req[1] not in READ_DTC_SUBFUNCTIONS:
            raise RequestNotAllowed(f"0x19 sub-function not allowed: {req.hex()}")
        if len(req) != READ_DTC_SUBFUNCTIONS[req[1]]:
            raise RequestNotAllowed(f"0x19 {req[1]:02X} with a wrong length: {req.hex()}")
        return
    if sid == SID_TESTER_PRESENT:
        if req not in TESTER_PRESENT_REQUESTS:
            raise RequestNotAllowed(f"0x3E other than 3E 00 / 3E 80: {req.hex()}")
        return
    raise RequestNotAllowed(f"service 0x{sid:02X} is not on the read-only allowlist")


def is_allowed(request: bytes) -> bool:
    try:
        check_request(request)
    except RequestNotAllowed:
        return False
    return True
