# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""DTC status byte, state, level mapping and 0x19 response parsing (ISO 14229-1)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

#: ISO 14229-1 DTC status bits, bit 0 first. The names are KEYS.md keys.
STATUS_BITS = (
    "testFailed",
    "testFailedThisOperationCycle",
    "pendingDTC",
    "confirmedDTC",
    "testNotCompletedSinceLastClear",
    "testFailedSinceLastClear",
    "testNotCompletedThisOperationCycle",
    "warningIndicatorRequested",
)

TEST_FAILED = 0x01
PENDING = 0x04
CONFIRMED = 0x08
NOT_COMPLETED_SINCE_CLEAR = 0x10
FAILED_SINCE_CLEAR = 0x20
NOT_COMPLETED_THIS_CYCLE = 0x40
WARNING_INDICATOR = 0x80

#: Default 0x19 0x02 mask: every bit except the two "test not completed" bits.
#: A DTC that only has those bits (e.g. 0x50 after a clear) is not listed.
DEFAULT_STATUS_MASK = 0xAF

# diagnostic_msgs/DiagnosticStatus levels.
OK, WARN, ERROR, STALE = 0, 1, 2, 3
LEVEL_NAMES = {"OK": OK, "WARN": WARN, "ERROR": ERROR, "STALE": STALE}


def level_from_name(name: str) -> int:
    try:
        return LEVEL_NAMES[name.strip().upper()]
    except KeyError:
        raise ValueError(f"unknown level {name!r} (OK, WARN, ERROR or STALE)") from None


@dataclass(frozen=True)
class LevelMap:
    """Status byte -> level. Defaults per the scoping note:
    testFailed -> ERROR; confirmed or pending without testFailed -> WARN; else OK."""
    test_failed: int = ERROR
    pending_or_confirmed: int = WARN
    other: int = OK

    def level(self, status: int) -> int:
        if status & TEST_FAILED:
            return self.test_failed
        if status & (PENDING | CONFIRMED):
            return self.pending_or_confirmed
        return self.other


def state(status: int) -> str:
    """One word for the lifecycle position (KEYS.md `state`)."""
    if status & TEST_FAILED:
        return "failing"
    if status & PENDING:
        return "pending"
    if status & CONFIRMED:
        return "confirmed"
    if status & FAILED_SINCE_CLEAR:
        return "healed"
    if status & (NOT_COMPLETED_SINCE_CLEAR | NOT_COMPLETED_THIS_CYCLE):
        return "not_tested"
    return "passed"


def status_bits(status: int) -> List[Tuple[str, bool]]:
    return [(name, bool(status >> i & 1)) for i, name in enumerate(STATUS_BITS)]


def parse_dtc_list(resp: bytes) -> Tuple[int, List[Tuple[int, int]]]:
    """59 02/0A <availability mask> (<DTC 3> <status>)* -> (mask, [(code, status)])."""
    if len(resp) < 3 or (len(resp) - 3) % 4 != 0:
        raise ValueError(f"malformed DTC list ({len(resp)} bytes)")
    body = resp[3:]
    items = [(int.from_bytes(body[i:i + 3], "big"), body[i + 3]) for i in range(0, len(body), 4)]
    return resp[2], items


@dataclass
class Snapshot:
    record: int
    items: List[Tuple[int, bytes]]


def parse_snapshots(resp: bytes, did_lengths: Dict[int, int]) -> Tuple[int, List[Snapshot]]:
    """59 04 <DTC 3> <status> (<record> <count> (<DID 2> <data>)*)* -> (status, records).

    The lengths of the DIDs come from the description. Raises ValueError when
    a DID is unknown or the bytes do not add up."""
    if len(resp) < 6:
        raise ValueError("short 0x59 0x04 response")
    status = resp[5]
    pos = 6
    out: List[Snapshot] = []
    while pos < len(resp):
        if pos + 2 > len(resp):
            raise ValueError("truncated snapshot header")
        record, count = resp[pos], resp[pos + 1]
        pos += 2
        items = []
        for _ in range(count):
            did = int.from_bytes(resp[pos:pos + 2], "big")
            if did not in did_lengths:
                raise ValueError(f"snapshot DID 0x{did:04X} is not in the description")
            n = did_lengths[did]
            data = resp[pos + 2:pos + 2 + n]
            if len(data) != n:
                raise ValueError(f"snapshot DID 0x{did:04X} truncated")
            items.append((did, data))
            pos += 2 + n
        out.append(Snapshot(record, items))
    return status, out


def parse_extended(resp: bytes, records: Dict[int, Dict[str, Any]]) -> Tuple[int, List[Tuple[int, bytes]]]:
    """59 06 <DTC 3> <status> (<record> <data>)* -> (status, [(record, data)]).

    records: record number -> the description's extended_data entry (for its length)."""
    if len(resp) < 6:
        raise ValueError("short 0x59 0x06 response")
    status = resp[5]
    pos = 6
    out: List[Tuple[int, bytes]] = []
    while pos < len(resp):
        rec = resp[pos]
        if rec not in records:
            raise ValueError(f"extended data record 0x{rec:02X} is not in the description")
        n = int(records[rec]["length"])
        data = resp[pos + 1:pos + 1 + n]
        if len(data) != n:
            raise ValueError(f"extended data record 0x{rec:02X} truncated")
        out.append((rec, data))
        pos += 1 + n
    return status, out


def describe(dtcs: Dict[int, Dict[str, Any]], code: int) -> Optional[Dict[str, Any]]:
    return dtcs.get(code)
