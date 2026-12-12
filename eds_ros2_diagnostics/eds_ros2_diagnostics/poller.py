# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Per-ECU polling and status building. No ROS imports, so it is unit-tested
on recorded frames without a ROS installation.

The key names written here are the contract documented in KEYS.md.
"""

from __future__ import annotations

import datetime as _dt
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from . import dtc as dtcmod
from .decode import decode, hex_bytes
from .description import DescriptionError, EcuDescription
from .uds import (NRC_BUSY_REPEAT_REQUEST, NRC_REQUEST_OUT_OF_RANGE, NegativeResponse, NoResponse, UdsClient, UdsError,
                  split_did_response)

KeyValues = List[Tuple[str, str]]

SESSION_DEFAULT = 0x01
SESSION_NAMES = {0x01: "default", 0x02: "programming", 0x03: "extended", 0x04: "safety system"}

#: How long the bridge stays silent after it finds the ECU in another tester's
#: session: S3server from the description plus this margin, so the ECU's S3
#: timer runs out between two probes. Without S3 in the description: the
#: fallback.
S3_MARGIN_S = 1.0
BACKOFF_FALLBACK_S = 6.0


def utc_now() -> str:
    t = _dt.datetime.now(_dt.timezone.utc)
    return t.strftime("%Y-%m-%dT%H:%M:%S.") + f"{t.microsecond // 1000:03d}Z"


#: comm when 22 F1 86 answers NRC 0x31: EDS serves 0xF186 itself only from v1.34.0 (#4).
COMM_F186_NOT_SERVED = "f186_not_served"
F186_NOT_SERVED_TEXT = "ECU does not serve 0xF186: EDS firmware older than v1.34.0"

@dataclass
class Report:
    """One diagnostic_msgs/DiagnosticStatus, without the ROS type."""
    level: int
    name: str
    message: str
    hardware_id: str
    values: KeyValues


@dataclass
class _DtcState:
    code: int
    status: int
    first_seen_utc: str
    last_change_utc: str
    records: KeyValues = field(default_factory=list)
    gone: bool = False          # left the 0x19 0x02 list; reported once more, then dropped


def _hx(value: int, width: int) -> str:
    return f"0x{value:0{width}X}"


class EcuPoller:
    def __init__(
        self,
        ecu: EcuDescription,
        client: UdsClient,
        *,
        interface: str,
        status_mask: int = dtcmod.DEFAULT_STATUS_MASK,
        data_dids: Sequence[int] = (),
        dids_per_request: int = 3,
        level_map: dtcmod.LevelMap = dtcmod.LevelMap(),
        prefix: str = "eds",
        clock_utc: Callable[[], str] = utc_now,
        clock_mono: Callable[[], float] = time.monotonic,
        log: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.ecu = ecu
        self.client = client
        self.lock = threading.Lock()   # the bridge owns the pair: one request at a time
        self._iface = interface
        self._mask = status_mask & 0xFF
        self._data_dids = list(data_dids)
        self._batch = max(1, dids_per_request)
        self._unbatched: set = set()
        self._levels = level_map
        self._prefix = prefix.strip("/")
        self._now = clock_utc
        self._mono = clock_mono
        # Another tester's session (see session_clear()).
        self.backoff_s = (ecu.s3_ms / 1000.0 + S3_MARGIN_S) if ecu.s3_ms > 0 else BACKOFF_FALLBACK_S
        self._state_lock = threading.RLock()
        self._paused = False
        self._pause_text = ""
        self._resume_at = 0.0
        self._session: Optional[int] = None
        self._log = log or (lambda _m: None)
        self._dtcs: Dict[int, _DtcState] = {}
        self._did_values: Dict[int, KeyValues] = {}
        self._did_errors: Dict[int, str] = {}
        self._did_read_utc = ""
        self._avail_mask: Optional[int] = None
        self._comm = "not_polled"
        self._comm_ok = False
        self._last_poll_utc = ""
        self._last_ok_utc = ""
        for did in self._data_dids:
            if not ecu.readable(did):
                raise DescriptionError(f"{ecu.name}: DID 0x{did:04X} is not readable")

    # -- names ----------------------------------------------------------------

    @property
    def hardware_id(self) -> str:
        return f"{self.ecu.name}@{self._iface}:{_hx(self.ecu.can.request_id, 3)}"

    @property
    def status_name(self) -> str:
        return f"{self._prefix}/{self.ecu.name}"

    def dtc_status_name(self, code: int) -> str:
        return f"{self._prefix}/{self.ecu.name}/dtc/{_hx(code, 6)}"

    # -- configure-time checks ------------------------------------------------

    def check_alive(self) -> None:
        """3E 00. Raises UdsError when the ECU does not answer."""
        with self.lock:
            self.client.tester_present()

    def check_supported_dtcs(self) -> List[str]:
        """19 0A, compared with the description. Returns warnings (never raises
        on a mismatch: the description may be newer or older than the firmware)."""
        with self.lock:
            resp = self.client.read_supported_dtcs()
        _mask, items = dtcmod.parse_dtc_list(resp)
        on_ecu = {code for code, _ in items}
        described = set(self.ecu.dtcs)
        out = []
        for code in sorted(on_ecu - described):
            out.append(f"{self.ecu.name}: ECU reports DTC {_hx(code, 6)}, not in the description")
        for code in sorted(described - on_ecu):
            out.append(f"{self.ecu.name}: description lists DTC {_hx(code, 6)}, ECU does not report it")
        return out

    # -- the other tester's session ------------------------------------------

    @staticmethod
    def _session_name(session: int) -> str:
        return SESSION_NAMES.get(session, f"session 0x{session:02X}")

    def session_clear(self) -> bool:
        """True when the ECU is in the default session and may be polled.

        22 F1 86 first, every cycle. Any request restarts the ECU's S3 timer
        (on CAN every request has the same source), so polling an ECU that
        another tester has put into a non-default session would keep that
        session alive for ever. In that case nothing but this probe is sent,
        and not again before backoff_s (longer than S3) has passed, so the
        session times out between two probes.
        """
        with self._state_lock:
            if self._paused and self._mono() < self._resume_at:
                return False
            try:
                with self.lock:
                    session = self.client.read_active_session()
            except NegativeResponse as exc:
                if exc.nrc == NRC_BUSY_REPEAT_REQUEST:      # a DoIP source that does not own the session
                    self._pause("ECU busy (NRC 0x21)", None)
                elif exc.nrc == NRC_REQUEST_OUT_OF_RANGE:
                    # Firmware older than EDS v1.34.0 has no 0xF186. Polling without the
                    # check would bring back the session hold of #3, so nothing is polled.
                    self._unpause()
                    if self._comm != COMM_F186_NOT_SERVED:
                        self._log(f"{self.ecu.name}: {F186_NOT_SERVED_TEXT}; not polling")
                    self._session = None
                    self._set_comm(False, COMM_F186_NOT_SERVED)
                else:
                    self._unpause()
                    self._session = None
                    self._set_comm(False, f"negative_response 0x{exc.nrc:02X}")
                return False
            except NoResponse:
                self._unpause()
                self._session = None
                self._set_comm(False, "no_response")
                return False
            except (UdsError, ValueError, OSError) as exc:
                self._unpause()
                self._session = None
                self._set_comm(False, f"error {exc}")
                return False
            self._session = session
            if session == SESSION_DEFAULT:
                self._unpause()
                return True
            self._pause(f"ECU in {self._session_name(session)} session", session)
            return False

    def _pause(self, what: str, session: Optional[int]) -> None:
        if not self._paused:
            self._log(f"{self.ecu.name}: {what}: another tester is active, polling paused")
        self._paused = True
        self._pause_text = f"{what}: another tester is active, polling paused"
        self._resume_at = self._mono() + self.backoff_s
        self._comm = "paused_other_tester"
        self._comm_ok = False
        self._session = session

    def _unpause(self) -> None:
        if self._paused:
            self._log(f"{self.ecu.name}: back in the default session, polling resumed")
        self._paused = False

    # -- polling --------------------------------------------------------------

    def poll(self, dtcs: bool = True, dids: bool = True) -> None:
        """One cycle: the session check, then the data DIDs and the fault
        memory when the ECU is in the default session. The only entry the
        node uses; poll_dids() and poll_dtcs() assume the check passed."""
        if not (dtcs or dids):
            return
        if not self.session_clear():
            return
        if dids:
            self.poll_dids()
        if dtcs:
            self.poll_dtcs()

    def _set_comm(self, ok: bool, text: str) -> None:
        self._comm_ok = ok
        self._comm = text
        if ok:
            self._last_ok_utc = self._last_poll_utc

    def poll_dtcs(self) -> None:
        """19 02 <mask>; snapshot and extended data for each DTC whose status changed."""
        self._last_poll_utc = self._now()
        try:
            with self.lock:
                resp = self.client.read_dtc_by_status_mask(self._mask)
            avail, items = dtcmod.parse_dtc_list(resp)
        except NoResponse:
            self._set_comm(False, "no_response")
            return
        except NegativeResponse as exc:
            self._set_comm(False, f"negative_response 0x{exc.nrc:02X}")
            return
        except (UdsError, ValueError, OSError) as exc:
            self._set_comm(False, f"error {exc}")
            return
        self._set_comm(True, "ok")
        self._avail_mask = avail
        now = self._last_poll_utc

        # Drop DTCs already reported as gone; mark the ones that left the list.
        for code in [c for c, s in self._dtcs.items() if s.gone]:
            del self._dtcs[code]
        listed = {}
        for code, status in items:
            if status & self._mask:
                listed[code] = status
        for code, st in self._dtcs.items():
            if code not in listed:
                st.gone = True
                st.last_change_utc = now
        for code, status in listed.items():
            st = self._dtcs.get(code)
            if st is None:
                st = _DtcState(code, status, now, now)
                self._dtcs[code] = st
                self._fetch_records(st)
            elif st.status != status:
                st.status = status
                st.last_change_utc = now
                self._fetch_records(st)

    def _fetch_records(self, st: _DtcState) -> None:
        """Snapshot (19 04) and extended data (19 06), only for the records the
        description says this DTC has. Called on a status change only."""
        desc = self.ecu.dtcs.get(st.code)
        st.records = []
        if not desc:
            return
        if desc.get("snapshots"):
            try:
                with self.lock:
                    resp = self.client.read_snapshots(st.code)
                lengths = {d: int(v["length"]) for d, v in self.ecu.dids.items()}
                _s, snaps = dtcmod.parse_snapshots(resp, lengths)
                for snap in snaps:
                    for did, data in snap.items:
                        base = f"snapshot.{_hx(snap.record, 2)}.{self.ecu.did_name(did)}"
                        enc = self.ecu.dids.get(did, {}).get("encoding")
                        st.records += [(base + s, v) for s, v in decode(enc, data)]
            except (UdsError, ValueError, OSError) as exc:
                st.records.append(("snapshot.error", str(exc)))
        if desc.get("extended_data"):
            try:
                with self.lock:
                    resp = self.client.read_extended_data(st.code)
                recs = {int(r["record_number"], 16): r for r in desc["extended_data"]}
                _s, ext = dtcmod.parse_extended(resp, recs)
                for rec, data in ext:
                    content = recs[rec]["content"]
                    value = str(int.from_bytes(data, "big")) if content == "occurrence_counter" \
                        else hex_bytes(data)
                    st.records.append((f"extended.{_hx(rec, 2)}.{content}", value))
            except (UdsError, ValueError, OSError) as exc:
                st.records.append(("extended.error", str(exc)))

    def _read_chunk(self, chunk: List[int]) -> List[bytes]:
        lengths = [int(self.ecu.dids[d]["length"]) for d in chunk]
        with self.lock:
            body = self.client.read_dids(chunk)
        return split_did_response(body, chunk, lengths)

    def poll_dids(self) -> None:
        """22 for the configured data DIDs, dids_per_request at a time. A chunk
        refused by the ECU is retried one DID at a time and not batched again."""
        if not self._data_dids:
            return
        self._did_read_utc = self._now()
        batchable = [d for d in self._data_dids if d not in self._unbatched]
        chunks = [batchable[i:i + self._batch] for i in range(0, len(batchable), self._batch)]
        chunks += [[d] for d in self._data_dids if d in self._unbatched]
        for chunk in chunks:
            try:
                datas = self._read_chunk(chunk)
            except NegativeResponse as exc:
                if len(chunk) > 1:
                    self._unbatched.update(chunk)
                    for did in chunk:
                        self._read_one(did)
                    continue
                self._did_error(chunk[0], f"negative_response 0x{exc.nrc:02X}")
                continue
            except NoResponse:
                for did in chunk:
                    self._did_error(did, "no_response")
                continue
            except (UdsError, ValueError, OSError) as exc:
                for did in chunk:
                    self._did_error(did, f"error {exc}")
                continue
            for did, data in zip(chunk, datas):
                self._did_ok(did, data)

    def _read_one(self, did: int) -> None:
        try:
            self._did_ok(did, self._read_chunk([did])[0])
        except NegativeResponse as exc:
            self._did_error(did, f"negative_response 0x{exc.nrc:02X}")
        except NoResponse:
            self._did_error(did, "no_response")
        except (UdsError, ValueError, OSError) as exc:
            self._did_error(did, f"error {exc}")

    def _did_ok(self, did: int, data: bytes) -> None:
        self._did_errors.pop(did, None)
        self._did_values[did] = decode(self.ecu.dids[did].get("encoding"), data)

    def _did_error(self, did: int, text: str) -> None:
        self._did_errors[did] = text
        self._did_values.pop(did, None)

    def read_did(self, did: int) -> Tuple[bytes, KeyValues]:
        """One read for the read_did service. Raises DescriptionError for an
        unknown or unreadable DID, UdsError when the ECU does not deliver."""
        if not self.ecu.readable(did):
            raise DescriptionError(f"{self.ecu.name}: DID 0x{did:04X} is not readable")
        if not self.session_clear():
            if self._paused:
                raise UdsError(self._pause_text)
            if self._comm == COMM_F186_NOT_SERVED:
                raise UdsError(f"{self.ecu.name}: {F186_NOT_SERVED_TEXT}")
            raise UdsError(f"{self.ecu.name}: {self._comm}")
        data = self._read_chunk([did])[0]
        base = f"did.{self.ecu.did_name(did)}"
        return data, [(base + s, v) for s, v in decode(self.ecu.dids[did].get("encoding"), data)]

    # -- reports --------------------------------------------------------------

    def reports(self) -> List[Report]:
        stale = not self._comm_ok
        dtc_reports = []
        counts = {"failing": 0, "pending": 0, "confirmed": 0}
        worst = dtcmod.OK
        for code in sorted(self._dtcs):
            st = self._dtcs[code]
            rep = self._dtc_report(st, stale)
            dtc_reports.append(rep)
            if not st.gone:
                s = dtcmod.state(st.status)
                if s in counts:
                    counts[s] += 1
                worst = max(worst, rep.level if rep.level != dtcmod.STALE else dtcmod.OK)
        listed = sum(1 for s in self._dtcs.values() if not s.gone)

        if self._paused:
            level = dtcmod.WARN
            message = self._pause_text
        elif stale and self._comm == COMM_F186_NOT_SERVED:
            level = dtcmod.STALE
            message = F186_NOT_SERVED_TEXT
        elif stale:
            level = dtcmod.STALE
            since = f" since {self._last_ok_utc}" if self._last_ok_utc else ""
            message = f"{self._comm.replace('_', ' ')}{since}"
        else:
            level = worst
            if listed == 0:
                message = "no DTC"
            else:
                parts = [f"{n} {k}" for k, n in counts.items() if n]
                message = f"{listed} DTC{'s' if listed != 1 else ''}" + (f": {', '.join(parts)}" if parts else "")

        values: KeyValues = [
            ("ecu.name", self.ecu.name),
            ("ecu.version", self.ecu.version),
            ("description.version", self.ecu.description_version),
            ("description.generator", self.ecu.generator),
            ("transport", f"{self._iface} {_hx(self.ecu.can.request_id, 3)}/{_hx(self.ecu.can.response_id, 3)}"),
            ("comm", self._comm),
        ]
        if self._session is not None:
            values.append(("session", _hx(self._session, 2)))
        values += [
            ("last_poll_utc", self._last_poll_utc),
            ("dtc.status_mask", _hx(self._mask, 2)),
        ]
        if self._avail_mask is not None:
            values.append(("dtc.status_availability_mask", _hx(self._avail_mask, 2)))
        values += [("dtc.count", str(listed)), ("dtc.failing", str(counts["failing"])),
                   ("dtc.pending", str(counts["pending"])), ("dtc.confirmed", str(counts["confirmed"]))]
        if self._data_dids:
            values.append(("did.last_read_utc", self._did_read_utc))
            for did in self._data_dids:
                base = f"did.{self.ecu.did_name(did)}"
                if did in self._did_values:
                    values += [(base + s, v) for s, v in self._did_values[did]]
                elif did in self._did_errors:
                    values.append((base + ".error", self._did_errors[did]))
        ecu_report = Report(level, self.status_name, message, self.hardware_id, values)
        return [ecu_report] + dtc_reports

    def _dtc_report(self, st: _DtcState, stale: bool) -> Report:
        desc = self.ecu.dtcs.get(st.code)
        status = 0 if st.gone else st.status
        s = "not_present" if st.gone else dtcmod.state(status)
        if stale:
            level = dtcmod.STALE
        elif st.gone:
            level = dtcmod.OK
        else:
            level = self._levels.level(status)
        text = (desc.get("text") or desc.get("description", "")) if desc else "not in the description"
        values: KeyValues = [("dtc", _hx(st.code, 6)), ("status", _hx(status, 2)), ("state", s)]
        values += [(f"status.{name}", "true" if on else "false") for name, on in dtcmod.status_bits(status)]
        if desc:
            if desc.get("text"):
                values.append(("text", desc["text"]))
            values += [("description", desc.get("description", "")),
                       ("severity", desc.get("severity", "")),
                       ("severity_byte", desc.get("severity_byte", ""))]
        else:
            values.append(("description", "not in the description"))
        values += [("first_seen_utc", st.first_seen_utc), ("last_change_utc", st.last_change_utc)]
        values += st.records
        return Report(level, self.dtc_status_name(st.code), f"{s}: {text}", self.hardware_id, values)
