# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Lifecycle node: EDS fault memory on /diagnostics.

configure   load the descriptions, open one kernel ISO-TP socket per ECU,
            check each ECU answers TesterPresent (3E 00), compare 19 0A with
            the description (warnings only)
activate    start polling and publishing; every cycle starts with 22 F1 86 and
            sends nothing else while another tester has the ECU in a
            non-default session
deactivate  stop polling (the sockets stay open)
cleanup     close the sockets
"""

from __future__ import annotations

import threading
import time
from typing import Dict, List, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.lifecycle import Node, State, TransitionCallbackReturn

from eds_ros2_diagnostics_interfaces.srv import ReadDid

from . import description as descmod
from . import dtc as dtcmod
from .isotp import IsotpTransport
from .poller import EcuPoller, Report
from .uds import UdsClient, UdsError

_LEVEL_BYTES = {
    dtcmod.OK: DiagnosticStatus.OK,
    dtcmod.WARN: DiagnosticStatus.WARN,
    dtcmod.ERROR: DiagnosticStatus.ERROR,
    dtcmod.STALE: DiagnosticStatus.STALE,
}

PARAMETERS = {
    # name: (default, description)
    "descriptions": ([""], "Paths to eds_description.json files, one per ECU (required)."),
    "interface": ("can0", "SocketCAN interface all ECUs are on."),
    "dtc_poll_period": (1.0, "Seconds between 19 02 polls of each ECU."),
    "did_poll_period": (1.0, "Seconds between reads of the data DIDs."),
    "data_dids": ([""], "DIDs to read and publish: '0xA003', 'Axis0MotorTemperature', or "
                        "'<ECU>/<DID>' for one ECU. Empty: none."),
    "dids_per_request": (3, "DIDs per 0x22 request (3 keeps the request in one classic CAN frame)."),
    "dtc_status_mask": (dtcmod.DEFAULT_STATUS_MASK, "Status mask for 19 02 (default 0xAF)."),
    "p2_margin_ms": (50, "Added to the description's P2 / P2* for the client timeouts."),
    "level_test_failed": ("ERROR", "Level of a DTC with testFailed."),
    "level_pending_or_confirmed": ("WARN", "Level of a pending or confirmed DTC without testFailed."),
    "level_other": ("OK", "Level of any other listed DTC."),
    "require_ecu_on_configure": (True, "Fail configure when an ECU does not answer 3E 00."),
    "tx_padding": (True, "Pad ISO-TP frames to 8 bytes."),
    "padding_byte": (0xCC, "Padding byte."),
    "status_prefix": ("eds", "First part of every DiagnosticStatus name."),
    "autostart": (False, "Configure and activate at start-up (no lifecycle manager needed)."),
}


def _to_reports_msg(reports: List[Report], stamp) -> DiagnosticArray:
    msg = DiagnosticArray()
    msg.header.stamp = stamp
    for r in reports:
        st = DiagnosticStatus()
        st.level = _LEVEL_BYTES[r.level]
        st.name = r.name
        st.message = r.message
        st.hardware_id = r.hardware_id
        st.values = [KeyValue(key=k, value=v) for k, v in r.values]
        msg.status.append(st)
    return msg


class EdsDiagnosticsNode(Node):
    def __init__(self, node_name: str = "eds_diagnostics", **kwargs) -> None:
        super().__init__(node_name, **kwargs)
        for name, (default, text) in PARAMETERS.items():
            self.declare_parameter(name, default, ParameterDescriptor(description=text))
        self._pollers: List[EcuPoller] = []
        self._transports: List[IsotpTransport] = []
        self._pub = None
        self._srv = None
        self._worker: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._active = False

    # -- parameters -----------------------------------------------------------

    def _p(self, name):
        return self.get_parameter(name).value

    def _build(self) -> None:
        paths = [p for p in self._p("descriptions") if p]
        if not paths:
            raise descmod.DescriptionError("parameter 'descriptions' is empty")
        ecus = descmod.load_all(paths)
        iface = str(self._p("interface"))
        levels = dtcmod.LevelMap(
            test_failed=dtcmod.level_from_name(self._p("level_test_failed")),
            pending_or_confirmed=dtcmod.level_from_name(self._p("level_pending_or_confirmed")),
            other=dtcmod.level_from_name(self._p("level_other")),
        )
        wanted: Dict[str, List[int]] = {e.name: [] for e in ecus}
        for token in [t for t in self._p("data_dids") if t]:
            if "/" in token:
                ecu_name, did_token = token.split("/", 1)
                ecu = descmod.find(ecus, ecu_name)
                if ecu is None:
                    raise descmod.DescriptionError(f"data_dids: no ECU named {ecu_name!r}")
                wanted[ecu.name].append(ecu.resolve_did(did_token))
            else:
                hits = 0
                for ecu in ecus:
                    try:
                        wanted[ecu.name].append(ecu.resolve_did(token))
                        hits += 1
                    except descmod.DescriptionError:
                        pass
                if hits == 0:
                    raise descmod.DescriptionError(f"data_dids: {token!r} is in no description")
        for ecu in ecus:
            t = IsotpTransport(
                iface, ecu.can.request_id, ecu.can.response_id,
                tx_extended=ecu.can.request_id_extended, rx_extended=ecu.can.response_id_extended,
                tx_padding=bool(self._p("tx_padding")), pad_byte=int(self._p("padding_byte")),
                fd=ecu.can.fd, fd_tx_dl=ecu.can.fd_tx_dl, fd_brs=ecu.can.fd_brs,
            )
            client = UdsClient(t, ecu.p2_ms, ecu.p2_star_ms, int(self._p("p2_margin_ms")))
            self._transports.append(t)
            self._pollers.append(EcuPoller(
                ecu, client, interface=iface,
                status_mask=int(self._p("dtc_status_mask")),
                data_dids=list(dict.fromkeys(wanted[ecu.name])),
                dids_per_request=int(self._p("dids_per_request")),
                level_map=levels, prefix=str(self._p("status_prefix")),
                log=self.get_logger().warning,
            ))

    def _close(self) -> None:
        for t in self._transports:
            t.close()
        self._transports = []
        self._pollers = []

    # -- lifecycle ------------------------------------------------------------

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        log = self.get_logger()
        try:
            self._build()
            for t in self._transports:
                t.open()
        except (descmod.DescriptionError, ValueError, OSError) as exc:
            log.error(f"configure failed: {exc}")
            self._close()
            return TransitionCallbackReturn.FAILURE
        for p in self._pollers:
            try:
                p.check_alive()
            except UdsError as exc:
                msg = f"{p.ecu.name}: no answer to 3E 00 on {p.hardware_id}: {exc}"
                if bool(self._p("require_ecu_on_configure")):
                    log.error(msg)
                    self._close()
                    return TransitionCallbackReturn.FAILURE
                log.warning(msg)
                continue
            try:
                for w in p.check_supported_dtcs():
                    log.warning(w)
            except (UdsError, ValueError) as exc:
                log.warning(f"{p.ecu.name}: 19 0A failed: {exc}")
            log.info(f"{p.ecu.name}: configured on {p.hardware_id} "
                     f"({p.ecu.generator}, description {p.ecu.description_version})")
        self._pub = self.create_lifecycle_publisher(DiagnosticArray, "/diagnostics", 10)
        self._srv = self.create_service(ReadDid, "~/read_did", self._on_read_did)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self._stop.clear()
        self._active = True
        self._worker = threading.Thread(target=self._run, name="eds_poll", daemon=True)
        self._worker.start()
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._halt()
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._halt()
        self._teardown()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self._halt()
        self._teardown()
        return TransitionCallbackReturn.SUCCESS

    def _halt(self) -> None:
        self._active = False
        self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout=10.0)
            self._worker = None

    def _teardown(self) -> None:
        if self._pub is not None:
            self.destroy_lifecycle_publisher(self._pub)
            self._pub = None
        if self._srv is not None:
            self.destroy_service(self._srv)
            self._srv = None
        self._close()

    # -- polling loop ---------------------------------------------------------

    def _run(self) -> None:
        dtc_period = max(0.05, float(self._p("dtc_poll_period")))
        did_period = max(0.05, float(self._p("did_poll_period")))
        now = time.monotonic()
        next_dtc = [now] * len(self._pollers)
        next_did = [now] * len(self._pollers)
        while not self._stop.is_set():
            publish = False
            for i, p in enumerate(self._pollers):
                now = time.monotonic()
                due_did = now >= next_did[i]
                due_dtc = now >= next_dtc[i]
                p.poll(dtcs=due_dtc, dids=due_did)     # 22 F1 86 first; nothing else in another tester's session
                if due_did:
                    next_did[i] = max(next_did[i] + did_period, now)
                if due_dtc:
                    next_dtc[i] = max(next_dtc[i] + dtc_period, now)
                    publish = True
            if publish and self._pub is not None and not self._stop.is_set():
                reports: List[Report] = []
                for p in self._pollers:
                    reports += p.reports()
                self._pub.publish(_to_reports_msg(reports, self.get_clock().now().to_msg()))
            wake = min(next_dtc + next_did)
            self._stop.wait(max(0.0, wake - time.monotonic()))

    # -- read_did service (read-only) ----------------------------------------

    def _on_read_did(self, req: ReadDid.Request, resp: ReadDid.Response) -> ReadDid.Response:
        if not self._active:
            resp.success = False
            resp.message = "node is not active"
            return resp
        pollers = self._pollers
        if req.ecu:
            pollers = [p for p in self._pollers if p.ecu.name == req.ecu]
        elif len(self._pollers) > 1:
            resp.success = False
            resp.message = "more than one ECU: set 'ecu'"
            return resp
        if not pollers:
            resp.success = False
            resp.message = f"no ECU named {req.ecu!r}"
            return resp
        p = pollers[0]
        try:
            did = p.ecu.resolve_did(req.did)
            raw, values = p.read_did(did)
        except (descmod.DescriptionError, UdsError, ValueError, OSError) as exc:
            resp.success = False
            resp.message = str(exc)
            return resp
        resp.success = True
        resp.message = f"{p.ecu.name} 0x{did:04X} {p.ecu.did_name(did)}"
        resp.raw_hex = raw.hex().upper()
        resp.values = [KeyValue(key=k, value=v) for k, v in values]
        return resp


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EdsDiagnosticsNode()
    try:
        if bool(node.get_parameter("autostart").value):
            if node.trigger_configure() == TransitionCallbackReturn.SUCCESS:
                node.trigger_activate()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._halt()  # noqa: SLF001
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
