# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Load eds_description.json (written by EDS `codegen --description`).

The bridge builds its whole mapping from this file: CAN addressing, timing,
DID names, lengths and encodings, DTC texts, severities and record layouts.
There is no hand-written mapping.

When the `jsonschema` package is installed the file is validated against the
vendored schema (schema/eds_description.schema.json, see schema/SOURCE.md).
Without it, the keys the bridge uses are checked by hand.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

SUPPORTED_MAJOR = 1
SCHEMA_PATH = Path(__file__).resolve().parent / "schema" / "eds_description.schema.json"

_REQUIRED = ("description_version", "generator", "ecu", "transport", "timing",
             "sessions", "security_levels", "dids", "dtcs", "routines")


class DescriptionError(Exception):
    pass


@dataclass
class CanAddressing:
    request_id: int
    response_id: int
    request_id_extended: bool
    response_id_extended: bool
    fd: bool
    fd_tx_dl: int
    fd_brs: bool


@dataclass
class EcuDescription:
    path: str
    name: str
    version: str
    description_version: str
    generator: str
    can: CanAddressing
    p2_ms: int
    p2_star_ms: int
    s3_ms: int = 0              # 0: the description does not say
    dids: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    dtcs: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    _did_by_name: Dict[str, int] = field(default_factory=dict)

    def resolve_did(self, token: str) -> int:
        """A DID by '0xA003', 'A003' or by its name ('Axis0MotorTemperature')."""
        t = token.strip()
        if t in self._did_by_name:
            return self._did_by_name[t]
        try:
            did = int(t, 16)
        except ValueError:
            raise DescriptionError(f"{self.name}: no DID named {token!r}") from None
        if did not in self.dids:
            raise DescriptionError(f"{self.name}: DID 0x{did:04X} is not in the description")
        return did

    def readable(self, did: int) -> bool:
        d = self.dids.get(did)
        return d is not None and "read" in d.get("access", [])

    def did_name(self, did: int) -> str:
        d = self.dids.get(did)
        return d["name"] if d else f"0x{did:04X}"


def _hex(value: str, what: str) -> int:
    try:
        return int(value, 16)
    except (TypeError, ValueError):
        raise DescriptionError(f"{what}: not a hex string: {value!r}") from None


def _validate(doc: Dict[str, Any], path: str) -> None:
    try:
        import jsonschema  # type: ignore
    except ImportError:
        jsonschema = None
    if jsonschema is not None:
        schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
        # The schema is draft 2020-12. Humble ships jsonschema 3.2, which stops
        # at draft 7; the keywords the schema uses ($defs refs, if/then, oneOf)
        # mean the same there.
        validator = getattr(jsonschema, "Draft202012Validator", None) or jsonschema.Draft7Validator
        try:
            validator(schema).validate(doc)
        except jsonschema.ValidationError as exc:  # type: ignore[attr-defined]
            loc = "/".join(str(p) for p in exc.absolute_path)
            raise DescriptionError(f"{path}: schema: {exc.message} (at /{loc})") from None
        except jsonschema.SchemaError:  # type: ignore[attr-defined]
            pass  # an old jsonschema without draft 2020-12: fall back to the hand checks
    missing = [k for k in _REQUIRED if k not in doc]
    if missing:
        raise DescriptionError(f"{path}: missing keys: {', '.join(missing)}")


def parse(doc: Dict[str, Any], path: str = "<memory>") -> EcuDescription:
    if not isinstance(doc, dict):
        raise DescriptionError(f"{path}: not a JSON object")
    version = str(doc.get("description_version", ""))
    try:
        major = int(version.split(".")[0])
    except ValueError:
        raise DescriptionError(f"{path}: bad description_version {version!r}") from None
    if major != SUPPORTED_MAJOR:
        raise DescriptionError(
            f"{path}: description_version {version} is not supported "
            f"(this bridge reads {SUPPORTED_MAJOR}.x)")
    _validate(doc, path)

    transport = doc["transport"]
    if transport.get("kind") not in ("can", "both") or "can" not in transport:
        raise DescriptionError(f"{path}: transport.kind is {transport.get('kind')!r}; "
                               "this bridge supports CAN only")
    c = transport["can"]
    can = CanAddressing(
        request_id=_hex(c["request_id"], "transport.can.request_id"),
        response_id=_hex(c["response_id"], "transport.can.response_id"),
        request_id_extended=bool(c.get("request_id_extended", False)),
        response_id_extended=bool(c.get("response_id_extended", False)),
        fd=bool(c.get("fd", False)),
        fd_tx_dl=int(c.get("fd_tx_dl", 8)),
        fd_brs=bool(c.get("fd_brs", False)),
    )
    gen = doc["generator"]
    ecu = EcuDescription(
        path=path,
        name=str(doc["ecu"]["name"]),
        version=str(doc["ecu"].get("version", "")),
        description_version=version,
        generator=f"{gen.get('name', '')} {gen.get('version', '')}".strip(),
        can=can,
        p2_ms=int(doc["timing"]["p2_server_max_ms"]),
        p2_star_ms=int(doc["timing"]["p2_star_server_max_ms"]),
        s3_ms=int(doc["timing"].get("s3_server_timeout_ms", 0)),
    )
    for d in doc["dids"]:
        did = _hex(d["id"], "dids[].id")
        ecu.dids[did] = d
        ecu._did_by_name[str(d["name"])] = did
    for t in doc["dtcs"]:
        ecu.dtcs[_hex(t["code"], "dtcs[].code")] = t
    return ecu


def load(path: str) -> EcuDescription:
    p = Path(path)
    try:
        doc = json.loads(p.read_text(encoding="utf-8"))
    except OSError as exc:
        raise DescriptionError(f"{path}: {exc.strerror}") from None
    except json.JSONDecodeError as exc:
        raise DescriptionError(f"{path}: invalid JSON: {exc}") from None
    return parse(doc, str(p))


def load_all(paths: List[str]) -> List[EcuDescription]:
    ecus = [load(p) for p in paths]
    names = [e.name for e in ecus]
    dupes = sorted({n for n in names if names.count(n) > 1})
    if dupes:
        raise DescriptionError(f"two descriptions name the same ECU: {', '.join(dupes)}")
    ids = [(e.can.request_id, e.can.response_id) for e in ecus]
    if len(set(ids)) != len(ids):
        raise DescriptionError("two descriptions use the same CAN request/response pair")
    return ecus


def find(ecus: List[EcuDescription], name: str) -> Optional[EcuDescription]:
    for e in ecus:
        if e.name == name:
            return e
    return None
