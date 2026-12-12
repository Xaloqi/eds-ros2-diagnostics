# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Decode raw bytes through a description `encoding` into key-value pairs.

decode(encoding, raw) returns (suffix, value) pairs; the caller prefixes each
suffix with its base key. The suffixes are part of the KEYS.md contract:

    numeric (u/int8..32, float32)   ""  physical value      ".unit"  unit (when given)
    enum                            ""  value name, or the raw number when unnamed
                                    ".raw" raw number
    bitfield                        ""  raw value as 0x..   ".<bit name>" true/false per named bit
    ascii                           ""  text (trailing NUL and spaces removed)
    bytes, or no encoding           ""  hex bytes, "01 2C"
    fields (a record)               ".<field name>" + that field's own suffixes

physical = raw * scale + offset.
"""

from __future__ import annotations

import struct
from decimal import Decimal
from typing import Any, Dict, List, Optional, Tuple

Pairs = List[Tuple[str, str]]

_INT_TYPES = {"uint8": (1, False), "uint16": (2, False), "uint32": (4, False),
              "int8": (1, True), "int16": (2, True), "int32": (4, True)}


def hex_bytes(raw: bytes) -> str:
    return " ".join(f"{b:02X}" for b in raw)


def _decimals(x: float) -> int:
    exp = Decimal(repr(x)).normalize().as_tuple().exponent
    return max(0, -int(exp)) if isinstance(exp, int) else 0


def format_physical(raw_value: float, scale: float, offset: float) -> str:
    value = raw_value * scale + offset
    if float(scale).is_integer() and float(offset).is_integer() and float(raw_value).is_integer():
        return str(int(value))
    places = min(max(_decimals(scale), _decimals(offset)), 9)
    return f"{value:.{places}f}"


def _numeric(enc: Dict[str, Any], raw: bytes) -> Pairs:
    t = enc["type"]
    order = enc.get("byte_order", "big")
    scale = enc.get("scale", 1)
    offset = enc.get("offset", 0)
    if t == "float32":
        v = struct.unpack(">f" if order == "big" else "<f", raw)[0]
        out = [("", f"{v * scale + offset:.7g}")]
    else:
        v = int.from_bytes(raw, order, signed=_INT_TYPES[t][1])
        out = [("", format_physical(v, scale, offset))]
    if enc.get("unit"):
        out.append((".unit", str(enc["unit"])))
    return out


def _single(enc: Dict[str, Any], raw: bytes) -> Pairs:
    t = enc["type"]
    if t in _INT_TYPES or t == "float32":
        return _numeric(enc, raw)
    if t == "enum":
        v = int.from_bytes(raw, enc.get("byte_order", "big"), signed=False)
        names = {int(x["value"]): str(x["name"]) for x in enc.get("values", [])}
        return [("", names.get(v, str(v))), (".raw", str(v))]
    if t == "bitfield":
        v = int.from_bytes(raw, enc.get("byte_order", "big"), signed=False)
        out = [("", f"0x{v:0{2 * len(raw)}X}")]
        for b in enc.get("bits", []):
            out.append((f".{b['name']}", "true" if (v >> int(b["bit"])) & 1 else "false"))
        return out
    if t == "ascii":
        return [("", raw.decode("latin-1").rstrip("\x00 "))]
    return [("", hex_bytes(raw))]


def decode(enc: Optional[Dict[str, Any]], raw: bytes) -> Pairs:
    """Key-value pairs for raw under enc (None = opaque bytes)."""
    if not enc:
        return [("", hex_bytes(raw))]
    length = int(enc.get("length", len(raw)))
    if len(raw) != length:
        return [("", hex_bytes(raw)), (".error", f"{len(raw)} bytes, description says {length}")]
    if "fields" in enc:
        out: Pairs = []
        for f in enc["fields"]:
            off, n = int(f["byte_offset"]), int(f["length"])
            for suffix, value in _single(f, raw[off:off + n]):
                out.append((f".{f['name']}{suffix}", value))
        return out
    return _single(enc, raw)
