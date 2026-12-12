# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
import struct

from eds_ros2_diagnostics.decode import decode, format_physical


def enc(t, length, **kw):
    e = {"type": t, "length": length, "byte_order": "big", "scale": 1, "offset": 0}
    e.update(kw)
    return e


def test_numeric():
    assert decode(enc("int32", 4, scale=0.001, unit="deg"), bytes.fromhex("FFFF0B3E")) == [
        ("", "-62.658"), (".unit", "deg")]
    assert decode(enc("uint8", 1, offset=-40, unit="degC"), b"\x47") == [("", "31"), (".unit", "degC")]
    assert decode(enc("int16", 2, scale=0.01, unit="rpm"), bytes.fromhex("012C")) == [("", "3.00"), (".unit", "rpm")]
    assert decode(enc("uint16", 2, byte_order="little"), b"\x01\x02") == [("", "513")]
    assert decode(enc("float32", 4), struct.pack(">f", 1.5)) == [("", "1.5")]


def test_enum_bitfield_ascii_bytes():
    e = {"type": "enum", "length": 1, "byte_order": "big", "values": [{"value": 0, "name": "engaged"}]}
    assert decode(e, b"\x00") == [("", "engaged"), (".raw", "0")]
    assert decode(e, b"\x07") == [("", "7"), (".raw", "7")]
    b = {"type": "bitfield", "length": 1, "byte_order": "big",
         "bits": [{"bit": 0, "name": "ENABLED"}, {"bit": 4, "name": "OVERTEMP"}]}
    assert decode(b, b"\x1d") == [("", "0x1D"), (".ENABLED", "true"), (".OVERTEMP", "true")]
    assert decode(b, b"\x09") == [("", "0x09"), (".ENABLED", "true"), (".OVERTEMP", "false")]
    assert decode({"type": "ascii", "length": 6}, b"JC-01\x00") == [("", "JC-01")]
    assert decode(None, b"\x01\x2c") == [("", "01 2C")]


def test_fields_and_length_error():
    f = {"length": 3, "fields": [
        dict(enc("uint8", 1, offset=-40, unit="degC"), name="temp", byte_offset=0),
        dict(enc("uint16", 2, scale=0.1, unit="V"), name="volt", byte_offset=1)]}
    assert decode(f, bytes.fromhex("41007D")) == [(".temp", "25"), (".temp.unit", "degC"),
                                                  (".volt", "12.5"), (".volt.unit", "V")]
    assert decode(enc("uint16", 2), b"\x01")[1][0] == ".error"


def test_format_physical():
    assert format_physical(5, 1, 0) == "5"
    assert format_physical(5, 0.5, 0) == "2.5"
    assert format_physical(3, 1, 0.25) == "3.25"
