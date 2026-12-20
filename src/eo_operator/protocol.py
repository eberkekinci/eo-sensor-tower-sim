"""Replaceable operator request/status codec; OP1 is the shipped default."""
from __future__ import annotations

import importlib
import json
from dataclasses import dataclass
from typing import Any, Protocol


@dataclass(frozen=True)
class OperatorRequest:
    seq: int
    verb: str
    args: tuple[str, ...] = ()


def decode(data: bytes) -> OperatorRequest:
    try:
        magic, raw_seq, verb, *args = data.decode("ascii").split()
        seq = int(raw_seq)
    except (UnicodeError, ValueError) as error:
        raise ValueError("expected OP1 <seq> <verb> [arguments]") from error
    if magic != "OP1" or not 0 <= seq < 2**64:
        raise ValueError("invalid OP1 version or uint64 sequence")
    legal = {
        "PING": ((),), "STOP": ((),), "CENTER": ((),), "FREEZE": ((),),
        "HALT": ((),), "OFFSET_RESET": ((),), "MODE": (("MANUAL",), ("TRACKER",)),
        "NUDGE": tuple((axis, sign, tier) for axis in ("pan", "tilt")
                       for sign in ("-1", "1") for tier in ("fine", "fast")),
        "DRIVE": tuple((axis, sign, tier) for axis in ("throttle", "turn")
                       for sign in ("-1", "1") for tier in ("fine", "fast")),
        "ZOOM": tuple((camera, sign) for camera in ("1", "2", "3") for sign in ("-1", "1")),
    }
    if verb not in legal or tuple(args) not in legal[verb]:
        raise ValueError(f"invalid OP1 {verb} arguments")
    return OperatorRequest(seq, verb, tuple(args))


def encode(request: OperatorRequest) -> bytes:
    data = " ".join(("OP1", str(request.seq), request.verb, *request.args)).encode("ascii")
    decode(data)
    return data


def decode_status(data: bytes) -> dict[str, Any]:
    try:
        status = json.loads(data)
    except (ValueError, UnicodeError) as error:
        raise ValueError("invalid OP1 status JSON") from error
    if (not isinstance(status, dict) or status.get("protocol") != "OP1"
            or not isinstance(status.get("sim_time_s"), (int, float))):
        raise ValueError("invalid OP1 status fields or version")
    return status


def encode_status(status: dict[str, Any]) -> bytes:
    data = json.dumps(status, allow_nan=False, separators=(",", ":")).encode("ascii")
    decode_status(data)
    return data


class OperatorCodec(Protocol):
    def decode_request(self, data: bytes) -> OperatorRequest: ...
    def encode_request(self, request: OperatorRequest) -> bytes: ...
    def decode_status(self, data: bytes) -> dict[str, Any]: ...
    def encode_status(self, status: dict[str, Any]) -> bytes: ...


class Op1Codec:
    """ASCII requests and JSON status used by the bundled manual console."""

    decode_request = staticmethod(decode)
    encode_request = staticmethod(encode)
    decode_status = staticmethod(decode_status)
    encode_status = staticmethod(encode_status)


BUILTIN_CODECS = {"op1": "eo_operator.protocol:Op1Codec"}


def load_operator_codec(spec: str) -> OperatorCodec:
    target = BUILTIN_CODECS.get(spec, spec)
    if ":" not in target:
        raise ValueError(
            f"operator.codec {spec!r} is neither a built-in nor module:ClassName")
    module_name, _, attribute = target.partition(":")
    try:
        factory = getattr(importlib.import_module(module_name), attribute)
        codec = factory()
    except (ImportError, AttributeError, TypeError) as error:
        raise ValueError(f"cannot load operator.codec {spec!r}: {error}") from error
    required = ("decode_request", "encode_request", "decode_status", "encode_status")
    if any(not callable(getattr(codec, name, None)) for name in required):
        raise ValueError(f"operator.codec {spec!r} does not implement {', '.join(required)}")
    return codec
