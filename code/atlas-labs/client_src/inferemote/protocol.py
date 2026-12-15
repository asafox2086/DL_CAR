"""AIR-v4 framing, verified against the upstream 2.0.2 Python wheel.

The tensor container carries byte buffers, not shapes or dtypes. Its header is
little-endian uint32: count, total payload size, then (offset, length) per buffer.
Offsets are absolute within the container. Never deserialize Python objects.
"""

from __future__ import annotations

import struct

VERSION = b"AIR-v4"
WORKER_OK = b"OK"  # Upstream TcpdService uses this marker in routed replies.
LEGACY_CPP_VERSION = b"AIREMOTE"  # Actual upstream airloader v2.0.1 reply marker.
ERROR_VERSION = b"AIR-v4-error"
INFO_REQUEST = b"V"
READY = b"\x01"
MAX_BUFFERS = 4096
MAX_MESSAGE_BYTES = 256 * 1024 * 1024


class ProtocolError(ValueError):
    """An invalid AIR-v4 message was received."""


class RemoteError(RuntimeError):
    """The remote endpoint rejected or failed an inference request."""


def pack_buffers(buffers) -> bytes:
    if isinstance(buffers, (bytes, bytearray, memoryview)):
        raise TypeError("outputs must be a sequence of byte buffers")
    parts = []
    for value in buffers:
        if hasattr(value, "tobytes"):
            value = value.tobytes()
        elif isinstance(value, str):
            value = value.encode()
        if not isinstance(value, (bytes, bytearray, memoryview)):
            raise TypeError("each output must be bytes, a buffer, or an ndarray")
        parts.append(bytes(value))
    count = len(parts)
    if count > MAX_BUFFERS:
        raise ProtocolError("too many output buffers")
    total = sum(map(len, parts))
    header_size = 8 + 8 * count
    if header_size + total > MAX_MESSAGE_BYTES:
        raise ProtocolError("output exceeds the AIR-v4 message limit")
    header = bytearray(struct.pack("<II", count, total))
    offset = header_size
    for part in parts:
        header.extend(struct.pack("<II", offset, len(part)))
        offset += len(part)
    return bytes(header) + b"".join(parts)


def unpack_buffers(blob: bytes) -> list[bytes]:
    view = memoryview(blob)
    if len(view) < 8 or len(view) > MAX_MESSAGE_BYTES:
        raise ProtocolError("invalid AIR-v4 container length")
    count, total = struct.unpack_from("<II", view)
    if count > MAX_BUFFERS:
        raise ProtocolError("too many output buffers")
    header_size = 8 + count * 8
    if header_size > len(view) or total != len(view) - header_size:
        raise ProtocolError("AIR-v4 header does not match the payload length")
    result = []
    expected_offset = header_size
    for index in range(count):
        offset, length = struct.unpack_from("<II", view, 8 + index * 8)
        if offset != expected_offset or length > len(view) - offset:
            raise ProtocolError("invalid AIR-v4 output offset or size")
        result.append(bytes(view[offset:offset + length]))
        expected_offset += length
    if expected_offset != len(view):
        raise ProtocolError("AIR-v4 output buffers do not cover the payload")
    return result


def decode_reply(frames: list[bytes]) -> bytes:
    if len(frames) != 3:
        raise ProtocolError("AIR-v4 replies must contain three frames")
    _, version, payload = frames
    if version == ERROR_VERSION:
        try:
            text = unpack_buffers(payload)[0].decode("utf-8", errors="replace")
        except (ProtocolError, IndexError):
            text = "invalid remote error response"
        raise RemoteError(text)
    if version not in (VERSION, WORKER_OK, LEGACY_CPP_VERSION):
        raise ProtocolError("unsupported AIR protocol version")
    return payload
