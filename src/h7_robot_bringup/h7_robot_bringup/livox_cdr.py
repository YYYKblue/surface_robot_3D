"""Read ROS 2 Livox CustomMsg CDR1 without creating one Python object per point.

This layout is specific to interfaces/msg/CustomMsg and CustomPoint.
Unsupported encodings and malformed packets are rejected, never restamped.
"""
from dataclasses import dataclass
import struct

import numpy as np


@dataclass(frozen=True)
class LivoxPacket:
    stamp_ns: int
    frame_id: str
    points: np.ndarray


def decode_custom_msg(raw, *, require_frame=True):
    data = memoryview(raw)
    if len(data) < 16 or bytes(data[:2]) not in (b"\x00\x00", b"\x00\x01"):
        raise ValueError("expected Livox CustomMsg in CDR1 encoding")
    endian = "<" if data[1] == 1 else ">"
    # CDR alignment is relative to the payload, after the four-byte header.
    payload = data[4:]
    sec, nanosec, frame_size = struct.unpack_from(endian + "iII", payload)
    if sec < 0 or nanosec >= 1_000_000_000:
        raise ValueError("invalid Livox header timestamp")
    frame_end = 12 + frame_size
    if frame_size < 1 or (require_frame and frame_size == 1) or frame_end > len(payload):
        raise ValueError("invalid Livox frame_id length")
    frame_bytes = bytes(payload[12:frame_end])
    if frame_bytes[-1] != 0 or b"\x00" in frame_bytes[:-1]:
        raise ValueError("invalid Livox frame_id terminator")
    try:
        frame_id = frame_bytes[:-1].decode("utf-8")
    except UnicodeDecodeError as error:
        raise ValueError("invalid Livox frame_id encoding") from error
    offset = (frame_end + 7) & ~7  # uint64 timebase
    if offset + 20 > len(payload):
        raise ValueError("truncated Livox packet metadata")
    _, point_num = struct.unpack_from(endian + "QI", payload, offset)
    # lidar_id + uint8[3] reserved, then the uint32 sequence length.
    count = struct.unpack_from(endian + "I", payload, offset + 16)[0]
    if count == 0 or count != point_num:
        raise ValueError("empty or inconsistent Livox point count")
    offset += 20
    # Each point uses 19 bytes; the next uint32 starts at a four-byte boundary.
    # The final point need not have a padding byte. Avoid reading beyond it.
    end = offset + (count - 1) * 20 + 19
    if end > len(payload) or len(payload) - end > 3:
        raise ValueError("Livox point array size does not match the packet")
    dtype = np.dtype({
        "names": ["offset_time", "xyz", "reflectivity", "tag", "line"],
        "formats": [endian + "u4", (endian + "f4", (3,)), "u1", "u1", "u1"],
        "offsets": [0, 4, 16, 17, 18],
        "itemsize": 19,
    })
    points = np.ndarray((count,), dtype=dtype, buffer=payload,
                        offset=offset, strides=(20,))
    return LivoxPacket(sec * 1_000_000_000 + nanosec, frame_id, points)
