"""Shared H7 V4 reports, grants and command envelopes."""
from functools import partial
import struct

from h7_bus_bridge import protocol as common

VERSION = 0x42
MODELS = ('surface', 'under_black', 'under_blue')
# Source, destination and payload size, excluding the frame header and CRC.
LAYOUT = {
    1: (1, 2, 104), 2: (2, 1, 44), 3: (1, 3, 84),
    4: (3, 1, 68), 5: (2, 3, 40), 6: (3, 2, 48), 7: (1, 2, 4),
}


def layout(kind, src, dst, size):
    return LAYOUT.get(kind) == (src, dst, size)


encode = partial(common.encode, version=VERSION, layout=layout)
decode = partial(common.decode, version=VERSION, layout=layout)
Stream = partial(common.Stream, version=VERSION, layout=layout)


class RcSample(common.RcSample):
    payload_size = 104


def report(data, surface=False):
    if len(data) != 40 or data[39]:
        raise ValueError('invalid V4 report header')
    state = common.status(data[:24])
    caps, model, schema = struct.unpack_from('<IBB', data, 24)
    length = struct.unpack_from('<H', data, 36)[0]
    if not state['boot_id'] or not state['epoch'] or model >= len(MODELS) or (model == 0) != surface:
        raise ValueError('invalid node identity')
    if not caps & 1 or caps & 8 or schema or length:
        raise ValueError('invalid node capabilities')
    state.update(protocol_version=VERSION, model=MODELS[model], model_id=model, capabilities=caps)
    return state


def telemetry(frame):
    data = frame.payload
    if frame.type == 5:
        under = report(data)
        if under['boot_id'] != frame.boot:
            raise ValueError('wrong standalone master')
        under['stm32_ms'] = frame.ms
        return None, under, True, 0
    if frame.type != 3:
        return None
    if data[0] > 1 or data[1]:
        raise ValueError('invalid online flag')
    surface = report(data[4:44], surface=True)
    if surface['boot_id'] != frame.boot:
        raise ValueError('wrong surface master')
    surface['stm32_ms'] = frame.ms
    under = report(data[44:]) if data[0] else None
    age = int.from_bytes(data[2:4], 'little')
    return surface, under, bool(under and age < 400), age
