"""Underwater IMU status for standalone and forwarded polls."""
from dataclasses import replace
import struct
import pytest

from h7_bus_bridge.protocol import PollImu, decode, encode
from test_v3 import poll


@pytest.mark.parametrize('direct', [True, False])
def test_imu_units_age_and_validity(direct):
    f = poll(1, direct=direct, under_age=15)
    p = bytearray(f.payload)
    s = 0 if direct else 28
    struct.pack_into('<IHhH', p, s+12, 45, 20, -1234, 1)

    def read(elapsed=0.):
        frame = decode(encode(replace(f, payload=bytes(p))))
        return PollImu(frame, 1., backlog_ms=3).snapshot(1. + elapsed)

    got = read(.01)
    assert got['imu'] == dict(sequence=45, age_ms=37 if direct else 40, yaw_deg=-12.34, valid=True)
    assert not read(.5)['imu']['valid']
    assert not read(.473 if direct else .470)['imu']['valid']
