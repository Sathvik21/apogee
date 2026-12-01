"""Telemetry wire format. Must match firmware/include/telemetry.h."""
from __future__ import annotations

import struct
from dataclasses import dataclass, asdict

SYNC = b"\xA5\x5A"
PACKET_LEN = 28
_BODY = struct.Struct("<HIBBffff")  # bytes 2..25
_CRC = struct.Struct("<H")

STATES = ["PAD", "BOOST", "COAST", "DROGUE", "MAIN", "LANDED"]

FLAG_DROGUE = 0x01
FLAG_MAIN = 0x02
FLAG_BARO_OK = 0x04
FLAG_IMU_OK = 0x08


class PacketError(ValueError):
    pass


class CrcError(PacketError):
    pass


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass
class Frame:
    seq: int
    t_ms: int
    state: int
    flags: int
    alt_est: float
    vel_est: float
    accel_meas: float
    baro_alt: float

    @property
    def state_name(self) -> str:
        return STATES[self.state] if 0 <= self.state < len(STATES) else f"UNKNOWN({self.state})"

    def to_dict(self) -> dict:
        d = asdict(self)
        d["state_name"] = self.state_name
        return d


def decode(buf: bytes) -> Frame:
    if len(buf) < PACKET_LEN or buf[:2] != SYNC:
        raise PacketError("bad length or sync")
    body = buf[2:26]
    (crc,) = _CRC.unpack_from(buf, 26)
    if crc16_ccitt(body) != crc:
        raise CrcError("crc mismatch")
    return Frame(*_BODY.unpack(body))


def encode(f: Frame) -> bytes:
    body = _BODY.pack(f.seq, f.t_ms, f.state, f.flags, f.alt_est, f.vel_est, f.accel_meas, f.baro_alt)
    return SYNC + body + _CRC.pack(crc16_ccitt(body))
