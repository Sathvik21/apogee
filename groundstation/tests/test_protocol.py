import pytest

from apogee_gs.protocol import CrcError, Frame, PacketError, crc16_ccitt, decode, encode


def test_crc_known_vector():
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_roundtrip():
    f = Frame(seq=7, t_ms=1234, state=2, flags=0x0C, alt_est=100.5, vel_est=-3.25, accel_meas=9.5, baro_alt=99.0)
    pkt = encode(f)
    assert len(pkt) == 28
    assert decode(pkt) == f


@pytest.mark.parametrize("i", range(2, 28))
def test_any_bitflip_rejected(i):
    pkt = bytearray(encode(Frame(1, 2, 3, 4, 5.0, 6.0, 7.0, 8.0)))
    pkt[i] ^= 0x01
    with pytest.raises(CrcError):
        decode(bytes(pkt))


def test_bad_sync():
    with pytest.raises(PacketError):
        decode(b"\x00" * 28)
