"""End-to-end: run the C simulator and decode every packet it sends."""
import socket
import subprocess
from pathlib import Path

import pytest

from apogee_gs.monitor import LinkMonitor
from apogee_gs.protocol import decode

SIM = Path(__file__).resolve().parents[2] / "build" / "sim"


@pytest.mark.skipif(not SIM.exists(), reason="run `make` first")
def test_full_flight_decodes_cleanly():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(2.0)
    port = sock.getsockname()[1]
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)

    proc = subprocess.run([str(SIM), "--udp", f"127.0.0.1:{port}", "--seed", "7", "--quiet"],
                          capture_output=True, text=True, check=True)
    m = LinkMonitor()
    states = []
    try:
        while True:
            f = decode(sock.recv(64))
            m.on_frame(f, now=0)
            if not states or states[-1] != f.state_name:
                states.append(f.state_name)
    except socket.timeout:
        pass
    assert m.crc_errors == 0
    assert m.dropped == 0
    assert states == ["PAD", "BOOST", "COAST", "DROGUE", "MAIN", "LANDED"]
    assert 280 < m.max_alt < 360
    assert "sent" in proc.stdout
