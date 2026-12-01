#!/usr/bin/env python3
"""Forward "TLM <hex>" lines from the ESP32's serial port to the ground station over UDP.

    # Wokwi simulator (rfc2217ServerPort = 4000 in wokwi.toml)
    python tools/serial_bridge.py --port rfc2217://localhost:4000

    # real board
    python tools/serial_bridge.py --port /dev/ttyUSB0

    # or pipe anything that prints TLM lines
    some_command | python tools/serial_bridge.py
"""
import argparse
import socket
import sys


def lines_from(port: str | None, baud: int):
    if port is None:
        yield from sys.stdin
        return
    import serial  # pyserial

    with serial.serial_for_url(port, baudrate=baud, timeout=1) as ser:
        while True:
            raw = ser.readline()
            if raw:
                yield raw.decode(errors="replace")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port or pyserial URL (default: stdin)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--gs", default="127.0.0.1:5005", help="ground station HOST:PORT")
    args = ap.parse_args()

    host, port = args.gs.rsplit(":", 1)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    n = 0
    for line in lines_from(args.port, args.baud):
        line = line.strip()
        if line.startswith("TLM "):
            try:
                sock.sendto(bytes.fromhex(line[4:]), (host, int(port)))
                n += 1
            except ValueError:
                pass
        elif line.startswith("#"):
            print(line, file=sys.stderr)
    print(f"forwarded {n} frames", file=sys.stderr)


if __name__ == "__main__":
    main()
