"""Ground station: UDP telemetry in, WebSocket + REST out, CSV recording.

    python -m apogee_gs.server --udp-port 5005 --http-port 8080
"""
from __future__ import annotations

import argparse
import asyncio
import csv
import json
import logging
import time
from pathlib import Path

from aiohttp import WSMsgType, web

from .monitor import LinkMonitor
from .protocol import CrcError, PacketError, decode

log = logging.getLogger("apogee_gs")


class GroundStation:
    def __init__(self, record_dir: Path):
        self.monitor = LinkMonitor()
        self.clients: set[web.WebSocketResponse] = set()
        self.frames: list[dict] = []  # current flight, replayed to late-joining clients
        self.record_dir = record_dir
        self._csv = None
        self._writer = None

    # ---- recording ----
    def _record(self, d: dict) -> None:
        if self._writer is None:
            self.record_dir.mkdir(parents=True, exist_ok=True)
            path = self.record_dir / f"flight_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            self._csv = open(path, "w", newline="")
            self._writer = csv.DictWriter(self._csv, fieldnames=list(d.keys()))
            self._writer.writeheader()
            log.info("recording to %s", path)
        self._writer.writerow(d)
        if d["state_name"] == "LANDED":
            self._csv.flush()

    # ---- ingest ----
    def handle_datagram(self, data: bytes) -> None:
        try:
            frame = decode(data)
        except CrcError:
            self.monitor.on_crc_error()
            return
        except PacketError:
            self.monitor.on_malformed()
            return
        prev_seq = self.monitor.last_seq
        alerts = self.monitor.on_frame(frame)
        if prev_seq is not None and frame.seq == prev_seq:
            return
        d = frame.to_dict()
        if self.frames and d["t_ms"] < self.frames[-1]["t_ms"]:
            self.frames = []  # vehicle rebooted / new flight
        self.frames.append(d)
        self._record(d)
        for a in alerts:
            log.warning("ALERT %s: %s", a.code, a.message)
        self.broadcast({"type": "frame", "frame": d, "link": self.monitor.summary()})

    def broadcast(self, msg: dict) -> None:
        payload = json.dumps(msg)
        for ws in list(self.clients):
            if ws.closed:
                self.clients.discard(ws)
            else:
                asyncio.ensure_future(ws.send_str(payload))

    async def watchdog(self) -> None:
        while True:
            await asyncio.sleep(0.25)
            if self.monitor.tick():
                self.broadcast({"type": "link", "link": self.monitor.summary()})

    # ---- http ----
    async def ws_handler(self, request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        self.clients.add(ws)
        await ws.send_str(json.dumps({"type": "hello", "link": self.monitor.summary(), "history": self.frames}))
        async for msg in ws:
            if msg.type == WSMsgType.ERROR:
                break
        self.clients.discard(ws)
        return ws

    async def status(self, _request: web.Request) -> web.Response:
        last = self.monitor.last.to_dict() if self.monitor.last else None
        return web.json_response({"link": self.monitor.summary(), "last": last})

    async def reset(self, _request: web.Request) -> web.Response:
        self.monitor = LinkMonitor()
        self.frames = []
        if self._csv:
            self._csv.close()
        self._csv = self._writer = None
        self.broadcast({"type": "reset"})
        return web.json_response({"ok": True})


class _UdpProtocol(asyncio.DatagramProtocol):
    def __init__(self, gs: GroundStation):
        self.gs = gs

    def datagram_received(self, data: bytes, addr) -> None:
        self.gs.handle_datagram(data)


def build_app(gs: GroundStation, static_dir: Path | None) -> web.Application:
    app = web.Application()
    app.router.add_get("/ws", gs.ws_handler)
    app.router.add_get("/api/status", gs.status)
    app.router.add_post("/api/reset", gs.reset)
    if static_dir and static_dir.is_dir():
        async def index(_r):
            return web.FileResponse(static_dir / "index.html")
        app.router.add_get("/", index)
        app.router.add_static("/", static_dir)
    return app


async def main_async(args) -> None:
    gs = GroundStation(Path(args.record_dir))
    loop = asyncio.get_running_loop()
    await loop.create_datagram_endpoint(lambda: _UdpProtocol(gs), local_addr=("0.0.0.0", args.udp_port))
    asyncio.ensure_future(gs.watchdog())
    runner = web.AppRunner(build_app(gs, Path(args.static) if args.static else None))
    await runner.setup()
    await web.TCPSite(runner, "0.0.0.0", args.http_port).start()
    log.info("telemetry udp :%d | dashboard http :%d", args.udp_port, args.http_port)
    await asyncio.Event().wait()


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--udp-port", type=int, default=5005)
    p.add_argument("--http-port", type=int, default=8080)
    p.add_argument("--static", default=None, help="built dashboard dir to serve")
    p.add_argument("--record-dir", default="flights")
    args = p.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    asyncio.run(main_async(args))


if __name__ == "__main__":
    main()
