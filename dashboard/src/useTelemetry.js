import { useEffect, useRef, useState } from "react";

const MAX_POINTS = 4000;

/* Connects to the ground station WebSocket, reconnecting with backoff. */
export function useTelemetry() {
  const [frame, setFrame] = useState(null);
  const [link, setLink] = useState(null);
  const [connected, setConnected] = useState(false);
  const history = useRef([]);
  const [, bump] = useState(0);

  useEffect(() => {
    let ws;
    let retry = 500;
    let stopped = false;

    const connect = () => {
      const proto = location.protocol === "https:" ? "wss" : "ws";
      ws = new WebSocket(`${proto}://${location.host}/ws`);
      ws.onopen = () => { setConnected(true); retry = 500; };
      ws.onclose = () => {
        setConnected(false);
        if (!stopped) setTimeout(connect, (retry = Math.min(retry * 2, 5000)));
      };
      ws.onmessage = (ev) => {
        const msg = JSON.parse(ev.data);
        if (msg.link) setLink(msg.link);
        if (msg.type === "hello" && msg.history) {
          history.current = msg.history.slice(-MAX_POINTS);
          setFrame(history.current[history.current.length - 1] ?? null);
        }
        if (msg.type === "reset") { history.current = []; setFrame(null); }
        if (msg.type === "frame") {
          const f = msg.frame;
          const h = history.current;
          if (h.length && f.t_ms < h[h.length - 1].t_ms) history.current = []; // new flight
          history.current.push(f);
          if (history.current.length > MAX_POINTS) history.current.shift();
          setFrame(f);
          bump((n) => n + 1);
        }
      };
    };
    connect();
    return () => { stopped = true; ws && ws.close(); };
  }, []);

  return { frame, link, connected, history: history.current };
}
