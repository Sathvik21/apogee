"""Link-quality tracking and red-line limit checks."""
from __future__ import annotations

import time
from dataclasses import dataclass, field

from .protocol import Frame, STATES

G0 = 9.80665

# Red-lines. Each is (id, human description).
ACCEL_REDLINE_G = 15.0
MAX_DESCENT_DROGUE = 30.0    # m/s, faster => drogue likely failed
MAX_DESCENT_MAIN = 9.0       # m/s, faster => main likely failed
SENSOR_DISAGREE_M = 25.0     # |baro - estimate|
LOS_TIMEOUT_S = 1.0


@dataclass
class Alert:
    code: str
    message: str
    t_ms: int
    severity: str = "warn"  # warn | crit

    def to_dict(self) -> dict:
        return {"code": self.code, "message": self.message, "t_ms": self.t_ms, "severity": self.severity}


@dataclass
class LinkMonitor:
    received: int = 0
    dropped: int = 0
    crc_errors: int = 0
    malformed: int = 0
    last_seq: int | None = None
    last_rx_wall: float | None = None
    max_alt: float = 0.0
    last: Frame | None = None
    active: dict[str, Alert] = field(default_factory=dict)
    history: list[Alert] = field(default_factory=list)

    def on_frame(self, f: Frame, now: float | None = None) -> list[Alert]:
        now = time.monotonic() if now is None else now
        if self.last_seq is not None:
            gap = (f.seq - self.last_seq) & 0xFFFF
            if gap == 0 or gap > 0x8000:
                # duplicate or reordered packet: count it, don't update state
                self.received += 1
                return []
            self.dropped += gap - 1
        self.last_seq = f.seq
        self.received += 1
        self.last_rx_wall = now
        self.max_alt = max(self.max_alt, f.alt_est)
        prev, self.last = self.last, f
        self.active.pop("LOS", None)
        return self._check_limits(f, prev)

    def on_crc_error(self) -> None:
        self.crc_errors += 1

    def on_malformed(self) -> None:
        self.malformed += 1

    def tick(self, now: float | None = None) -> list[Alert]:
        """Call periodically; raises LOS if the vehicle goes quiet mid-flight."""
        now = time.monotonic() if now is None else now
        if self.last is None or self.last_rx_wall is None or self.last.state_name == "LANDED":
            return []
        if now - self.last_rx_wall > LOS_TIMEOUT_S and "LOS" not in self.active:
            return self._raise(Alert("LOS", f"no telemetry for >{LOS_TIMEOUT_S:.0f}s", self.last.t_ms, "crit"))
        return []

    def _raise(self, a: Alert) -> list[Alert]:
        if a.code in self.active:
            return []
        self.active[a.code] = a
        self.history.append(a)
        return [a]

    def _clear(self, code: str) -> None:
        self.active.pop(code, None)

    def _check_limits(self, f: Frame, prev: Frame | None) -> list[Alert]:
        out: list[Alert] = []
        g = f.accel_meas / G0
        if g > ACCEL_REDLINE_G:
            out += self._raise(Alert("ACCEL_REDLINE", f"accel {g:.1f} g > {ACCEL_REDLINE_G:.0f} g", f.t_ms, "crit"))
        else:
            self._clear("ACCEL_REDLINE")

        descent = -f.vel_est
        if f.state_name == "DROGUE" and descent > MAX_DESCENT_DROGUE:
            out += self._raise(Alert("DROGUE_FAIL", f"descent {descent:.0f} m/s under drogue", f.t_ms, "crit"))
        if f.state_name == "MAIN" and descent > MAX_DESCENT_MAIN and f.alt_est < 100:
            out += self._raise(Alert("MAIN_FAIL", f"descent {descent:.0f} m/s under main", f.t_ms, "crit"))

        if abs(f.baro_alt - f.alt_est) > SENSOR_DISAGREE_M:
            out += self._raise(Alert("SENSOR_DISAGREE", "baro and estimator disagree", f.t_ms))
        else:
            self._clear("SENSOR_DISAGREE")

        if prev is not None and f.state < prev.state:
            out += self._raise(Alert(
                "STATE_REGRESSION",
                f"state went {STATES[prev.state]} -> {f.state_name}", f.t_ms, "crit"))
        return out

    def summary(self) -> dict:
        total = self.received + self.dropped
        return {
            "received": self.received,
            "dropped": self.dropped,
            "crc_errors": self.crc_errors,
            "malformed": self.malformed,
            "loss_pct": round(100 * self.dropped / total, 2) if total else 0.0,
            "max_alt": round(self.max_alt, 1),
            "alerts": [a.to_dict() for a in self.active.values()],
        }
