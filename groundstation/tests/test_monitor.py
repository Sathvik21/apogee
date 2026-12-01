from apogee_gs.monitor import LinkMonitor
from apogee_gs.protocol import Frame


def frame(seq, state=2, alt=100.0, vel=10.0, accel=9.8, baro=None):
    return Frame(seq, seq * 50, state, 0, alt, vel, accel, alt if baro is None else baro)


def test_counts_drops_and_wraparound():
    m = LinkMonitor()
    for s in [65533, 65534, 1, 2]:  # 65535 and 0 lost across the wrap
        m.on_frame(frame(s), now=0)
    assert m.dropped == 2
    assert m.received == 4


def test_duplicate_not_counted_as_drop():
    m = LinkMonitor()
    m.on_frame(frame(5), now=0)
    m.on_frame(frame(5), now=0)
    assert m.dropped == 0


def test_accel_redline():
    m = LinkMonitor()
    alerts = m.on_frame(frame(1, state=1, accel=20 * 9.81), now=0)
    assert [a.code for a in alerts] == ["ACCEL_REDLINE"]


def test_drogue_failure():
    m = LinkMonitor()
    alerts = m.on_frame(frame(1, state=3, vel=-60), now=0)
    assert "DROGUE_FAIL" in [a.code for a in alerts]


def test_state_regression():
    m = LinkMonitor()
    m.on_frame(frame(1, state=3), now=0)
    alerts = m.on_frame(frame(2, state=1), now=0)
    assert "STATE_REGRESSION" in [a.code for a in alerts]


def test_los_fires_once_and_clears():
    m = LinkMonitor()
    m.on_frame(frame(1, state=2), now=0.0)
    assert [a.code for a in m.tick(now=2.0)] == ["LOS"]
    assert m.tick(now=3.0) == []
    m.on_frame(frame(2, state=2), now=3.1)
    assert "LOS" not in m.active


def test_no_los_after_landing():
    m = LinkMonitor()
    m.on_frame(frame(1, state=5, vel=0), now=0.0)
    assert m.tick(now=10.0) == []
