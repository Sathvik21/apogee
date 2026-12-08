# Apogee

Flight computer and ground station for a high-power model rocket. Flight software is written in C and runs on an ESP32. It is tested in a software-in-the-loop sim, so every change gets flown hundreds of times before it touches hardware.

![ground station dashboard](docs/dashboard.png)

```mermaid
flowchart LR
  subgraph FC["Flight computer (C, ESP32 @ 100 Hz)"]
    S[IMU + baro] --> K[Kalman filter<br/>altitude, velocity]
    K --> SM[State machine<br/>PAD→BOOST→COAST→DROGUE→MAIN→LANDED]
    SM --> P[Pyro channels]
    SM --> T[Telemetry encoder<br/>28 B frame, CRC-16]
  end
  V[Vehicle physics +<br/>sensor noise model] -. sensor injection .-> S
  P -. deploy events .-> V
  T -- "UDP / serial, 20 Hz" --> GS[Ground station<br/>Python, asyncio]
  GS --> L[Link monitor<br/>drops, CRC, LOS]
  GS --> R[Red-line checks]
  GS --> CSV[(Flight recording)]
  GS -- WebSocket --> D[React dashboard]
```

## Results

`make montecarlo` flies 200 seeded flights, each with randomized motor performance (±5% thrust), accelerometer bias, and sensor noise. The sensor noise and bias models come from a bench test of the real MPU6050 and BMP390 (see [`bench/`](bench/README.md)):

```
200 flights | apogee alt error mean 0.15 m, max 0.30 m | deploy timing mean 7 ms, max 30 ms
```

CI runs a 50-flight regression on every push. It fails the build if apogee detection drifts more than 3 m or 0.5 s from the true apogee.

## What's in here

| Path | What |
|---|---|
| `firmware/src/` | Flight software in portable C11 with no dynamic allocation: the Kalman filter, the flight state machine, and the telemetry codec |
| `firmware/esp32/` | ESP32 target. Fixed-rate 100 Hz loop on `esp_timer` absolute deadlines, overrun and exec-time tracking, pyro GPIO pulses |
| `firmware/sim/` | 1-D rocket physics (thrust, mass flow, quadratic drag, drogue and main chutes) plus IMU and baro noise models |
| `sim/` | Host SIL harness. Runs the flight software against the vehicle model and streams telemetry over UDP |
| `tests/` | C unit tests: CRC vectors, bit-flip rejection, filter convergence, launch-detect debouncing, apogee lockout |
| `groundstation/` | asyncio UDP ingest, CRC validation, sequence-gap and LOS tracking, red-line alerts, CSV recording, WebSocket/REST API |
| `dashboard/` | React live dashboard with flight state, telemetry charts, link quality, and alerts |
| `bench/` | Real-sensor bench test (MPU6050 + BMP390): measured bias and noise, stairs test, and the retuning it led to |
| `tools/serial_bridge.py` | Forwards ESP32 serial telemetry (real board or Wokwi) to the ground station |

### Flight logic

- **Launch detect:** the accelerometer must read more than 2.5 g for 5 consecutive ticks, so a single bump on the rail doesn't arm the flight.
- **Burnout:** specific force below 0.5 g for 5 ticks.
- **Apogee:** estimated velocity below 0 for 5 ticks, gated by a 3 s lockout after launch so a noisy estimate during boost can't fire the drogue early.
- **Main deploy:** 150 m AGL. **Landed:** under 1.5 m/s for 2 s.
- **Estimator:** a 2-state Kalman filter. The IMU drives the predict step and the baro drives the update. IMU input is ignored on the pad so accelerometer bias can't integrate into drift, and the accelerometer offset is learned while sitting on the pad and subtracted in flight. Q = 1.0 and R = 0.1 are tuned from bench measurements of the real sensors.

### Telemetry frame (28 bytes, little-endian)

| Offset | Field | Type |
|---|---|---|
| 0 | sync `A5 5A` | 2 B |
| 2 | sequence | u16 |
| 4 | mission time (ms) | u32 |
| 8 | state, flags | u8, u8 |
| 10 | altitude est, velocity est, accel, baro alt | 4 × f32 |
| 26 | CRC-16/CCITT-FALSE over bytes 2–25 | u16 |

### Ground station red-lines

| Code | Trigger |
|---|---|
| `ACCEL_REDLINE` | acceleration above 15 g |
| `DROGUE_FAIL` / `MAIN_FAIL` | descent too fast for the chute that should be out |
| `SENSOR_DISAGREE` | baro and estimator differ by more than 25 m |
| `STATE_REGRESSION` | flight state goes backwards |
| `LOS` | no telemetry for 1 s mid-flight |

## Running it

```bash
# flight software tests + SIL regression
make test
make montecarlo

# ground station + dashboard
cd dashboard && npm ci && npm run build && cd ..
cd groundstation && pip install -r requirements.txt
python -m apogee_gs.server --static ../dashboard/dist      # http://localhost:8080

# in another terminal: fly a real-time sim with 3% packet loss
./build/sim --udp 127.0.0.1:5005 --realtime --loss 0.03
```

Or everything in containers:

```bash
docker compose up --build        # dashboard on :8080
```

### ESP32 (Wokwi simulator)

```bash
pio run                                            # build firmware
# VS Code + Wokwi extension: F1 → "Wokwi: Start Simulator"
python tools/serial_bridge.py --port rfc2217://localhost:4000
```

The board runs the same flight software, and the drogue and main LEDs fire on deploy. Sensors are served by the vehicle model, so moving to real hardware only means replacing `read_sensors()` with MPU6050 and BMP390 drivers.

## Tests

```bash
make test                      # 43 C assertions + 50 seeded flights
cd groundstation && pytest     # protocol, link monitor, C↔Python end-to-end flight
```
