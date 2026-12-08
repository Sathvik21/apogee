# Bench test: real sensors

ESP32 + MPU6050 (0x68) + BMP390 (0x77) on a breadboard, I2C on GPIO 21/22, running `sensor_bench.ino`.

## Results (Dec 7, 2026)

| Run | Accel mean (m/s²) | Accel bias (m/s²) | Accel noise std (m/s²) | Baro noise std (m) |
|---|---|---|---|---|
| 1 | 9.279 | -0.528 | 0.053 | 0.230 |
| 2 | 9.260 | -0.547 | 0.173 | 0.247 |
| 3 | 9.276 | -0.531 | 0.074 | 0.359 |

- **Accelerometer bias is repeatable, about -0.54 m/s²** across runs on different surfaces, so it's a sensor offset, not table tilt. The simulator had modeled bias with a 0.15 m/s² spread.
- **Barometer noise is about 0.25-0.36 m**, well under the 0.8 m the simulator assumed and the 1.0 m² R the filter was tuned for.
- **Stairs test:** one flight of stairs reads as a clean step to about **+2.9 m** (`stairs_2026-12-07.csv`, plot below).

![stairs test](stairs_2026-12-07.png)

## What changed in the flight software

Feeding the measured noise and bias back into the simulator showed the old tuning (Q = 0.25, R = 1.0) failing with real sensors:

| Setup (200-flight Monte Carlo) | Apogee alt error mean / max | Deploy timing max | Early or failed deploys |
|---|---|---|---|
| Old sensor model, old tuning | 0.22 / 0.80 m | 110 ms | 0 |
| Measured sensors, old tuning | 0.81 / 3.30 m | 260 ms | 11 fired up to 0.23 s before apogee |
| Measured sensors, Q = 1.0, R = 0.1 | 0.12 / 0.50 m | 130 ms | 0 |
| **+ pad bias calibration (current)** | **0.15 / 0.30 m** | **30 ms** | **0 (1000 flights)** |

So the filter now trusts the barometer more (R from the measured noise), the accelerometer less (higher Q), and learns the accelerometer offset while sitting on the pad.
