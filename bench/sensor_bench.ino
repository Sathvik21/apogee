// Bench test for the real sensors (MPU6050 + BMP390 on I2C, SDA 21 / SCL 22).
// 1. Sits still for 10 s and reports accelerometer bias/noise and baro noise.
// 2. Streams baro altitude relative to the start point (for a stairs test).
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP3XX.h>

Adafruit_MPU6050 mpu;
Adafruit_BMP3XX bmp;
float ground = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  mpu.begin(0x68);
  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  bmp.begin_I2C(0x77);
  bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
  bmp.setOutputDataRate(BMP3_ODR_50_HZ);

  Serial.println("Hold still, flat, chip side up... measuring 10 s");
  delay(2000);
  const int N = 500;  // 10 s at 50 Hz
  double sa = 0, sa2 = 0, sb = 0, sb2 = 0;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    bmp.performReading();
    double az = a.acceleration.z, alt = bmp.readAltitude(1013.25);
    sa += az; sa2 += az * az; sb += alt; sb2 += alt * alt;
    delay(20);
  }
  double ma = sa / N, mb = sb / N;
  double stda = sqrt(sa2 / N - ma * ma), stdb = sqrt(sb2 / N - mb * mb);
  ground = mb;
  Serial.printf("ACCEL: mean %.3f m/s^2 (ideal 9.807), bias %.3f, noise std %.3f\n",
                ma, ma - 9.807, stda);
  Serial.printf("BARO:  noise std %.3f m (variance %.3f m^2)\n", stdb, stdb * stdb);
  Serial.println("Streaming relative altitude (t_ms,alt_m):");
}

void loop() {
  bmp.performReading();
  Serial.printf("%lu,%.2f\n", millis(), bmp.readAltitude(1013.25) - ground);
  delay(100);
}
