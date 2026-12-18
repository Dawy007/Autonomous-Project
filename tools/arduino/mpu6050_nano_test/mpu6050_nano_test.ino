// MPU6050 health check on an Arduino Nano (no libraries needed).
//
// Wiring (GY-521 style board):
//   MPU VCC -> Nano 5V      (the board has its own 3.3 V regulator)
//   MPU GND -> Nano GND
//   MPU SDA -> Nano A4
//   MPU SCL -> Nano A5
//   AD0, INT, XDA, XCL: leave unconnected
//
// Open Serial Monitor at 115200 baud. Keep the sensor flat and still on a table.
// A healthy sensor shows: WHO_AM_I 0x68, |a| about 9.8 m/s^2 with z about +9.8,
// gyro within a few deg/s of 0, and small "spread" values.

#include <Wire.h>

const uint8_t MPU = 0x68;
const float ACC_SCALE = 9.81f / 16384.0f;   // +/-2 g range
const float GYRO_SCALE = 1.0f / 131.0f;      // +/-250 deg/s range
const int N = 50;                            // samples per report

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int readBlock(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(MPU, len) != len) return -1;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return 0;
}

int16_t s16(uint8_t h, uint8_t l) { return (int16_t)((h << 8) | l); }

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  delay(200);

  uint8_t who = 0;
  if (readBlock(0x75, &who, 1) != 0) {
    Serial.println(F("No answer from 0x68: check wiring (SDA=A4, SCL=A5, GND, VCC)."));
    while (true) {}
  }
  Serial.print(F("WHO_AM_I = 0x"));
  Serial.print(who, HEX);
  Serial.println(who == 0x68 ? F("  (OK)") : F("  (unexpected: not a genuine MPU6050?)"));

  writeReg(0x6B, 0x80);   // reset
  delay(100);
  writeReg(0x6B, 0x01);   // wake, clock from gyro X PLL
  writeReg(0x1A, 0x03);   // low-pass filter ~44 Hz
  writeReg(0x1B, 0x00);   // gyro +/-250 deg/s
  writeReg(0x1C, 0x00);   // accel +/-2 g
  delay(100);
  Serial.println(F("ax ay az [m/s2] | |a| | gx gy gz [deg/s] | temp | spread a, g"));
}

void loop() {
  float sum[6] = {0}, mn[6], mx[6], t = 0;
  for (int k = 0; k < 6; k++) { mn[k] = 1e9; mx[k] = -1e9; }
  uint8_t d[14];
  for (int i = 0; i < N; i++) {
    if (readBlock(0x3B, d, 14) != 0) { Serial.println(F("read error")); delay(500); return; }
    float v[6] = {
      s16(d[0], d[1]) * ACC_SCALE, s16(d[2], d[3]) * ACC_SCALE, s16(d[4], d[5]) * ACC_SCALE,
      s16(d[8], d[9]) * GYRO_SCALE, s16(d[10], d[11]) * GYRO_SCALE, s16(d[12], d[13]) * GYRO_SCALE};
    for (int k = 0; k < 6; k++) { sum[k] += v[k]; mn[k] = min(mn[k], v[k]); mx[k] = max(mx[k], v[k]); }
    t += s16(d[6], d[7]) / 340.0f + 36.53f;
    delay(10);
  }
  float m[6];
  for (int k = 0; k < 6; k++) m[k] = sum[k] / N;
  float mag = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
  float spreadA = max(max(mx[0] - mn[0], mx[1] - mn[1]), mx[2] - mn[2]);
  float spreadG = max(max(mx[3] - mn[3], mx[4] - mn[4]), mx[5] - mn[5]);

  for (int k = 0; k < 3; k++) { Serial.print(m[k], 2); Serial.print(' '); }
  Serial.print(F("| ")); Serial.print(mag, 2); Serial.print(F(" | "));
  for (int k = 3; k < 6; k++) { Serial.print(m[k], 1); Serial.print(' '); }
  Serial.print(F("| ")); Serial.print(t / N, 1); Serial.print(F(" C | "));
  Serial.print(spreadA, 2); Serial.print(F(", ")); Serial.print(spreadG, 1);
  bool stuck = fabs(m[3]) > 249 || fabs(m[4]) > 249 || fabs(m[5]) > 249;
  bool badMag = mag < 8.8 || mag > 10.8;
  Serial.println(stuck ? F("  <- gyro stuck at full scale") : badMag ? F("  <- |a| far from 9.8") : F("  OK"));
}
