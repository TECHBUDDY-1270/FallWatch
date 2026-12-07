// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  FallTest - stand-alone fall-detection test for the FallWatch
//
//  Needs ONLY the MPU-6050. No extra libraries (Wire comes with the ESP32 core).
//  Motor and button are optional: if they are wired, the motor buzzes on a
//  fall and the button cancels the alarm.
//
//  Wiring (same as the full watch):
//    MPU-6050 VCC -> 3V3, GND -> GND, AD0 -> GND, SDA -> D4, SCL -> D5
//    Motor driver -> D1 (optional), button D3 -> GND (optional)
//
//  Board: Tools > Board > esp32 > XIAO_ESP32S3, USB CDC On Boot: Enabled
//  Open Serial Monitor at 115200 baud.
//
//  Serial commands (type a letter and press Enter):
//    p  toggle plot mode (open Tools > Serial Plotter to see |a| and rotation)
//    s  print settings
//    r  reset the event counter
//
//  How to test safely: drop the board onto a pillow or mattress, or strap it to
//  a padded object. Do not throw yourself on the floor.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ---------------- pins ----------------
#define PIN_MOTOR    D1
#define PIN_BUTTON   D3
#define PIN_SDA      D4
#define PIN_SCL      D5
#define MPU_ADDR     0x68

// ---------------- thresholds (same as FallWatch/config.h) ----------------
const uint32_t SAMPLE_MS        = 10;     // 100 Hz
const float    FF_THRESHOLD_G   = 0.55f;  // |a| below this = free-fall
const uint32_t FF_MIN_MS        = 40;     // free-fall must last this long
const uint32_t FF_TO_IMPACT_MS  = 1000;   // impact must follow within this
const float    IMPACT_G         = 2.5f;   // impact after a free-fall
const float    STRONG_IMPACT_G  = 3.5f;   // impact that counts on its own
const uint32_t SETTLE_MS        = 1000;   // ignore motion right after impact
const uint32_t STILL_WINDOW_MS  = 2500;   // then check lying still this long
const float    STILL_ACC_DEV_G  = 0.20f;  // ||a| - 1g| below this = still
const float    STILL_GYRO_DPS   = 35.0f;  // rotation below this = still
const float    STILL_FRACTION   = 0.70f;  // share of still samples needed
const bool     REQUIRE_TURN     = true;   // wrist must end at a new angle
const float    ORIENT_MIN_DEG   = 35.0f;
const uint32_t CANCEL_SECONDS   = 15;     // time to press the button

// ============================================================================
struct Sample { float ax, ay, az, gx, gy, gz, acc, gyro; };

bool mpuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t* out, size_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}

bool mpuBegin() {
  uint8_t who = 0;
  if (!mpuRead(0x75, &who, 1) || who == 0x00 || who == 0xFF) return false;
  Serial.printf("MPU-6050 WHO_AM_I = 0x%02X (0x68 genuine; 0x70/0x72/0x98 clones are fine)\n", who);
  if (!mpuWrite(0x6B, 0x80)) return false;   // reset
  delay(100);
  if (!mpuWrite(0x6B, 0x01)) return false;   // wake, gyro clock
  delay(10);
  return mpuWrite(0x1A, 0x03) &&    // low-pass filter 44 Hz
         mpuWrite(0x19, 9) &&       // 100 Hz
         mpuWrite(0x1B, 0x08) &&    // gyro +-500 dps
         mpuWrite(0x1C, 0x10);      // accel +-8 g
}

bool mpuSample(Sample& s) {
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return false;
  auto w = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  s.ax = w(0) / 4096.0f;  s.ay = w(2) / 4096.0f;  s.az = w(4) / 4096.0f;
  s.gx = w(8) / 65.5f;    s.gy = w(10) / 65.5f;   s.gz = w(12) / 65.5f;
  s.acc  = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
  s.gyro = sqrtf(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
  return true;
}

// ============================================================================
//  Fall detector: free-fall -> impact -> settle -> lying still at a new angle
// ============================================================================
struct Detector {
  bool postImpact = false;
  float ref[3] = {0, 0, 1}, pre[3] = {0, 0, 1}, sum[3] = {0, 0, 0};
  uint32_t ffStart = 0, lastFreefall = 0, impactAt = 0, total = 0, still = 0;
  float peak = 0;
  // results of the last candidate
  float lastPeak = 0, lastStill = 0, lastAngle = 0;
  bool lastFreefallSeen = false;
  uint32_t candidates = 0, confirmed = 0;

  static float angle(const float* a, const float* b) {
    float la = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    float lb = sqrtf(b[0]*b[0] + b[1]*b[1] + b[2]*b[2]);
    if (la < 1e-3f || lb < 1e-3f) return 0;
    float c = (a[0]*b[0] + a[1]*b[1] + a[2]*b[2]) / (la * lb);
    c = constrain(c, -1.0f, 1.0f);
    return acosf(c) * 57.29578f;
  }

  // Returns 0 = nothing, 1 = impact seen (checking), 2 = rejected, 3 = FALL
  int update(const Sample& s, uint32_t now) {
    float m = s.acc;
    if (!postImpact && m > 0.85f && m < 1.15f && s.gyro < 60.0f) {   // track wrist angle at rest
      ref[0] += 0.03f * (s.ax / m - ref[0]);
      ref[1] += 0.03f * (s.ay / m - ref[1]);
      ref[2] += 0.03f * (s.az / m - ref[2]);
    }
    if (m < FF_THRESHOLD_G) {
      if (!ffStart) ffStart = now;
      if (now - ffStart >= FF_MIN_MS) lastFreefall = now;
    } else ffStart = 0;

    if (!postImpact) {
      if (m > IMPACT_G) {
        bool ff = lastFreefall && now - lastFreefall <= FF_TO_IMPACT_MS;
        if (ff || m > STRONG_IMPACT_G) {
          postImpact = true; impactAt = now; peak = m; lastFreefallSeen = ff;
          memcpy(pre, ref, sizeof(pre));
          total = still = 0; sum[0] = sum[1] = sum[2] = 0;
          candidates++;
          return 1;
        }
      }
      return 0;
    }
    uint32_t dt = now - impactAt;
    if (dt < SETTLE_MS) { if (m > peak) peak = m; return 0; }
    if (dt < SETTLE_MS + STILL_WINDOW_MS) {
      total++;
      if (fabsf(m - 1.0f) < STILL_ACC_DEV_G && s.gyro < STILL_GYRO_DPS) still++;
      if (m > 0.3f) { sum[0] += s.ax / m; sum[1] += s.ay / m; sum[2] += s.az / m; }
      return 0;
    }
    postImpact = false; lastFreefall = 0;
    lastPeak = peak;
    lastStill = total ? (float)still / total : 0;
    lastAngle = angle(pre, sum);
    bool enough = total >= STILL_WINDOW_MS / SAMPLE_MS * 8 / 10;
    bool ok = enough && lastStill >= STILL_FRACTION && (!REQUIRE_TURN || lastAngle >= ORIENT_MIN_DEG);
    if (ok) confirmed++;
    return ok ? 3 : 2;
  }
};

// ============================================================================
Detector det;
bool plotMode = false, alarmOn = false;
uint32_t nextSample = 0, alarmStart = 0, lastBuzz = 0, errors = 0;
float peakSinceReport = 0;

void motor(bool on) { digitalWrite(PIN_MOTOR, on ? HIGH : LOW); }

void printSettings() {
  Serial.println("\n--- settings ---");
  Serial.printf("free-fall < %.2f g for %lu ms, impact > %.1f g (or > %.1f g alone)\n",
                FF_THRESHOLD_G, (unsigned long)FF_MIN_MS, IMPACT_G, STRONG_IMPACT_G);
  Serial.printf("then still for %.0f%% of %lu ms, wrist turned >= %.0f deg (%s)\n",
                STILL_FRACTION * 100, (unsigned long)STILL_WINDOW_MS, ORIENT_MIN_DEG,
                REQUIRE_TURN ? "required" : "optional");
  Serial.println("commands: p = plot mode, s = settings, r = reset counter\n");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== FallWatch fall-detection test ===");
  pinMode(PIN_MOTOR, OUTPUT); motor(false);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  while (!mpuBegin()) {
    Serial.println("MPU-6050 not found: check VCC=3V3, GND, SDA=D4, SCL=D5, AD0=GND. Retrying...");
    delay(2000);
  }
  printSettings();
  Serial.println("Hold the sensor still for 3 s so it learns its resting angle, then test.");
  motor(true); delay(150); motor(false);
  nextSample = millis();
}

void loop() {
  // serial commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') { plotMode = !plotMode; if (!plotMode) Serial.println("plot mode off"); }
    if (c == 's') printSettings();
    if (c == 'r') { det.candidates = det.confirmed = 0; Serial.println("counters reset"); }
  }

  uint32_t now = millis();

  // alarm: buzz every second until the button is pressed
  if (alarmOn) {
    bool pressed = digitalRead(PIN_BUTTON) == LOW;
    uint32_t elapsed = (now - alarmStart) / 1000;
    if (pressed) {
      alarmOn = false; motor(false);
      Serial.println(">>> alarm cancelled by button\n");
      delay(300);
    } else {
      motor((now - lastBuzz) % 1000 < 300);
      if (now - lastBuzz >= 1000) {
        lastBuzz = now;
        if (elapsed < CANCEL_SECONDS)
          Serial.printf("    press button to cancel... %lu s\n", (unsigned long)(CANCEL_SECONDS - elapsed));
        else if (elapsed == CANCEL_SECONDS)
          Serial.println("    !!! no response: in the full watch this raises the HELP alarm");
      }
    }
  }

  // 100 Hz sampling
  if ((int32_t)(now - nextSample) < 0) return;
  nextSample += SAMPLE_MS;
  if ((int32_t)(now - nextSample) > 100) nextSample = now + SAMPLE_MS;   // fell behind

  Sample s;
  if (!mpuSample(s)) {
    if (++errors % 100 == 1) Serial.printf("I2C read error (%lu so far) - check wiring\n", (unsigned long)errors);
    return;
  }
  if (s.acc > peakSinceReport) peakSinceReport = s.acc;

  if (plotMode) {
    // Serial Plotter: accel magnitude in g, rotation scaled /100 (deg/s)
    Serial.printf("acc_g:%.2f gyro_x100dps:%.2f impact_line:%.1f freefall_line:%.2f\n",
                  s.acc, s.gyro / 100.0f, IMPACT_G, FF_THRESHOLD_G);
  }

  int r = det.update(s, now);
  if (r == 1 && !plotMode) {
    Serial.printf("\n* impact %.1f g%s - checking if the person stays down...\n",
                  s.acc, det.lastFreefallSeen ? " after free-fall" : " (no free-fall)");
  } else if (r == 2 || r == 3) {
    Serial.printf("%s  peak %.1f g | still %.0f%% (need %.0f%%) | turned %.0f deg (need %.0f) | free-fall %s\n",
                  r == 3 ? "### FALL DETECTED ###" : "- not a fall -",
                  det.lastPeak, det.lastStill * 100, STILL_FRACTION * 100,
                  det.lastAngle, ORIENT_MIN_DEG, det.lastFreefallSeen ? "yes" : "no");
    Serial.printf("  totals: %lu candidates, %lu falls\n\n",
                  (unsigned long)det.candidates, (unsigned long)det.confirmed);
    if (r == 3 && !alarmOn) { alarmOn = true; alarmStart = now; lastBuzz = 0; }
  }

  // every 2 s, a status line (not in plot mode)
  static uint32_t lastReport = 0;
  if (!plotMode && !det.postImpact && !alarmOn && now - lastReport >= 2000) {
    lastReport = now;
    Serial.printf("ok  |a| now %.2f g, max last 2 s %.2f g, rotation %.0f dps\n", s.acc, peakSinceReport, s.gyro);
    peakSinceReport = 0;
  }
}
