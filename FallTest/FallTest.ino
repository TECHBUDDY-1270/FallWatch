// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  FallTest - stand-alone fall-detection test with live OLED readout
//
//  Needs: XIAO ESP32-S3 + MPU-6050 + SSD1306 OLED.
//         Motor (D1) and button (D3) are optional.
//  Libraries: Adafruit SSD1306, Adafruit GFX (+ Adafruit BusIO)
//  Board: Tools > Board > esp32 > XIAO_ESP32S3, USB CDC On Boot: Enabled
//
//  Wiring (same as the full watch):
//    MPU-6050  VCC->3V3  GND->GND  AD0->GND  SDA->D4  SCL->D5
//    OLED      VCC->3V3  GND->GND            SDA->D4  SCL->D5
//
//  OLED, line by line:
//    R / P      roll and pitch of the wrist in degrees
//    a          total acceleration now, and the highest in the last 2 s (g)
//    gyro       rotation speed now and highest in the last 2 s (deg/s)
//    jerk       how suddenly acceleration changes, now and peak (g/s)
//    state      what the fall detector is doing (watching / FREE FALL /
//               IMPACT / still? 2.1s) and the event counters
//    last       result of the last candidate: peak g, % still, wrist turn
//    graph      acceleration over the last ~2.5 s (0-4 g, dots at 1 g,
//               dashed line at the 2.5 g impact threshold)
//
//  Button: press to cancel a fall alarm. Hold 2 s to reset the counters.
//  Serial (115200): one line per event; type p for Serial Plotter mode,
//                   s for settings, r to reset counters.
//
//  Test safely: drop the board onto a pillow or mattress, or strap it to a
//  padded object. Do not throw yourself on the floor.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ---------------- pins ----------------
#define PIN_MOTOR    D1
#define PIN_BUTTON   D3
#define PIN_SDA      D4
#define PIN_SCL      D5
#define MPU_ADDR     0x68
#define OLED_ADDR    0x3C           // try 0x3D if the screen stays dark
#define I2C_HZ       100000         // safe on a breadboard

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

Adafruit_SSD1306 display(128, 64, &Wire, -1, I2C_HZ, I2C_HZ);
bool oledOk = false;

// ============================================================================
//  MPU-6050 with its hardware FIFO, so no samples are lost while the OLED
//  is being redrawn (a full frame takes ~95 ms at 100 kHz).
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

bool fifoReset() {
  return mpuWrite(0x23, 0x00) &&      // FIFO_EN: nothing
         mpuWrite(0x6A, 0x04) &&      // USER_CTRL: reset FIFO
         mpuWrite(0x6A, 0x40) &&      // USER_CTRL: enable FIFO
         mpuWrite(0x23, 0x78);        // FIFO_EN: gyro XYZ + accel (12 bytes/sample)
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
         mpuWrite(0x19, 9) &&       // 1 kHz / (1+9) = 100 Hz
         mpuWrite(0x1B, 0x08) &&    // gyro +-500 dps
         mpuWrite(0x1C, 0x10) &&    // accel +-8 g
         mpuWrite(0x38, 0x00) &&    // no interrupts
         fifoReset();
}

// Whole samples waiting in the FIFO; -1 on read error or overflow.
int fifoCount() {
  uint8_t status, c[2];
  if (!mpuRead(0x3A, &status, 1) || !mpuRead(0x72, c, 2)) return -1;
  int bytes = (c[0] << 8) | c[1];
  if ((status & 0x10) || bytes >= 1024) return -1;
  return bytes / 12;
}

bool fifoSample(Sample& s) {
  uint8_t b[12];
  if (!mpuRead(0x74, b, 12)) return false;
  auto w = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  s.ax = w(0) / 4096.0f;  s.ay = w(2) / 4096.0f;  s.az = w(4) / 4096.0f;
  s.gx = w(6) / 65.5f;    s.gy = w(8) / 65.5f;    s.gz = w(10) / 65.5f;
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
  bool lastFreefallSeen = false, lastWasFall = false, haveResult = false;
  uint32_t candidates = 0, confirmed = 0;

  static float angle(const float* a, const float* b) {
    float la = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    float lb = sqrtf(b[0]*b[0] + b[1]*b[1] + b[2]*b[2]);
    if (la < 1e-3f || lb < 1e-3f) return 0;
    float c = (a[0]*b[0] + a[1]*b[1] + a[2]*b[2]) / (la * lb);
    c = constrain(c, -1.0f, 1.0f);
    return acosf(c) * 57.29578f;
  }

  bool inFreefall(uint32_t now) const {
    return !postImpact && lastFreefall && now - lastFreefall < 300;
  }

  // Returns 0 = nothing, 1 = impact seen (checking), 2 = rejected, 3 = FALL
  int update(const Sample& s, uint32_t now) {
    float m = s.acc;
    if (!postImpact && m > 0.85f && m < 1.15f && s.gyro < 60.0f) {   // learn wrist angle at rest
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
    lastWasFall = enough && lastStill >= STILL_FRACTION &&
                  (!REQUIRE_TURN || lastAngle >= ORIENT_MIN_DEG);
    haveResult = true;
    if (lastWasFall) confirmed++;
    return lastWasFall ? 3 : 2;
  }
};

// ============================================================================
//  Live values for the display
// ============================================================================
Detector det;
Sample cur{};
float roll = 0, pitch = 0;               // degrees, complementary filter
bool anglesInit = false;
float prevAcc = 1, jerk = 0;             // g per second
// 2-second peaks: one bucket per 250 ms, 8 buckets
const int PK_N = 8;
float pkAcc[PK_N] = {0}, pkGyro[PK_N] = {0}, pkJerk[PK_N] = {0};
int pkIdx = 0;
uint32_t pkStart = 0;
// graph: one point every 20 ms (max of 2 samples), 128 points = 2.56 s
uint8_t graph[128];
int graphHead = 0;
float graphMax = 0;
int graphN = 0;

bool plotMode = false, alarmOn = false;
uint32_t sampleClock = 0, alarmStart = 0, lastBuzz = 0, errors = 0, lastDraw = 0;

void motor(bool on) { digitalWrite(PIN_MOTOR, on ? HIGH : LOW); }

float maxOf(const float* a) { float m = 0; for (int i = 0; i < PK_N; i++) m = max(m, a[i]); return m; }

void trackSample(const Sample& s) {
  // roll/pitch: gyro integration, gently pulled toward the accel angle when
  // the arm is calm (accel angles are wrong while it is being shaken)
  float ar = atan2f(s.ay, s.az) * 57.29578f;
  float ap = atan2f(-s.ax, sqrtf(s.ay * s.ay + s.az * s.az)) * 57.29578f;
  if (!anglesInit) { roll = ar; pitch = ap; anglesInit = true; }
  float dt = SAMPLE_MS / 1000.0f;
  roll  += s.gx * dt;
  pitch += s.gy * dt;
  if (roll > 180) roll -= 360; else if (roll < -180) roll += 360;
  float k = (fabsf(s.acc - 1.0f) < 0.3f) ? 0.04f : 0.0f;
  float dr = ar - roll;
  if (dr > 180) dr -= 360; else if (dr < -180) dr += 360;
  roll  += k * dr;
  pitch += k * (ap - pitch);

  // jerk = change in |a| per second
  jerk = fabsf(s.acc - prevAcc) / dt;
  prevAcc = s.acc;

  // 2 s peaks
  pkAcc[pkIdx]  = max(pkAcc[pkIdx], s.acc);
  pkGyro[pkIdx] = max(pkGyro[pkIdx], s.gyro);
  pkJerk[pkIdx] = max(pkJerk[pkIdx], jerk);
  if (sampleClock - pkStart >= 250) {
    pkStart = sampleClock;
    pkIdx = (pkIdx + 1) % PK_N;
    pkAcc[pkIdx] = pkGyro[pkIdx] = pkJerk[pkIdx] = 0;
  }

  // graph (0-4 g mapped to 15..0 pixels)
  graphMax = max(graphMax, s.acc);
  if (++graphN >= 2) {
    graph[graphHead] = (uint8_t)constrain(lroundf(graphMax * 15.0f / 4.0f), 0, 15);
    graphHead = (graphHead + 1) % 128;
    graphMax = 0; graphN = 0;
  }
}

// ============================================================================
//  Display
// ============================================================================
void drawScreen(uint32_t now) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  if (alarmOn) {
    bool blink = (now / 400) % 2;
    if (blink) display.fillRect(0, 0, 128, 20, SSD1306_WHITE);
    display.setTextColor(blink ? SSD1306_BLACK : SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(4, 3);  display.print("FALL!");
    display.setTextColor(SSD1306_WHITE);
    uint32_t left = CANCEL_SECONDS - min<uint32_t>(CANCEL_SECONDS, (now - alarmStart) / 1000);
    display.setCursor(92, 3); display.printf("%2lu", (unsigned long)left);
    display.setTextSize(1);
    display.setCursor(0, 24); display.printf("peak %.1fg  still %.0f%%", det.lastPeak, det.lastStill * 100);
    display.setCursor(0, 34); display.printf("turned %.0f deg  ff %s", det.lastAngle, det.lastFreefallSeen ? "yes" : "no");
    display.setCursor(0, 46); display.print(left ? "Press button to cancel" : "No response: HELP");
    display.setCursor(0, 56); display.printf("falls %lu / events %lu", (unsigned long)det.confirmed, (unsigned long)det.candidates);
    display.display();
    return;
  }

  // line 0: angles
  display.setCursor(0, 0);
  display.printf("R%5.0f  P%5.0f deg", roll, pitch);
  // line 1: acceleration
  display.setCursor(0, 8);
  display.printf("a %4.2fg   pk %4.1fg", cur.acc, maxOf(pkAcc));
  // line 2: rotation
  display.setCursor(0, 16);
  display.printf("gyro%4.0f  pk%5.0fd/s", cur.gyro, maxOf(pkGyro));
  // line 3: jerk
  display.setCursor(0, 24);
  display.printf("jerk%4.0f  pk%5.0fg/s", jerk, maxOf(pkJerk));
  // line 4: detector state
  display.setCursor(0, 32);
  if (det.postImpact) {
    uint32_t dt = sampleClock - det.impactAt;
    if (dt < SETTLE_MS) display.print("IMPACT! settling");
    else display.printf("still? %.1fs %2.0f%%", (SETTLE_MS + STILL_WINDOW_MS - dt) / 1000.0f,
                        det.total ? 100.0f * det.still / det.total : 0.0f);
  } else if (det.inFreefall(sampleClock)) {
    display.print("FREE FALL!");
  } else {
    display.print("watching");
  }
  display.setCursor(98, 32);
  display.printf("%lu/%lu", (unsigned long)det.confirmed, (unsigned long)det.candidates);
  // line 5: last event
  display.setCursor(0, 40);
  if (det.haveResult)
    display.printf("%s %.1fg %2.0f%% %3.0fd", det.lastWasFall ? "FALL" : "no  ",
                   det.lastPeak, det.lastStill * 100, det.lastAngle);
  else
    display.print("last: none yet");

  // graph y = 48..63 (16 px), 0 g at the bottom
  const int gy0 = 63;
  for (int x = 0; x < 128; x += 4) display.drawPixel(x, gy0 - 4, SSD1306_WHITE);   // 1 g (15/4 = 3.75 -> 4)
  for (int x = 0; x < 128; x += 8) display.drawFastHLine(x, gy0 - 9, 3, SSD1306_WHITE); // 2.5 g
  for (int i = 1; i < 128; i++) {
    int a = graph[(graphHead + i - 1) % 128], b = graph[(graphHead + i) % 128];
    display.drawLine(i - 1, gy0 - a, i, gy0 - b, SSD1306_WHITE);
  }
  display.display();
}

// ============================================================================
void printSettings() {
  Serial.println("\n--- settings ---");
  Serial.printf("free-fall < %.2f g for %lu ms, impact > %.1f g (or > %.1f g alone)\n",
                FF_THRESHOLD_G, (unsigned long)FF_MIN_MS, IMPACT_G, STRONG_IMPACT_G);
  Serial.printf("then still for %.0f%% of %lu ms, wrist turned >= %.0f deg (%s)\n",
                STILL_FRACTION * 100, (unsigned long)STILL_WINDOW_MS, ORIENT_MIN_DEG,
                REQUIRE_TURN ? "required" : "optional");
  Serial.println("commands: p = plot mode, s = settings, r = reset counters\n");
}

void resetCounters() {
  det.candidates = det.confirmed = 0;
  det.haveResult = false;
  Serial.println("counters reset");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== FallWatch fall-detection test ===");
  pinMode(PIN_MOTOR, OUTPUT); motor(false);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(30);

  Wire.beginTransmission(OLED_ADDR);
  oledOk = Wire.endTransmission() == 0 && display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  if (oledOk) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);  display.print("Fall detection test");
    display.setCursor(0, 20); display.print("Looking for MPU-6050");
    display.display();
  } else {
    Serial.println("OLED not found (check SDA=D4, SCL=D5, try 0x3D). Continuing with Serial only.");
  }

  while (!mpuBegin()) {
    Serial.println("MPU-6050 not found: check VCC=3V3, GND, SDA=D4, SCL=D5, AD0=GND. Retrying...");
    if (oledOk) {
      display.clearDisplay();
      display.setCursor(0, 0);  display.print("MPU-6050 NOT FOUND");
      display.setCursor(0, 16); display.print("Check: VCC 3V3, GND");
      display.setCursor(0, 26); display.print("SDA D4, SCL D5");
      display.setCursor(0, 36); display.print("AD0 to GND");
      display.setCursor(0, 52); display.print("retrying...");
      display.display();
    }
    delay(2000);
  }
  printSettings();
  Serial.println("Hold the sensor still for 3 s so it learns its resting angle, then test.");
  motor(true); delay(150); motor(false);
  fifoReset();
}

void loop() {
  uint32_t now = millis();

  // ---- serial commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') { plotMode = !plotMode; if (!plotMode) Serial.println("plot mode off"); }
    if (c == 's') printSettings();
    if (c == 'r') resetCounters();
  }

  // ---- button: cancel alarm, hold 2 s to reset counters
  static uint32_t downAt = 0;
  static bool wasDown = false, resetDone = false;
  bool down = digitalRead(PIN_BUTTON) == LOW;
  if (down && !wasDown) { downAt = now; resetDone = false; }
  if (down && !resetDone && now - downAt >= 2000 && !alarmOn) { resetCounters(); resetDone = true; }
  if (!down && wasDown && now - downAt > 30 && alarmOn) {
    alarmOn = false; motor(false);
    Serial.println(">>> alarm cancelled by button\n");
  }
  wasDown = down;

  // ---- alarm buzzing
  if (alarmOn) {
    uint32_t elapsed = (now - alarmStart) / 1000;
    if (elapsed < CANCEL_SECONDS) motor((now - alarmStart) % 1000 < 300);
    else motor((now / 200) % 2);                       // faster buzz: no response
    if (now - lastBuzz >= 1000) {
      lastBuzz = now;
      if (elapsed == CANCEL_SECONDS)
        Serial.println("    !!! no response: in the full watch this raises the HELP alarm");
    }
  }

  // ---- drain all samples waiting in the MPU FIFO
  int n = fifoCount();
  if (n < 0) {
    if (++errors % 20 == 1)
      Serial.printf("IMU read error/overflow (%lu so far) - check wiring\n", (unsigned long)errors);
    fifoReset();
    delay(5);
    return;
  }
  for (int i = 0; i < n; i++) {
    Sample s;
    if (!fifoSample(s)) { errors++; fifoReset(); break; }
    sampleClock += SAMPLE_MS;
    cur = s;
    trackSample(s);

    if (plotMode)
      Serial.printf("acc_g:%.2f jerk_x100:%.2f gyro_x100dps:%.2f impact_line:%.1f freefall_line:%.2f\n",
                    s.acc, jerk / 100.0f, s.gyro / 100.0f, IMPACT_G, FF_THRESHOLD_G);

    int r = det.update(s, sampleClock);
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
      if (r == 3 && !alarmOn) { alarmOn = true; alarmStart = millis(); lastBuzz = 0; }
    }
  }

  // ---- screen at ~6 frames per second
  if (oledOk && now - lastDraw >= 150) {
    lastDraw = now;
    drawScreen(now);
  }
  delay(2);
}
