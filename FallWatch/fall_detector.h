// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  MPU-6050 driver (raw registers, no library) + software fall detector
//
//  Fall = [optional free-fall dip] -> impact spike -> settle -> lying still
//         with the wrist at a new angle.
//  The hardware free-fall registers of the MPU-6050 are undocumented in later
//  datasheets, so detection is done in software at 100 Hz.
// ============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

struct ImuSample {
  float ax, ay, az;   // g
  float gx, gy, gz;   // deg/s
  float accMag;       // |a| in g
  float gyroMag;      // |w| in deg/s
};

// ---------------------------------------------------------------------------
//  MPU-6050
// ---------------------------------------------------------------------------
class Mpu6050 {
 public:
  bool begin(TwoWire& w = Wire, uint8_t addr = MPU_ADDR) {
    wire_ = &w;
    addr_ = addr;
    uint8_t who = read8(0x75);           // WHO_AM_I
    whoAmI_ = who;
    if (who == 0x00 || who == 0xFF) return false;   // nothing answered
    // Clones answer 0x70/0x72/0x98 instead of 0x68 - they work the same.
    write8(0x6B, 0x80); delay(100);      // PWR_MGMT_1: reset
    write8(0x6B, 0x01); delay(10);       // wake, clock = gyro X PLL
    write8(0x1A, 0x03);                  // CONFIG: DLPF 44 Hz
    write8(0x19, 9);                     // SMPLRT_DIV: 1 kHz / (1+9) = 100 Hz
    write8(0x1B, 0x08);                  // GYRO_CONFIG: +-500 dps (65.5 LSB/dps)
    write8(0x1C, 0x10);                  // ACCEL_CONFIG: +-8 g (4096 LSB/g)
    write8(0x37, 0x20);                  // INT_PIN_CFG: latch INT until read
    write8(0x38, 0x00);                  // INT_ENABLE: none for now (polling)
    return true;
  }

  bool read(ImuSample& s) {
    uint8_t b[14];
    wire_->beginTransmission(addr_);
    wire_->write(0x3B);                  // ACCEL_XOUT_H
    if (wire_->endTransmission(false) != 0) return false;
    if (wire_->requestFrom((int)addr_, 14) != 14) return false;
    for (int i = 0; i < 14; i++) b[i] = wire_->read();
    auto w = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
    s.ax = w(0) / 4096.0f;  s.ay = w(2) / 4096.0f;  s.az = w(4) / 4096.0f;
    s.gx = w(8) / 65.5f;    s.gy = w(10) / 65.5f;   s.gz = w(12) / 65.5f;
    s.accMag  = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    s.gyroMag = sqrtf(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
    return true;
  }

  uint8_t whoAmI() const { return whoAmI_; }

 private:
  TwoWire* wire_ = nullptr;
  uint8_t addr_ = MPU_ADDR;
  uint8_t whoAmI_ = 0;

  void write8(uint8_t reg, uint8_t v) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    wire_->write(v);
    wire_->endTransmission();
  }
  uint8_t read8(uint8_t reg) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) return 0xFF;
    if (wire_->requestFrom((int)addr_, 1) != 1) return 0xFF;
    return wire_->read();
  }
};

// ---------------------------------------------------------------------------
//  Fall detector
// ---------------------------------------------------------------------------
class FallDetector {
 public:
  enum State : uint8_t { IDLE, POST_IMPACT };

  // Feed one sample. Returns true exactly once when a fall is confirmed.
  bool update(const ImuSample& s, uint32_t now) {
    const float m = s.accMag;

    // Reference "gravity" direction, updated only while the arm is calm,
    // so the fall itself does not pollute it.
    if (state_ == IDLE && m > 0.85f && m < 1.15f && s.gyroMag < 60.0f) {
      const float a = 0.03f;
      ref_[0] += a * (s.ax / m - ref_[0]);
      ref_[1] += a * (s.ay / m - ref_[1]);
      ref_[2] += a * (s.az / m - ref_[2]);
    }

    // Free-fall phase tracking
    if (m < FF_THRESHOLD_G) {
      if (ffStart_ == 0) ffStart_ = now;
      if (now - ffStart_ >= FF_MIN_MS) lastFreefall_ = now;
    } else {
      ffStart_ = 0;
    }

    if (state_ == IDLE) {
      if (m > IMPACT_G) {
        bool hadFreefall = lastFreefall_ != 0 && (now - lastFreefall_) <= FF_TO_IMPACT_MS;
        if (hadFreefall || m > STRONG_IMPACT_G) {
          state_ = POST_IMPACT;
          impactAt_ = now;
          peak_ = m;
          lastHadFreefall = hadFreefall;
          pre_[0] = ref_[0]; pre_[1] = ref_[1]; pre_[2] = ref_[2];
          total_ = still_ = 0;
          sum_[0] = sum_[1] = sum_[2] = 0;
        }
      }
      return false;
    }

    // ---- POST_IMPACT ----
    uint32_t dt = now - impactAt_;
    if (dt < SETTLE_MS) {
      if (m > peak_) peak_ = m;
      return false;
    }
    if (dt < SETTLE_MS + STILL_WINDOW_MS) {
      total_++;
      if (fabsf(m - 1.0f) < STILL_ACC_DEV_G && s.gyroMag < STILL_GYRO_DPS) still_++;
      if (m > 0.3f) { sum_[0] += s.ax / m; sum_[1] += s.ay / m; sum_[2] += s.az / m; }
      return false;
    }

    // Window finished: decide
    state_ = IDLE;
    lastFreefall_ = 0;
    lastPeakG = peak_;
    lastStillFrac = total_ ? (float)still_ / total_ : 0;
    lastAngleDeg = angleBetween(pre_, sum_);
    bool still = lastStillFrac >= STILL_FRACTION;
    bool turned = !REQUIRE_ORIENT_CHANGE || lastAngleDeg >= ORIENT_MIN_DEG;
    lastConfirmed = still && turned;
    lastEventAt = now;
    eventCount++;
    return lastConfirmed;
  }

  bool busy() const { return state_ != IDLE; }

  // Diagnostics of the most recent candidate event
  float lastPeakG = 0, lastStillFrac = 0, lastAngleDeg = 0;
  bool lastHadFreefall = false, lastConfirmed = false;
  uint32_t lastEventAt = 0, eventCount = 0;

 private:
  State state_ = IDLE;
  float ref_[3] = {0, 0, 1};
  float pre_[3] = {0, 0, 1};
  float sum_[3] = {0, 0, 0};
  uint32_t ffStart_ = 0, lastFreefall_ = 0, impactAt_ = 0;
  uint32_t total_ = 0, still_ = 0;
  float peak_ = 0;

  static float angleBetween(const float* a, const float* b) {
    float la = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float lb = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    if (la < 1e-3f || lb < 1e-3f) return 0;
    float c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (la * lb);
    c = constrain(c, -1.0f, 1.0f);
    return acosf(c) * 57.29578f;
  }
};
