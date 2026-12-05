// SPDX-License-Identifier: GPL-2.0-or-later
// FallWatch - Copyright (C) 2026 TECHBUDDY-1270
//
// This program is free software; you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation; either version 2 of the License, or (at your option)
// any later version. It is distributed WITHOUT ANY WARRANTY; see the file
// LICENSE for details.

// ============================================================================
//  Small helpers: button, vibration motor, breadcrumb trail, line clipping
// ============================================================================
#pragma once
#include <Arduino.h>
#include <math.h>

// ---------------------------------------------------------------------------
//  One push button to GND. SHORT on release, LONG at 0.8 s, VERY_LONG at 3 s.
// ---------------------------------------------------------------------------
class Button {
 public:
  enum Event : uint8_t { NONE, SHORT, LONG, VERY_LONG };

  void begin(uint8_t pin) { pin_ = pin; pinMode(pin_, INPUT_PULLUP); }

  Event poll(uint32_t now) {
    bool raw = digitalRead(pin_) == LOW;
    if (raw != raw_) { raw_ = raw; changedAt_ = now; }
    if (now - changedAt_ < 25) return NONE;               // debounce

    if (raw_ && !down_) {                                  // pressed
      down_ = true; pressedAt_ = now; longSent_ = veryLongSent_ = false;
    } else if (!raw_ && down_) {                           // released
      down_ = false;
      if (!longSent_) return SHORT;
    }
    if (down_) {
      uint32_t held = now - pressedAt_;
      if (!longSent_ && held >= 800)      { longSent_ = true;     return LONG; }
      if (!veryLongSent_ && held >= 3000) { veryLongSent_ = true; return VERY_LONG; }
    }
    return NONE;
  }

  bool isDown() const { return down_; }
  uint32_t heldMs(uint32_t now) const { return down_ ? now - pressedAt_ : 0; }

 private:
  uint8_t pin_ = 0;
  bool raw_ = false, down_ = false, longSent_ = false, veryLongSent_ = false;
  uint32_t changedAt_ = 0, pressedAt_ = 0;
};

// ---------------------------------------------------------------------------
//  Vibration motor through a transistor. Non-blocking pulse trains.
// ---------------------------------------------------------------------------
class Vibration {
 public:
  void begin(uint8_t pin) { pin_ = pin; pinMode(pin_, OUTPUT); digitalWrite(pin_, LOW); }

  void pulse(uint16_t onMs, uint8_t count = 1, uint16_t offMs = 150) {
    onMs_ = onMs; offMs_ = offMs; left_ = count;
    if (left_) start(millis());
  }
  void stop() { left_ = 0; on_ = false; digitalWrite(pin_, LOW); }
  bool busy() const { return on_ || left_ > 0; }

  void update(uint32_t now) {
    if (on_ && now - t_ >= onMs_) {
      on_ = false; digitalWrite(pin_, LOW); t_ = now;
    } else if (!on_ && left_ > 0 && now - t_ >= offMs_) {
      start(now);
    }
  }

 private:
  uint8_t pin_ = 0, left_ = 0;
  uint16_t onMs_ = 0, offMs_ = 0;
  bool on_ = false;
  uint32_t t_ = 0;
  void start(uint32_t now) { on_ = true; left_--; t_ = now; digitalWrite(pin_, HIGH); }
};

// ---------------------------------------------------------------------------
//  Breadcrumb trail in local metres (ring buffer)
// ---------------------------------------------------------------------------
template <int N>
class Breadcrumbs {
 public:
  void add(float x, float y, float spacing) {
    if (count_ > 0) {
      int last = (head_ + N - 1) % N;
      float dx = x - xs_[last], dy = y - ys_[last];
      if (dx * dx + dy * dy < spacing * spacing) return;
    }
    xs_[head_] = (int16_t)constrain(x, -32000.0f, 32000.0f);
    ys_[head_] = (int16_t)constrain(y, -32000.0f, 32000.0f);
    head_ = (head_ + 1) % N;
    if (count_ < N) count_++;
  }
  int count() const { return count_; }
  // i = 0 is the oldest point
  void get(int i, float& x, float& y) const {
    int idx = (head_ + N - count_ + i) % N;
    x = xs_[idx]; y = ys_[idx];
  }

 private:
  int16_t xs_[N], ys_[N];
  int head_ = 0, count_ = 0;
};

// ---------------------------------------------------------------------------
//  Cohen-Sutherland line clipping to [x0,x1] x [y0,y1].
//  Keeps drawLine() from looping over thousands of off-screen pixels.
// ---------------------------------------------------------------------------
inline uint8_t outCode(float x, float y, float x0, float y0, float x1, float y1) {
  uint8_t c = 0;
  if (x < x0) c |= 1; else if (x > x1) c |= 2;
  if (y < y0) c |= 4; else if (y > y1) c |= 8;
  return c;
}

inline bool clipLine(float& ax, float& ay, float& bx, float& by,
                     float x0, float y0, float x1, float y1) {
  uint8_t ca = outCode(ax, ay, x0, y0, x1, y1);
  uint8_t cb = outCode(bx, by, x0, y0, x1, y1);
  for (int iter = 0; iter < 8; iter++) {
    if (!(ca | cb)) return true;          // both inside
    if (ca & cb) return false;            // both on the same outside side
    uint8_t c = ca ? ca : cb;
    float x = 0, y = 0;
    if (c & 8)      { x = ax + (bx - ax) * (y1 - ay) / (by - ay); y = y1; }
    else if (c & 4) { x = ax + (bx - ax) * (y0 - ay) / (by - ay); y = y0; }
    else if (c & 2) { y = ay + (by - ay) * (x1 - ax) / (bx - ax); x = x1; }
    else            { y = ay + (by - ay) * (x0 - ax) / (bx - ax); x = x0; }
    if (c == ca) { ax = x; ay = y; ca = outCode(ax, ay, x0, y0, x1, y1); }
    else         { bx = x; by = y; cb = outCode(bx, by, x0, y0, x1, y1); }
  }
  return false;
}

inline float wrap360(float a) {
  while (a < 0) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

inline void formatDistance(float m, char* buf, size_t len) {
  if (m < 1000) snprintf(buf, len, "%dm", (int)(m + 0.5f));
  else if (m < 10000) snprintf(buf, len, "%.2fkm", m / 1000.0f);
  else snprintf(buf, len, "%.1fkm", m / 1000.0f);
}
