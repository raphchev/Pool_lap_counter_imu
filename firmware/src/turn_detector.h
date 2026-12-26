// On-board turn detection. Same method and settings as tools/turns.py, fed one sample at a
// time: keep the two in step. No Arduino dependencies, so it also builds on a PC.
//
// A turn is only confirmed once its rotation has left the 3 s window, about 2 s after the
// swimmer has turned, because the axis is judged over the whole stretch above MIN_ANGLE.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

class TurnDetector {
 public:
  static constexpr int WINDOW = 149;            // samples: 3 s at the IMU's real 49.75 Hz
  static constexpr float COS_HALF_ANGLE = 0.34202014f;  // cos(140 deg / 2)
  static constexpr float MIN_VERTICAL = 0.7f;   // |cos| between rotation axis and gravity
  static constexpr float MIN_GAP_S = 5.0f;      // between two turns
  static constexpr int GRAVITY_HALF = 12;       // gravity is averaged over 2 * 12 + 1 samples

  void reset() { *this = TurnDetector(); }
  uint8_t turns() const { return turns_; }

  // Raw sample ax ay az gx gy gz (+-2000 dps), time in seconds. True when a turn is confirmed.
  bool add(const int16_t s[6], float t) {
    float dt = n_ ? t - lastT_ : 0;
    lastT_ = t;
    if (dt > 0.1f) dt = 0.1f;

    // Chain this sample's small rotation onto the orientation so far.
    const float k = 2000.0f / 32768 * float(M_PI) / 180 * dt / 2;
    float x = s[3] * k, y = s[4] * k, z = s[5] * k;
    float h2 = x * x + y * y + z * z;             // half angle squared, below 0.4
    float sinc = 1 - h2 / 6 * (1 - h2 / 20);      // sin(h) / h
    Quat r = {1 - h2 / 2 * (1 - h2 / 12), x * sinc, y * sinc, z * sinc};
    q_ = mul(q_, r);
    float fix = 1.5f - 0.5f * (q_.w * q_.w + q_.x * q_.x + q_.y * q_.y + q_.z * q_.z);
    q_ = {q_.w * fix, q_.x * fix, q_.y * fix, q_.z * fix};

    quat_[n_ % RING] = q_;
    memcpy(acc_[n_ % RING], s, sizeof acc_[0]);
    int32_t start = int32_t(n_++) - WINDOW;
    if (start < 0) return false;

    // Gravity direction around the start of the window.
    if (start == 0) {
      for (int i = 0; i <= GRAVITY_HALF; i++) addGravity(i, 1);
    } else {
      addGravity(start + GRAVITY_HALF, 1);
      if (start > GRAVITY_HALF) addGravity(start - GRAVITY_HALF - 1, -1);
    }

    // Net rotation over the window, in the IMU's frame at its start.
    const Quat &a = quat_[start % RING];
    Quat net = mul({a.w, -a.x, -a.y, -a.z}, q_);
    if (fabsf(net.w) <= COS_HALF_ANGLE) {
      float gx = grav_[0], gy = grav_[1], gz = grav_[2];
      float dot = net.x * gx + net.y * gy + net.z * gz;
      float v2 = net.x * net.x + net.y * net.y + net.z * net.z;
      float g2 = gx * gx + gy * gy + gz * gz;
      if (!inside_) { inside_ = true; enterT_ = t; total_ = vertical_ = 0; }
      total_++;
      if (dot * dot >= MIN_VERTICAL * MIN_VERTICAL * v2 * g2) vertical_++;
      exitT_ = t;
      return false;
    }
    return finish();
  }

  // Close the current stretch. Also call it when a recording ends.
  bool finish() {
    if (!inside_) return false;
    inside_ = false;
    float mid = (enterT_ + exitT_) / 2;
    if (2 * vertical_ < total_ || (turns_ && mid - lastTurnT_ < MIN_GAP_S)) return false;
    lastTurnT_ = mid;
    if (turns_ < 254) turns_++;  // 255 marks "not recorded" in the file
    return true;
  }

 private:
  struct Quat { float w, x, y, z; };
  static constexpr int RING = WINDOW + GRAVITY_HALF + 2;

  static Quat mul(const Quat &a, const Quat &b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
  }
  void addGravity(int32_t i, int sign) {
    for (int j = 0; j < 3; j++) grav_[j] += sign * acc_[i % RING][j];
  }

  Quat q_ = {1, 0, 0, 0};
  Quat quat_[RING] = {};
  int16_t acc_[RING][3] = {};
  int32_t grav_[3] = {};
  uint32_t n_ = 0;
  uint32_t total_ = 0, vertical_ = 0;
  float lastT_ = 0, enterT_ = 0, exitT_ = 0, lastTurnT_ = 0;
  bool inside_ = false;
  uint8_t turns_ = 0;
};
