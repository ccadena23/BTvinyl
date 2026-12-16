#pragma once
// Signal-processing helpers. Plain C++ with no Arduino/ESP headers,
// so the same code can be tested on a PC.
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace dsp {

constexpr float kPi = 3.14159265358979f;

struct Frame16 {
  int16_t l = 0, r = 0;
};

// ---------------------------------------------------------------------
// Median of the last three samples. Removes single-sample ADC spikes.
// ---------------------------------------------------------------------
struct Median3 {
  int a = 0, b = 0, c = 0;
  bool primed = false;
  int push(int x) {
    if (!primed) { a = b = c = x; primed = true; }
    a = b; b = c; c = x;
    int lo = a < b ? a : b;
    int hi = a < b ? b : a;
    return c < lo ? lo : (c > hi ? hi : c);
  }
};

// ---------------------------------------------------------------------
// Slow average of the signal, subtracted to remove the 1.65 V bias.
// ---------------------------------------------------------------------
struct DcBlocker {
  float dc = 0, coeff = 0.001f;
  bool primed = false;
  void setup(float fs, float fc) { coeff = 2.0f * kPi * fc / fs; }
  float process(float x) {
    if (!primed) { dc = x; primed = true; }
    dc += (x - dc) * coeff;
    return x - dc;
  }
};

// ---------------------------------------------------------------------
// Second-order low-pass (Butterworth). fc <= 0 turns it off.
// ---------------------------------------------------------------------
struct Biquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  void lowpass(float fs, float fc) {
    if (fc <= 0 || fc >= 0.45f * fs) { b0 = 1; b1 = b2 = a1 = a2 = 0; return; }
    const float q = 0.70710678f;
    float w0 = 2.0f * kPi * fc / fs;
    float c = cosf(w0), alpha = sinf(w0) / (2.0f * q);
    float a0 = 1.0f + alpha;
    b0 = (1.0f - c) * 0.5f / a0;
    b1 = (1.0f - c) / a0;
    b2 = b0;
    a1 = -2.0f * c / a0;
    a2 = (1.0f - alpha) / a0;
  }
  float process(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

// ---------------------------------------------------------------------
// Lock-free queue of stereo frames: one writer task, one reader task.
// N must be a power of two.
// ---------------------------------------------------------------------
template <size_t N>
class FrameRing {
  static_assert((N & (N - 1)) == 0, "N must be a power of two");

 public:
  bool push(Frame16 f) {  // writer only; false if full
    uint32_t h = head_.load(std::memory_order_relaxed);
    uint32_t t = tail_.load(std::memory_order_acquire);
    if (h - t >= N) return false;
    buf_[h & (N - 1)] = f;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }
  bool pop(Frame16 &f) {  // reader only; false if empty
    uint32_t t = tail_.load(std::memory_order_relaxed);
    uint32_t h = head_.load(std::memory_order_acquire);
    if (h == t) return false;
    f = buf_[t & (N - 1)];
    tail_.store(t + 1, std::memory_order_release);
    return true;
  }
  uint32_t size() const {
    return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire);
  }
  void drop(uint32_t n) {  // reader only: discard the oldest n frames
    uint32_t s = size();
    if (n > s) n = s;
    tail_.store(tail_.load(std::memory_order_relaxed) + n, std::memory_order_release);
  }

 private:
  Frame16 buf_[N];
  std::atomic<uint32_t> head_{0}, tail_{0};
};

// ---------------------------------------------------------------------
// Reads frames out of the ring at a very slightly adjusted speed, so the
// ring stays about `target` frames full. The ADC clock and the Bluetooth
// clock never match exactly; without this the buffer would eventually run
// dry (a click) or overflow (a skip). Smooth cubic interpolation means the
// speed change causes no glitches.
// ---------------------------------------------------------------------
template <size_t N>
class DriftResampler {
 public:
  uint32_t underruns = 0;  // frames where the ring was empty
  uint32_t flushes = 0;    // times a backlog was discarded
  float ratePpm = 0;       // current speed correction

  DriftResampler(FrameRing<N> &ring, uint32_t target) : ring_(ring), target_(target) {
    fillAvg_ = (float)target;
  }

  void render(Frame16 *out, int count) {
    // The buffer must hold at least one request plus some slack; grow the
    // target if a larger request ever shows up.
    uint32_t need = 2 * (uint32_t)count + 256;
    uint32_t cap = (uint32_t)N - kFlushMargin - 64;
    if (need > cap) need = cap;
    if (need > target_) target_ = need;

    uint32_t fill = ring_.size();

    if (!started_) {  // wait until the buffer has filled up once
      if (fill < target_) {
        for (int i = 0; i < count; i++) out[i] = Frame16();
        return;
      }
      for (int i = 0; i < 4; i++) {
        Frame16 f;
        ring_.pop(f);
        win_[i][0] = f.l;
        win_[i][1] = f.r;
        last_ = f;
      }
      pos_ = 0;
      started_ = true;
      fill = ring_.size();
      if (fill > target_) { ring_.drop(fill - target_); fill = target_; }  // start from silence, so free to trim
      fillAvg_ = (float)target_;
    }

    if (fill > target_ + kFlushMargin) {  // stale backlog (e.g. after a stall)
      ring_.drop(fill - target_);
      fill = target_;
      fillAvg_ = (float)target_;
      flushes++;
    }

    // Smooth the fill level (it jumps around by a chunk at a time), then
    // turn the error into a tiny speed change.
    float alpha = (float)count / (kFs * kSmoothSeconds);
    if (alpha > 1) alpha = 1;
    fillAvg_ += ((float)fill - fillAvg_) * alpha;
    float adj = (fillAvg_ - (float)target_) * kGain;
    if (adj > kMaxAdj) adj = kMaxAdj;
    if (adj < -kMaxAdj) adj = -kMaxAdj;
    float step = 1.0f + adj;
    ratePpm = adj * 1e6f;

    for (int i = 0; i < count; i++) {
      while (pos_ >= 1.0f) {
        pos_ -= 1.0f;
        Frame16 f;
        if (!ring_.pop(f)) { underruns++; f = last_; }  // hold, never zero
        for (int k = 0; k < 3; k++) { win_[k][0] = win_[k + 1][0]; win_[k][1] = win_[k + 1][1]; }
        win_[3][0] = f.l;
        win_[3][1] = f.r;
        last_ = f;
      }
      out[i].l = toInt16(cubic(0, pos_));
      out[i].r = toInt16(cubic(1, pos_));
      pos_ += step;
    }
  }

 private:
  static constexpr float kFs = 44100.0f;
  static constexpr float kSmoothSeconds = 1.0f;
  static constexpr float kGain = 4e-6f;     // speed change per frame of error
  static constexpr float kMaxAdj = 0.004f;  // never change speed more than 0.4%
  static constexpr uint32_t kFlushMargin = 1500;

  // Catmull-Rom interpolation between win_[1] and win_[2]
  float cubic(int ch, float t) const {
    float p0 = win_[0][ch], p1 = win_[1][ch], p2 = win_[2][ch], p3 = win_[3][ch];
    return p1 + 0.5f * t * (p2 - p0 + t * (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3 +
                                           t * (3.0f * (p1 - p2) + p3 - p0)));
  }
  static int16_t toInt16(float v) {
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lrintf(v);
  }

  FrameRing<N> &ring_;
  uint32_t target_;
  float win_[4][2] = {};
  float pos_ = 0, fillAvg_;
  Frame16 last_;
  bool started_ = false;
};

}  // namespace dsp
