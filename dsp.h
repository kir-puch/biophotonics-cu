#pragma once
// =====================================================================
//  SIGNAL PROCESSING BUILDING BLOCKS
// =====================================================================

// fixed-size rolling window with a median
struct Rolling {
  float v[MAX_WINDOW];
  int count = 0, cap;
  explicit Rolling(int c) : cap(min(c, MAX_WINDOW)) {}
  void push(float x) {
    if (count < cap) { v[count++] = x; return; }
    for (int i = 0; i < cap - 1; i++) v[i] = v[i + 1];
    v[cap - 1] = x;
  }
  float median() const {
    float t[MAX_WINDOW];
    for (int i = 0; i < count; i++) t[i] = v[i];
    std::nth_element(t, t + count / 2, t + count);
    return t[count / 2];
  }
  void clear() { count = 0; }
};

// beat intervals -> BPM, with outlier rejection; one per signal type
struct RateTracker {
  Rolling iv;
  float fs;
  int minI, maxI, rej = 0;
  float bpm = 0;
  RateTracker(int window, float fs_, int mn, int mx) : iv(window), fs(fs_), minI(mn), maxI(mx) {}
  float expected() const { return iv.count >= MIN_BEATS_TO_SHOW ? iv.median() : 0; }
  bool accept(int x) {
    if (x < minI || x > maxI) return false;
    if (iv.count >= MIN_BEATS_TO_SHOW) {
      float med = iv.median();
      if (fabsf(x - med) > OUTLIER_TOLERANCE * med) {
        if (++rej >= OUTLIER_RESET) { iv.clear(); bpm = 0; rej = 0; }
        return false;
      }
    }
    rej = 0;
    iv.push(x);
    if (iv.count >= MIN_BEATS_TO_SHOW) bpm = 60.0f * fs / iv.median();
    return true;
  }
  float rmssdMs() const {                  // beat-to-beat variability
    if (iv.count < 3) return 0;
    float s = 0;
    for (int i = 1; i < iv.count; i++) { float d = iv.v[i] - iv.v[i - 1]; s += d * d; }
    return sqrtf(s / (iv.count - 1)) * 1000.0f / fs;
  }
  void clear() { iv.clear(); rej = 0; bpm = 0; }
};

// one second-order filter stage ("biquad")
struct Biquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  float process(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  void reset() { z1 = z2 = 0; }
  void setLowPass(float fc, float fs, float q = 0.7071f) {
    float w0 = 2 * PI * fc / fs, cw = cosf(w0), alpha = sinf(w0) / (2 * q), a0 = 1 + alpha;
    b0 = (1 - cw) / 2 / a0; b1 = (1 - cw) / a0; b2 = b0;
    a1 = -2 * cw / a0;      a2 = (1 - alpha) / a0;
  }
  void setHighPass(float fc, float fs, float q = 0.7071f) {
    float w0 = 2 * PI * fc / fs, cw = cosf(w0), alpha = sinf(w0) / (2 * q), a0 = 1 + alpha;
    b0 = (1 + cw) / 2 / a0; b1 = -(1 + cw) / a0; b2 = b0;
    a1 = -2 * cw / a0;      a2 = (1 - alpha) / a0;
  }
  void setNotch(float fc, float fs, float q) {
    float w0 = 2 * PI * fc / fs, cw = cosf(w0), alpha = sinf(w0) / (2 * q), a0 = 1 + alpha;
    b0 = 1 / a0; b1 = -2 * cw / a0; b2 = b0;
    a1 = -2 * cw / a0; a2 = (1 - alpha) / a0;
  }
};
