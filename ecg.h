#pragma once
// =====================================================================
//  ECG PROCESSING (AD8232)
// =====================================================================

struct EcgProc {
  float dc = 0, alpha = 0;
  bool primed = false;
  Biquad hp, notch, lp;          // display path
  Biquad qhp, qlp;               // detection path (5-15 Hz)
  float q1 = 0, q2 = 0;          // previous detection-band values, for the slope
  float buf[ECG_MWI_N];
  int pos = 0;
  float sum = 0;

  void begin() {
    hp.setHighPass(ECG_HP_HZ, ECG_FS);
    notch.setNotch(MAINS_HZ, ECG_FS, NOTCH_Q);
    lp.setLowPass(ECG_LP_HZ, ECG_FS);
    qhp.setHighPass(QRS_LOW_HZ, ECG_FS);
    qlp.setLowPass(QRS_HIGH_HZ, ECG_FS);
    alpha = 1 - expf(-2 * PI * ECG_HP_HZ / ECG_FS);
  }
  void reset() { primed = false; }

  // x = raw ADC value; outputs: disp = cleaned ECG, mwi = beat energy
  void process(float x, float &disp, float &mwi) {
    if (!primed) {
      dc = x; hp.reset(); notch.reset(); lp.reset(); qhp.reset(); qlp.reset();
      q1 = q2 = 0; pos = 0; sum = 0;
      for (int i = 0; i < ECG_MWI_N; i++) buf[i] = 0;
      primed = true;
    }
    dc += (x - dc) * alpha;
    float ac = x - dc;

    float d = hp.process(ac);
    if (ECG_NOTCH_ENABLED) d = notch.process(d);
    disp = lp.process(d);

    float q = qlp.process(qhp.process(ac));
    float slope = q - q2;                 // slope over 2 samples
    q2 = q1; q1 = q;
    float e = slope * slope;              // squared: always positive, emphasises steep parts
    sum += e - buf[pos];                  // moving average over QRS_WINDOW_S
    buf[pos] = e;
    pos = (pos + 1) % ECG_MWI_N;
    mwi = max(0.0f, sum / ECG_MWI_N);
  }
};

EcgProc ecgProc;
RateTracker ecgRate(BPM_WINDOW_BEATS, ECG_FS, ECG_MIN_INTERVAL, ECG_MAX_INTERVAL);

std::array<float, ECG_HIST> ecgHist{};
std::array<bool, ECG_HIST>  ecgPeak{};
size_t ecgFilled = 0;

uint32_t en = 0;                       // ECG sample counter (4 ms per sample)
float m1 = 0, m2 = 0;                  // previous two energy values
float spki = 0, npki = 0;              // running signal / noise peak levels
bool learned = false;
float learnMax = 0, learnSum = 0;
int learnCount = 0;
uint32_t lastQrsN = 0;
bool haveQrs = false;
uint32_t ecgCandN = 0;
float ecgCandVal = 0;
bool ecgCandValid = false;

void pushEcg(float v) {
  if (ecgFilled < ECG_HIST) {
    ecgHist[ecgFilled] = v; ecgPeak[ecgFilled] = false;
    ecgFilled++;
    return;
  }
  for (int i = 0; i < ECG_HIST - 1; i++) { ecgHist[i] = ecgHist[i + 1]; ecgPeak[i] = ecgPeak[i + 1]; }
  ecgHist[ECG_HIST - 1] = v; ecgPeak[ECG_HIST - 1] = false;
}

// returns how many samples back from the newest an energy peak (= beat) was found, -1 = none
int ecgOnSample(float mwi) {
  int mark = -1;

  if (!learned) {                                  // first seconds: learn typical levels
    learnMax = max(learnMax, mwi);
    learnSum += mwi;
    if (++learnCount >= ECG_LEARN_N) {
      spki = 0.33f * learnMax;
      npki = 0.5f * learnSum / learnCount;
      learned = true;
    }
    m2 = m1; m1 = mwi; en++;
    return -1;
  }

  float expected = ecgRate.expected();

  if (m1 > m2 && m1 >= mwi) {                      // previous sample was a local maximum
    uint32_t peakN = en - 1;
    int t = haveQrs ? (int)(peakN - lastQrsN) : ECG_MAX_INTERVAL;
    if (t >= ECG_MIN_INTERVAL) {
      float frac = ECG_THRESH_FRACTION;
      if (expected > 0 && haveQrs && fabsf(t / expected - 1) <= RHYTHM_TOLERANCE)
        frac = ECG_THRESH_EXPECTED;
      float thr = npki + frac * (spki - npki);

      if (m1 > thr) {                              // a beat
        if (haveQrs) ecgRate.accept(t);
        spki = 0.125f * m1 + 0.875f * spki;
        lastQrsN = peakN;
        haveQrs = true;
        ecgCandValid = false; ecgCandVal = 0;
        mark = 1;
      } else {                                     // noise peak
        npki = 0.125f * m1 + 0.875f * npki;
        if (expected > 0 && m1 > 0.5f * thr && m1 > ecgCandVal) {
          ecgCandN = peakN; ecgCandVal = m1; ecgCandValid = true;
        }
      }
    }
  }

  // search-back: overdue beat -> accept the best candidate we saw
  if (mark < 0 && ecgCandValid && haveQrs && expected > 0
      && (en - lastQrsN) > ECG_SEARCHBACK_AFTER * expected) {
    ecgRate.accept(ecgCandN - lastQrsN);
    spki = 0.25f * ecgCandVal + 0.75f * spki;
    mark = (int)(en - ecgCandN);
    lastQrsN = ecgCandN;
    ecgCandValid = false; ecgCandVal = 0;
  }

  m2 = m1; m1 = mwi;
  en++;
  return mark;
}

// put the marker on the actual R spike: the biggest swing shortly before the energy peak
void markRPeak(int offset) {
  int idx = (int)ecgFilled - 1 - offset;
  if (idx < 0) return;
  int best = idx;
  for (int i = max(0, idx - ECG_R_SEARCH); i <= idx; i++)
    if (fabsf(ecgHist[i]) > fabsf(ecgHist[best])) best = i;
  ecgPeak[best] = true;
}

void ecgReset() {
  ecgProc.reset();
  ecgFilled = 0;
  m1 = m2 = 0;
  spki = npki = 0;
  learned = false; learnMax = 0; learnSum = 0; learnCount = 0;
  haveQrs = false; ecgCandValid = false; ecgCandVal = 0;
  ecgRate.clear();
}
