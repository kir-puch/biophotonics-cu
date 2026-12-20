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

  // display filters come from the CONFIG page settings; detection filters are fixed
  void setDisplayFilters() {
    hp.setHighPass(cfg(S_HP), ECG_FS);
    notch.setNotch(cfg(S_MAINS), ECG_FS, NOTCH_Q);
    lp.setLowPass(cfg(S_LP), ECG_FS);
    hp.reset(); notch.reset(); lp.reset();
  }

  void begin() {
    setDisplayFilters();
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
    if (cfgOn(S_NOTCH)) d = notch.process(d);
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
uint32_t lastRAbs = 0;                 // sample number of the last accepted R spike
float spikeAmp = 0;                    // typical height of recent accepted R spikes
const float SPIKE_AMP_DECAY = powf(0.5f, 1.0f / (SPIKE_AMP_HALF_LIFE_S * ECG_FS));

void pushEcg(float v) {
  if (ecgFilled < ECG_HIST) {
    ecgHist[ecgFilled] = v; ecgPeak[ecgFilled] = false;
    ecgFilled++;
    return;
  }
  for (int i = 0; i < ECG_HIST - 1; i++) { ecgHist[i] = ecgHist[i + 1]; ecgPeak[i] = ecgPeak[i + 1]; }
  ecgHist[ECG_HIST - 1] = v; ecgPeak[ECG_HIST - 1] = false;
}

// Find the R spike behind an energy peak and check it's a real one.
// offset = samples back from the newest. Returns the spike's history index, or -1 if rejected.
int findSpike(int offset) {
  int idx = (int)ecgFilled - 1 - offset;
  if (idx < 0) return -1;
  int best = idx;                                  // biggest swing shortly before the energy peak
  for (int i = max(0, idx - ECG_R_SEARCH); i <= idx; i++)
    if (fabsf(ecgHist[i]) > fabsf(ecgHist[best])) best = i;
  // same spike as last time? (a T wave's energy can make the search land on the previous R)
  uint32_t absBest = en - (uint32_t)((int)ecgFilled - 1 - best);
  if (haveQrs && (int32_t)(absBest - lastRAbs) < ECG_MIN_INTERVAL) return -1;
  if (!ECG_SPIKE_CHECK) return best;

  float v = ecgHist[best], a = fabsf(v);
  if (spikeAmp > 0 && a < SPIKE_AMP_FRACTION * spikeAmp) return -1;     // too small

  // narrow: SPIKE_SIDE_S before and after, the trace must have dropped well away from the tip
  int before = best - SPIKE_SIDE, after = best + SPIKE_SIDE;
  if (before >= 0 && fabsf(v - ecgHist[before]) < SPIKE_DROP * a) return -1;
  if (after < (int)ecgFilled && fabsf(v - ecgHist[after]) < SPIKE_DROP * a) return -1;
  return best;
}

// returns the history index of a newly accepted R spike, -1 = none
int ecgOnSample(float mwi) {
  int mark = -1;                                   // history index of the accepted R spike
  spikeAmp *= SPIKE_AMP_DECAY;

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
      float frac = cfg(S_THRESH);
      if (expected > 0 && haveQrs && fabsf(t / expected - 1) <= RHYTHM_TOLERANCE)
        frac = min(frac, ECG_THRESH_EXPECTED);
      float thr = npki + frac * (spki - npki);

      int r = (m1 > thr) ? findSpike(1) : -1;      // energy peak is 1 sample back
      if (r >= 0) {                                // a beat with a proper sharp spike
        if (haveQrs) ecgRate.accept(t);
        spki = 0.125f * m1 + 0.875f * spki;
        float a = fabsf(ecgHist[r]);
        spikeAmp = (spikeAmp <= 0) ? a : 0.25f * a + 0.75f * spikeAmp;
        lastRAbs = en - (uint32_t)((int)ecgFilled - 1 - r);
        lastQrsN = peakN;
        haveQrs = true;
        ecgCandValid = false; ecgCandVal = 0;
        mark = r;
      } else if (m1 > thr) {
        // energetic but not a sharp spike (T wave, movement): ignore it completely
      } else {                                     // noise peak
        npki = 0.125f * m1 + 0.875f * npki;
        if (expected > 0 && m1 > 0.5f * thr && m1 > ecgCandVal) {
          ecgCandN = peakN; ecgCandVal = m1; ecgCandValid = true;
        }
      }
    }
  }

  // search-back: overdue beat -> accept the best candidate we saw
  if (ECG_SEARCHBACK && mark < 0 && ecgCandValid && haveQrs && expected > 0
      && (en - lastQrsN) > ECG_SEARCHBACK_AFTER * expected) {
    int r = findSpike((int)(en - ecgCandN));
    if (r >= 0) {
      ecgRate.accept(ecgCandN - lastQrsN);
      spki = 0.25f * ecgCandVal + 0.75f * spki;
      mark = r;
      lastQrsN = ecgCandN;
      lastRAbs = en - (uint32_t)((int)ecgFilled - 1 - r);
    }
    ecgCandValid = false; ecgCandVal = 0;
  }

  m2 = m1; m1 = mwi;
  en++;
  return mark;
}

void ecgReset() {
  ecgProc.reset();
  ecgFilled = 0;
  m1 = m2 = 0;
  spki = npki = 0;
  learned = false; learnMax = 0; learnSum = 0; learnCount = 0;
  haveQrs = false; ecgCandValid = false; ecgCandVal = 0;
  ecgRate.clear();
  spikeAmp = 0;
}
