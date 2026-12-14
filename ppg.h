#pragma once
// =====================================================================
//  PPG PROCESSING (MAX30102)
// =====================================================================

// one optical channel: removes the steady level and breathing, filters noise, flips beats up
struct Channel {
  float dc = 0, alpha = 0;
  bool primed = false;
  Biquad hp, lp1, lp2;
  void begin() {
    hp.setHighPass(HP_CUTOFF_HZ, FS);
    lp1.setLowPass(LP_CUTOFF_HZ, FS);
    lp2.setLowPass(LP_CUTOFF_HZ, FS);
    alpha = 1 - expf(-2 * PI * DC_CUTOFF_HZ / FS);
  }
  void reset() { primed = false; }
  float process(float x) {
    if (!primed) { dc = x; hp.reset(); lp1.reset(); lp2.reset(); primed = true; }
    dc += (x - dc) * alpha;
    float ac = dc - x;
    if (HP_ENABLED) ac = hp.process(ac);
    return lp2.process(lp1.process(ac));
  }
};

Channel irCh, redCh;
RateTracker ppgRate(BPM_WINDOW_BEATS, FS, MIN_INTERVAL, MAX_INTERVAL);

std::array<float, HIST> irHist{}, redHist{};
std::array<bool, HIST>  peakHist{};
size_t filled = 0;

const float PROM_DECAY = powf(0.5f, 1.0f / (PROM_HALF_LIFE_S * FS));
uint32_t n = 0;
float prev1 = 0, prev2 = 0;
float promEnv = 0;
uint32_t lastPeakN = 0;
bool havePeak = false;
uint32_t candN = 0;
float candProm = 0;
bool candValid = false;
float bIrMin = 0, bIrMax = 0, bRedMin = 0, bRedMax = 0;
Rolling piWin(AC_WINDOW_BEATS);
Rolling rWin(AC_WINDOW_BEATS);

void pushHistory(float ir, float red) {
  if (filled < HIST) {
    irHist[filled] = ir; redHist[filled] = red; peakHist[filled] = false;
    filled++;
    return;
  }
  for (int i = 0; i < HIST - 1; i++) {
    irHist[i] = irHist[i + 1]; redHist[i] = redHist[i + 1]; peakHist[i] = peakHist[i + 1];
  }
  irHist[HIST - 1] = ir; redHist[HIST - 1] = red; peakHist[HIST - 1] = false;
}

void registerBeat(uint32_t peakN, float prom, float ampRed, bool measureAmp) {
  if (havePeak) {
    bool ok = ppgRate.accept(peakN - lastPeakN);
    if (ok && measureAmp && prom > 0 && irCh.dc > 0 && redCh.dc > 0) {
      piWin.push(prom / irCh.dc * 100.0f);
      rWin.push((ampRed / redCh.dc) / (prom / irCh.dc));
    }
  }
  promEnv = (promEnv <= 0) ? prom : promEnv + (prom - promEnv) * PROM_SMOOTHING;
  lastPeakN = peakN;
  havePeak = true;
  candValid = false;
  candProm = 0;
}

// returns how many samples back from the newest a beat was found, -1 = none
int ppgOnSample(float yi, float yr) {
  bIrMin = min(bIrMin, yi);  bIrMax = max(bIrMax, yi);
  bRedMin = min(bRedMin, yr); bRedMax = max(bRedMax, yr);
  promEnv *= PROM_DECAY;

  int mark = -1;
  float expected = ppgRate.expected();

  if (prev1 > prev2 && prev1 >= yi) {
    uint32_t peakN = n - 1;
    float prom = prev1 - bIrMin;
    int t = havePeak ? (int)(peakN - lastPeakN) : MAX_INTERVAL;
    if (t >= MIN_INTERVAL) {
      float frac = PEAK_FRACTION;
      if (expected > 0 && havePeak) {
        float phase = t / expected;
        if (phase < 1 - RHYTHM_TOLERANCE)       frac = PEAK_FRACTION_EARLY;
        else if (phase <= 1 + RHYTHM_TOLERANCE) frac = PEAK_FRACTION_EXPECTED;
      }
      if (prom > MIN_PROMINENCE && prom > frac * promEnv) {
        registerBeat(peakN, prom, bRedMax - bRedMin, true);
        bIrMin = bIrMax = yi;
        bRedMin = bRedMax = yr;
        mark = 1;
      } else if (expected > 0 && prom > MIN_PROMINENCE
                 && prom > SEARCHBACK_FRACTION * promEnv && prom > candProm) {
        candN = peakN; candProm = prom; candValid = true;
      }
    }
  }

  if (mark < 0 && candValid && havePeak && expected > 0
      && (n - lastPeakN) > SEARCHBACK_AFTER * expected) {
    int offset = (int)(n - candN);
    registerBeat(candN, candProm, 0, false);
    int from = max(0, (int)filled - 1 - offset);
    bIrMin = bIrMax = irHist[from];
    bRedMin = bRedMax = redHist[from];
    for (size_t i = from; i < filled; i++) {
      bIrMin = min(bIrMin, irHist[i]);   bIrMax = max(bIrMax, irHist[i]);
      bRedMin = min(bRedMin, redHist[i]); bRedMax = max(bRedMax, redHist[i]);
    }
    mark = offset;
  }

  prev2 = prev1; prev1 = yi;
  n++;
  return mark;
}

void ppgReset() {
  irCh.reset(); redCh.reset();
  filled = 0;
  prev1 = prev2 = 0;
  promEnv = 0;
  bIrMin = bIrMax = bRedMin = bRedMax = 0;
  havePeak = false; candValid = false; candProm = 0;
  ppgRate.clear(); piWin.clear(); rWin.clear();
}
