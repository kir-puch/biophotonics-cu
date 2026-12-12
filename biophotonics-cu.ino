#include <Wire.h>
#include "MAX30105.h"
#include <Arduino_GFX_Library.h>
#include <pico/util/queue.h>
#include <array>
#include <algorithm>

// =====================================================================
//  ADJUSTABLE PARAMETERS
// =====================================================================

// --- sensor (MAX30102) ---
constexpr uint8_t LED_START_CURRENT = 0x1F;   // 0..255, 0.2 mA per step (0x1F = ~6 mA)
constexpr int     SAMPLE_AVERAGE    = 4;      // 1,2,4,8,16,32: readings averaged per output sample
constexpr int     SENSOR_RATE       = 400;    // internal rate: 50,100,200,400,800,1000,1600,3200
                                              // (max 400 with 411 us pulses in red+IR mode)
constexpr int     PULSE_WIDTH       = 411;    // 69,118,215,411 us: longer = more light, more resolution
constexpr int     ADC_RANGE         = 16384;  // 2048,4096,8192,16384 nA: bigger = more headroom
constexpr float   FS = (float)SENSOR_RATE / SAMPLE_AVERAGE;   // samples/s we get (derived: 100)

// --- automatic LED current ---
constexpr bool     AGC_ENABLED   = true;
constexpr uint32_t AGC_TARGET_LO = 60'000;    // raise LED current if the raw level is below this
constexpr uint32_t AGC_TARGET_HI = 190'000;   // lower it if above this (max is 262143)
constexpr uint8_t  AGC_MIN       = 0x02;
constexpr uint8_t  AGC_MAX       = 0xC0;
constexpr float    AGC_PERIOD_S  = 0.5f;

// --- signal checks ---
constexpr uint32_t FINGER_THRESHOLD = 10'000;    // raw IR below this = nothing on the sensor
constexpr uint32_t SATURATED        = 262'000;   // raw at or above this = clipped

// --- filters ---
constexpr float DC_CUTOFF_HZ = 0.5f;   // steady level: running average, also used for PI/SpO2
constexpr bool  HP_ENABLED   = true;   // extra steeper high-pass: removes breathing wobble
constexpr float HP_CUTOFF_HZ = 0.5f;   // (makes PI read ~10-20% low at slow heart rates)
constexpr float LP_CUTOFF_HZ = 4.0f;   // faster changes are noise (4 Hz = 240 bpm)

// --- beat detection ---
constexpr float MIN_BPM = 30;
constexpr float MAX_BPM = 180;                 // also the minimum time between beats
constexpr float MIN_PROMINENCE = 10.0f;        // a beat must rise at least this much above its trough
constexpr float PEAK_FRACTION          = 0.5f; // normal: share of typical beat height needed
constexpr float PEAK_FRACTION_EXPECTED = 0.3f; // inside the predicted window: easier
constexpr float PEAK_FRACTION_EARLY    = 0.7f; // well before the window: harder (avoids double counts)
constexpr float RHYTHM_TOLERANCE       = 0.25f;// predicted window = expected interval +-25%
constexpr float SEARCHBACK_AFTER       = 1.5f; // no beat by 1.5x expected -> take best candidate
constexpr float SEARCHBACK_FRACTION    = 0.25f;// candidate must reach this share of typical height
constexpr float PROM_SMOOTHING         = 0.2f; // how quickly "typical beat height" follows new beats
constexpr float PROM_HALF_LIFE_S       = 3.0f; // typical height fades this fast when beats stop

// --- averaging ---
constexpr int   BPM_WINDOW_BEATS  = 8;     // BPM = median of this many recent intervals (max 16)
constexpr int   AC_WINDOW_BEATS   = 8;     // PI and SpO2 = median over this many recent beats (max 16)
constexpr int   MIN_BEATS_TO_SHOW = 3;
constexpr float OUTLIER_TOLERANCE = 0.4f;  // reject intervals >40% away from the median
constexpr int   OUTLIER_RESET     = 3;     // this many rejections in a row = rhythm changed, restart

// --- SpO2 (uncalibrated!) ---
constexpr bool  SHOW_SPO2 = true;
constexpr float SPO2_A = 110.0f;           // SpO2 = A - B * R. Replace after calibrating
constexpr float SPO2_B = 25.0f;

// --- display ---
constexpr long  SPI_SPEED        = 75'000'000;
constexpr int   ROTATION         = 3;      // 1 or 3 for landscape
constexpr float GRAPH_SECONDS    = 2.4f;
constexpr int   GRAPH_FRAME_MS   = 40;     // ~25 fps
constexpr int   HEADER_UPDATE_MS = 250;
constexpr float MIN_TRACE_RANGE  = 20.0f;
constexpr int   BRIGHTNESS_STEPS = 16;
constexpr int   MIN_BRIGHTNESS   = 40;

// --- derived: don't edit ---
constexpr int HIST         = (int)(GRAPH_SECONDS * FS);
constexpr int MIN_INTERVAL = (int)(FS * 60 / MAX_BPM);
constexpr int MAX_INTERVAL = (int)(FS * 60 / MIN_BPM);
constexpr int AGC_PERIOD   = (int)(AGC_PERIOD_S * FS);
constexpr int MAX_WINDOW   = 16;

// =====================================================================
//  PINS AND LAYOUT
// =====================================================================
#define TFT_SCK  10
#define TFT_MOSI 11
#define TFT_MISO 12
#define TFT_CS   13
#define TFT_DC   14   // LCD_RS on the board
#define TFT_RST  15
#define TFT_BL   9    // LED
#define POT_PIN  28   // analog: 26, 27 or 28 only
#define I2C_SDA  4
#define I2C_SCL  5

constexpr int SCREEN_W = 480;
constexpr int HEADER_H = 50;
constexpr int GRAPH_H  = 320 - HEADER_H;
constexpr int LANE_H   = GRAPH_H / 2;

// =====================================================================
//  SHARED BETWEEN CORES
// =====================================================================
struct Sample { uint32_t red, ir; bool ledChanged; };
queue_t sampleQueue;
volatile bool queueReady  = false;
volatile bool sensorReady = false;

// =====================================================================
//  DISPLAY OBJECTS + BRIGHTNESS
// =====================================================================
Arduino_DataBus *bus = new Arduino_RPiPicoSPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, TFT_MISO, spi1);
Arduino_GFX *gfx = new Arduino_ST7796(bus, TFT_RST, ROTATION, true /* IPS */);
Arduino_Canvas *header = new Arduino_Canvas(SCREEN_W, HEADER_H, gfx, 0, 0);
Arduino_Canvas *graph  = new Arduino_Canvas(SCREEN_W, GRAPH_H, gfx, 0, HEADER_H);

uint8_t uiLevel = 255;
uint16_t ui(uint8_t r, uint8_t g, uint8_t b) {
  return RGB565(r * uiLevel / 255, g * uiLevel / 255, b * uiLevel / 255);
}

// =====================================================================
//  HELPERS
// =====================================================================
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
};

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
    float ac = dc - x;                         // counts dip with each beat, so flip
    if (HP_ENABLED) ac = hp.process(ac);
    return lp2.process(lp1.process(ac));
  }
};

// =====================================================================
//  STATE
// =====================================================================
Channel irCh, redCh;

std::array<float, HIST> irHist{}, redHist{};
std::array<bool, HIST>  peakHist{};
size_t filled = 0;

const float PROM_DECAY = powf(0.5f, 1.0f / (PROM_HALF_LIFE_S * FS));
uint32_t n = 0;                        // sample counter (10 ms per sample)
float prev1 = 0, prev2 = 0;
float promEnv = 0;                     // typical beat height (prominence)
uint32_t lastPeakN = 0;
bool havePeak = false;
int rejectedInRow = 0;
float bpm = 0;

uint32_t candN = 0;                    // best not-quite-a-beat since the last beat (for search-back)
float candProm = 0;
bool candValid = false;

float bIrMin = 0, bIrMax = 0, bRedMin = 0, bRedMax = 0;   // since the last beat

Rolling intervals(BPM_WINDOW_BEATS);
Rolling piWin(AC_WINDOW_BEATS);
Rolling rWin(AC_WINDOW_BEATS);

// =====================================================================
//  PROCESSING
// =====================================================================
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

float expectedInterval() {
  return intervals.count >= MIN_BEATS_TO_SHOW ? intervals.median() : 0;
}

bool acceptInterval(int iv) {
  if (iv < MIN_INTERVAL || iv > MAX_INTERVAL) return false;
  if (intervals.count >= MIN_BEATS_TO_SHOW) {
    float med = intervals.median();
    if (fabsf(iv - med) > OUTLIER_TOLERANCE * med) {
      if (++rejectedInRow >= OUTLIER_RESET) { intervals.clear(); bpm = 0; rejectedInRow = 0; }
      return false;
    }
  }
  rejectedInRow = 0;
  intervals.push(iv);
  if (intervals.count >= MIN_BEATS_TO_SHOW) bpm = 60.0f * FS / intervals.median();
  return true;
}

void registerBeat(uint32_t peakN, float prom, float ampRed, bool measureAmp) {
  if (havePeak) {
    bool ok = acceptInterval(peakN - lastPeakN);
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

// feed one filtered sample per channel.
// returns how many samples back from the newest one a beat was found (-1 = none)
int onSample(float yi, float yr) {
  bIrMin = min(bIrMin, yi);  bIrMax = max(bIrMax, yi);
  bRedMin = min(bRedMin, yr); bRedMax = max(bRedMax, yr);
  promEnv *= PROM_DECAY;

  int mark = -1;
  float expected = expectedInterval();

  // 1. is the previous sample a peak?
  if (prev1 > prev2 && prev1 >= yi) {
    uint32_t peakN = n - 1;
    float prom = prev1 - bIrMin;                       // rise above this beat's trough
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
        bIrMin = bIrMax = yi;                          // start measuring the next beat
        bRedMin = bRedMax = yr;
        mark = 1;
      } else if (expected > 0 && prom > MIN_PROMINENCE
                 && prom > SEARCHBACK_FRACTION * promEnv && prom > candProm) {
        candN = peakN; candProm = prom; candValid = true;   // remember as a fallback
      }
    }
  }

  // 2. search-back: overdue beat -> accept the best candidate we saw
  if (mark < 0 && candValid && havePeak && expected > 0
      && (n - lastPeakN) > SEARCHBACK_AFTER * expected) {
    int offset = (int)(n - candN);
    registerBeat(candN, candProm, 0, false);           // interval only, no PI/SpO2 from it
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

void resetAll() {
  irCh.reset(); redCh.reset();
  filled = 0;
  prev1 = prev2 = 0;
  promEnv = 0;
  bIrMin = bIrMax = bRedMin = bRedMax = 0;
  havePeak = false; candValid = false; candProm = 0;
  rejectedInRow = 0; bpm = 0;
  intervals.clear(); piWin.clear(); rWin.clear();
}

// =====================================================================
//  DRAWING
// =====================================================================
void drawTrace(const std::array<float, HIST> &h, int laneTop, uint16_t color, bool peaks) {
  if (filled < 2) return;
  float m = 0;
  for (size_t i = 0; i < filled; i++) m = max(m, fabsf(h[i]));
  float range = max(2 * m, MIN_TRACE_RANGE);

  auto yOf = [&](float v) {
    int y = laneTop + LANE_H / 2 - (int)(v / range * (LANE_H - 12));
    return constrain(y, laneTop + 2, laneTop + LANE_H - 3);
  };
  for (size_t i = 1; i < filled; i++) {
    int x0 = (i - 1) * (SCREEN_W - 1) / (HIST - 1), x1 = i * (SCREEN_W - 1) / (HIST - 1);
    int y0 = yOf(h[i - 1]), y1 = yOf(h[i]);
    graph->drawLine(x0, y0, x1, y1, color);
    graph->drawLine(x0, y0 + 1, x1, y1 + 1, color);
    if (peaks && peakHist[i]) graph->fillCircle(x1, y1, 5, ui(255, 255, 255));
  }
}

void drawGraph() {
  graph->fillScreen(RGB565_BLACK);
  graph->drawFastHLine(0, LANE_H, SCREEN_W, ui(0, 70, 0));
  graph->setTextSize(2);
  graph->setTextColor(ui(200, 0, 0));   graph->setCursor(6, 6);          graph->print("IR");
  graph->setTextColor(ui(255, 60, 60)); graph->setCursor(6, LANE_H + 6); graph->print("RED");
  drawTrace(irHist,  0,      ui(200, 0, 0),   true);
  drawTrace(redHist, LANE_H, ui(255, 60, 60), false);
  graph->flush();
}

void drawHeader(const char *text) {
  header->fillScreen(RGB565_BLACK);
  header->setTextSize(3);
  header->setTextColor(ui(0, 255, 0));
  header->setCursor(10, 14);
  header->print(text);
  header->flush();
}

// =====================================================================
//  CORE 0: processing + display
// =====================================================================
void setup() {
  queue_init(&sampleQueue, sizeof(Sample), 64);
  queueReady = true;

  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  irCh.begin(); redCh.begin();

  gfx->begin(SPI_SPEED);
  header->begin(GFX_SKIP_OUTPUT_BEGIN);
  graph->begin(GFX_SKIP_OUTPUT_BEGIN);
  gfx->fillScreen(RGB565_BLACK);
}

void loop() {
  // 1. brightness from the pot
  static float potSmooth = analogRead(POT_PIN);
  potSmooth += (analogRead(POT_PIN) - potSmooth) * 0.1f;
  int step = constrain((int)potSmooth * BRIGHTNESS_STEPS / 4096, 0, BRIGHTNESS_STEPS - 1);
  static int lastStep = -1;
  bool levelChanged = false;
  if (step != lastStep) {
    lastStep = step;
    float pos = (step + 1) / (float)BRIGHTNESS_STEPS;
    uiLevel = MIN_BRIGHTNESS + (uint8_t)(pos * pos * (255 - MIN_BRIGHTNESS));
    levelChanged = true;
  }

  // 2. process every waiting sample
  static Sample last = {0, 0, false};
  static uint32_t lastDataMs = 0;
  Sample s;
  while (queue_try_remove(&sampleQueue, &s)) {
    last = s;
    lastDataMs = millis();
    bool bad = s.ir < FINGER_THRESHOLD || s.ir >= SATURATED || s.red >= SATURATED;
    if (bad || s.ledChanged) resetAll();
    if (bad) continue;

    float yi = irCh.process(s.ir);
    float yr = redCh.process(s.red);
    pushHistory(yi, yr);
    int mark = onSample(yi, yr);
    if (mark >= 0) {
      int idx = (int)filled - 1 - mark;
      if (idx >= 0) peakHist[idx] = true;
    }

    Serial.printf("ir:%.1f red:%.1f\n", yi, yr);
  }

  // 3. graph
  static uint32_t lastFrame = 0;
  if (levelChanged || millis() - lastFrame >= (uint32_t)GRAPH_FRAME_MS) {
    lastFrame = millis();
    drawGraph();
  }

  // 4. header
  static uint32_t lastHeader = 0;
  if (levelChanged || millis() - lastHeader >= (uint32_t)HEADER_UPDATE_MS) {
    lastHeader = millis();
    char line[40];
    if (!sensorReady)                                       drawHeader("waiting for sensor");
    else if (millis() - lastDataMs > 500)                   drawHeader("sensor unresponsive");
    else if (last.ir >= SATURATED || last.red >= SATURATED) drawHeader("saturated: press closer");
    else if (last.ir < FINGER_THRESHOLD)                    drawHeader("place finger");
    else if (bpm <= 0 || piWin.count < MIN_BEATS_TO_SHOW)  drawHeader("measuring...");
    else {
      float pi = piWin.median();
      if (SHOW_SPO2) {
        float spo2 = constrain(SPO2_A - SPO2_B * rWin.median(), 0.0f, 100.0f);
        snprintf(line, sizeof(line), "BPM %3.0f  PI %.2f%%  SpO2~%2.0f", bpm, pi, spo2);
      } else {
        snprintf(line, sizeof(line), "BPM %3.0f    PI %.2f%%", bpm, pi);
      }
      drawHeader(line);
    }
  }
}

// =====================================================================
//  CORE 1: sensor + automatic LED current
// =====================================================================
MAX30105 sensor;
uint8_t ampIr = LED_START_CURRENT, ampRed = LED_START_CURRENT;

bool adjust(uint8_t &amp, uint32_t avg) {
  if (avg > AGC_TARGET_HI && amp > AGC_MIN) {
    amp = max<int>(AGC_MIN, amp * 3 / 4);
    return true;
  }
  if (avg < AGC_TARGET_LO && avg > FINGER_THRESHOLD && amp < AGC_MAX) {
    amp = min<int>(AGC_MAX, amp * 4 / 3 + 1);
    return true;
  }
  return false;
}

void setup1() {
  while (!queueReady) delay(1);
  Wire.setSDA(I2C_SDA);
  Wire.setSCL(I2C_SCL);
  Wire.begin();
  while (!sensor.begin(Wire, I2C_SPEED_FAST)) delay(500);
  sensor.setup(LED_START_CURRENT, SAMPLE_AVERAGE, 2 /* red+IR */, SENSOR_RATE, PULSE_WIDTH, ADC_RANGE);
  sensorReady = true;
}

void loop1() {
  static uint32_t sumIr = 0, sumRed = 0;
  static int count = 0;
  static bool changed = false;

  sensor.check();
  while (sensor.available()) {
    Sample s = { sensor.getFIFORed(), sensor.getFIFOIR(), changed };
    changed = false;
    queue_try_add(&sampleQueue, &s);
    sensor.nextSample();

    if (!AGC_ENABLED) continue;
    sumIr += s.ir; sumRed += s.red;
    if (++count >= AGC_PERIOD) {
      bool c1 = adjust(ampIr,  sumIr / count);
      bool c2 = adjust(ampRed, sumRed / count);
      if (c1) sensor.setPulseAmplitudeIR(ampIr);
      if (c2) sensor.setPulseAmplitudeRed(ampRed);
      changed = c1 || c2;
      sumIr = sumRed = 0; count = 0;
    }
  }
}