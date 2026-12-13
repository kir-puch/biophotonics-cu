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
constexpr int     SENSOR_RATE       = 400;    // internal rate (max 400 with 411 us pulses in red+IR mode)
constexpr int     PULSE_WIDTH       = 411;    // 69,118,215,411 us
constexpr int     ADC_RANGE         = 16384;  // 2048,4096,8192,16384 nA
constexpr float   FS = (float)SENSOR_RATE / SAMPLE_AVERAGE;   // samples/s we get (derived: 100)

// --- automatic LED current ---
constexpr bool     AGC_ENABLED   = true;
constexpr uint32_t AGC_TARGET_LO = 60'000;
constexpr uint32_t AGC_TARGET_HI = 190'000;
constexpr uint8_t  AGC_MIN       = 0x02;
constexpr uint8_t  AGC_MAX       = 0xC0;
constexpr float    AGC_PERIOD_S  = 0.5f;

// --- signal checks ---
constexpr uint32_t FINGER_THRESHOLD = 10'000;
constexpr uint32_t SATURATED        = 262'000;

// --- filters ---
constexpr float DC_CUTOFF_HZ = 0.5f;
constexpr bool  HP_ENABLED   = true;
constexpr float HP_CUTOFF_HZ = 0.5f;
constexpr float LP_CUTOFF_HZ = 4.0f;

// --- beat detection ---
constexpr float MIN_BPM = 30;
constexpr float MAX_BPM = 180;
constexpr float MIN_PROMINENCE         = 10.0f;
constexpr float PEAK_FRACTION          = 0.5f;
constexpr float PEAK_FRACTION_EXPECTED = 0.3f;
constexpr float PEAK_FRACTION_EARLY    = 0.7f;
constexpr float RHYTHM_TOLERANCE       = 0.25f;
constexpr float SEARCHBACK_AFTER       = 1.5f;
constexpr float SEARCHBACK_FRACTION    = 0.25f;
constexpr float PROM_SMOOTHING         = 0.2f;
constexpr float PROM_HALF_LIFE_S       = 3.0f;

// --- averaging ---
constexpr int   BPM_WINDOW_BEATS  = 8;
constexpr int   AC_WINDOW_BEATS   = 8;
constexpr int   MIN_BEATS_TO_SHOW = 3;
constexpr float OUTLIER_TOLERANCE = 0.4f;
constexpr int   OUTLIER_RESET     = 3;

// --- SpO2 (uncalibrated!) ---
constexpr bool  SHOW_SPO2 = true;
constexpr float SPO2_A = 110.0f;
constexpr float SPO2_B = 25.0f;

// --- display ---
constexpr long  SPI_SPEED        = 75'000'000;
constexpr int   ROTATION         = 3;
constexpr float GRAPH_SECONDS    = 2.4f;
constexpr int   GRAPH_FRAME_MS   = 40;     // graph page ~25 fps
constexpr int   STATS_FRAME_MS   = 100;    // stats page 10 fps (heart flash)
constexpr int   CONFIG_FRAME_MS  = 500;
constexpr int   SIDE_UPDATE_MS   = 250;
constexpr float MIN_TRACE_RANGE  = 20.0f;
constexpr int   BRIGHTNESS_STEPS = 16;
constexpr int   MIN_BRIGHTNESS   = 40;
constexpr int   BEAT_FLASH_MS    = 150;    // how long the heart dot lights up per beat

// --- buttons ---
constexpr int PAGE_BTN[3]   = {6, 7, 8};   // STATS, GRAPH, CONFIG; each pin to GND
constexpr int DEBOUNCE_MS   = 30;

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

constexpr int SCREEN_W = 480, SCREEN_H = 320;
constexpr int SIDE_W = 110;                   // right column
constexpr int BAR_H  = 44;                    // bottom bar
constexpr int MAIN_W = SCREEN_W - SIDE_W;     // 370
constexpr int MAIN_H = SCREEN_H - BAR_H;      // 276
constexpr int LANE_H = MAIN_H / 2;            // graph lanes

constexpr int PAGE_STATS = 0, PAGE_GRAPH = 1, PAGE_CONFIG = 2;
const char *PAGE_NAMES[3] = {"STATS", "GRAPH", "CONFIG"};

// status codes
constexpr int ST_OK = 0, ST_MEAS = 1, ST_FINGER = 2, ST_SAT = 3, ST_LOST = 4, ST_WAIT = 5;
const char *STATUS_SHORT[6] = {"OK", "MEAS.", "FINGER", "SAT", "LOST", "WAIT"};
const char *STATUS_LONG[6]  = {"", "measuring...", "place finger", "saturated: press closer",
                               "sensor lost", "waiting for sensor"};

// =====================================================================
//  SHARED BETWEEN CORES
// =====================================================================
struct Sample { uint32_t red, ir; bool ledChanged; };
queue_t sampleQueue;
volatile bool queueReady  = false;
volatile bool sensorReady = false;
volatile uint8_t ampIr  = LED_START_CURRENT;   // written by core 1, shown on CONFIG
volatile uint8_t ampRed = LED_START_CURRENT;

// =====================================================================
//  DISPLAY OBJECTS + BRIGHTNESS
// =====================================================================
Arduino_DataBus *bus = new Arduino_RPiPicoSPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, TFT_MISO, spi1);
Arduino_GFX *gfx = new Arduino_ST7796(bus, TFT_RST, ROTATION, true /* IPS */);
Arduino_Canvas *mainC   = new Arduino_Canvas(MAIN_W, MAIN_H, gfx, 0, 0);          // ~200 KB
Arduino_Canvas *sideC   = new Arduino_Canvas(SIDE_W, MAIN_H, gfx, MAIN_W, 0);     // ~60 KB
Arduino_Canvas *barC    = new Arduino_Canvas(MAIN_W, BAR_H, gfx, 0, MAIN_H);      // ~33 KB
Arduino_Canvas *cornerC = new Arduino_Canvas(SIDE_W, BAR_H, gfx, MAIN_W, MAIN_H); // ~10 KB

uint8_t uiLevel = 255;
uint16_t ui(uint8_t r, uint8_t g, uint8_t b) {
  return RGB565(r * uiLevel / 255, g * uiLevel / 255, b * uiLevel / 255);
}
uint16_t colLine()  { return ui(200, 200, 200); }
uint16_t colDim()   { return ui(90, 90, 90); }
uint16_t colGreen() { return ui(60, 200, 60); }
uint16_t colAmber() { return ui(230, 170, 40); }
uint16_t colRed()   { return ui(255, 100, 100); }
uint16_t colBlue()  { return ui(90, 150, 255); }

uint16_t statusColor(int st) {
  if (st == ST_OK) return colGreen();
  if (st == ST_MEAS) return colAmber();
  return colRed();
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

// =====================================================================
//  STATE
// =====================================================================
Channel irCh, redCh;

std::array<float, HIST> irHist{}, redHist{};
std::array<bool, HIST>  peakHist{};
size_t filled = 0;

const float PROM_DECAY = powf(0.5f, 1.0f / (PROM_HALF_LIFE_S * FS));
uint32_t n = 0;
float prev1 = 0, prev2 = 0;
float promEnv = 0;
uint32_t lastPeakN = 0;
bool havePeak = false;
int rejectedInRow = 0;
float bpm = 0;

uint32_t candN = 0;
float candProm = 0;
bool candValid = false;

float bIrMin = 0, bIrMax = 0, bRedMin = 0, bRedMax = 0;

Rolling intervals(BPM_WINDOW_BEATS);
Rolling piWin(AC_WINDOW_BEATS);
Rolling rWin(AC_WINDOW_BEATS);

// UI state
int page = PAGE_STATS;
int sensorMode = 0;                 // 0 = PPG; 1 = ECG (not implemented yet)
Sample lastSample = {0, 0, false};
uint32_t lastDataMs = 0;
uint32_t lastBeatMs = 0;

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

int onSample(float yi, float yr) {
  bIrMin = min(bIrMin, yi);  bIrMax = max(bIrMax, yi);
  bRedMin = min(bRedMin, yr); bRedMax = max(bRedMax, yr);
  promEnv *= PROM_DECAY;

  int mark = -1;
  float expected = expectedInterval();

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

int currentStatus() {
  if (!sensorReady)                                                return ST_WAIT;
  if (millis() - lastDataMs > 500)                                 return ST_LOST;
  if (lastSample.ir >= SATURATED || lastSample.red >= SATURATED)   return ST_SAT;
  if (lastSample.ir < FINGER_THRESHOLD)                            return ST_FINGER;
  if (bpm <= 0 || piWin.count < MIN_BEATS_TO_SHOW)                 return ST_MEAS;
  return ST_OK;
}

// =====================================================================
//  DRAWING HELPERS
// =====================================================================
// text centred horizontally in a box starting at x0 with width w (default font: 6 px per char per size)
void centerText(Arduino_GFX *g, const char *s, int x0, int w, int y, int size) {
  int tw = strlen(s) * 6 * size;
  g->setTextSize(size);
  g->setCursor(x0 + (w - tw) / 2, y);
  g->print(s);
}

void thickLine(Arduino_GFX *g, int x0, int y0, int x1, int y1, uint16_t c) {
  g->drawLine(x0, y0, x1, y1, c);
  g->drawLine(x0 + 1, y0, x1 + 1, y1, c);
}

// =====================================================================
//  PAGES (main area)
// =====================================================================
void drawStatsPage(int st) {
  mainC->fillScreen(RGB565_BLACK);

  // generic stick figure
  int cx = 75;
  uint16_t fc = colLine();
  mainC->drawCircle(cx, 55, 22, fc);
  mainC->drawCircle(cx, 55, 21, fc);
  thickLine(mainC, cx, 77, cx, 165, fc);            // torso
  thickLine(mainC, cx, 95, cx - 42, 145, fc);       // arms
  thickLine(mainC, cx, 95, cx + 42, 145, fc);
  thickLine(mainC, cx, 165, cx - 32, 240, fc);      // legs
  thickLine(mainC, cx, 165, cx + 32, 240, fc);

  // heart: flashes on each detected beat
  bool flash = st == ST_OK && millis() - lastBeatMs < (uint32_t)BEAT_FLASH_MS;
  if (flash) mainC->fillCircle(cx + 9, 108, 8, ui(255, 70, 70));
  else       mainC->drawCircle(cx + 9, 108, 8, ui(140, 50, 50));

  // values
  bool ok = st == ST_OK;
  char buf[24];
  mainC->setTextSize(4);

  mainC->setTextColor(colRed());
  mainC->setCursor(160, 30);
  if (ok) snprintf(buf, sizeof(buf), "BPM %3.0f", bpm); else snprintf(buf, sizeof(buf), "BPM  --");
  mainC->print(buf);

  mainC->setTextColor(colGreen());
  mainC->setCursor(160, 95);
  if (ok && SHOW_SPO2) {
    float spo2 = constrain(SPO2_A - SPO2_B * rWin.median(), 0.0f, 100.0f);
    snprintf(buf, sizeof(buf), "SPO2 %2.0f", spo2);
  } else snprintf(buf, sizeof(buf), "SPO2 --");
  mainC->print(buf);
  mainC->setTextSize(1);
  mainC->setTextColor(colDim());
  mainC->setCursor(162, 130);
  mainC->print("uncalibrated");

  mainC->setTextSize(4);
  mainC->setTextColor(colBlue());
  mainC->setCursor(160, 160);
  if (ok) snprintf(buf, sizeof(buf), "PI %.2f", piWin.median()); else snprintf(buf, sizeof(buf), "PI   --");
  mainC->print(buf);

  // status line
  if (!ok) {
    mainC->setTextColor(statusColor(st));
    mainC->setTextSize(2);
    mainC->setCursor(160, 235);
    mainC->print(STATUS_LONG[st]);
  }
  mainC->flush();
}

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
    int x0 = (i - 1) * (MAIN_W - 1) / (HIST - 1), x1 = i * (MAIN_W - 1) / (HIST - 1);
    int y0 = yOf(h[i - 1]), y1 = yOf(h[i]);
    mainC->drawLine(x0, y0, x1, y1, color);
    mainC->drawLine(x0, y0 + 1, x1, y1 + 1, color);
    if (peaks && peakHist[i]) mainC->fillCircle(x1, y1, 5, ui(255, 255, 255));
  }
}

void drawGraphPage(int st) {
  mainC->fillScreen(RGB565_BLACK);
  mainC->drawFastHLine(0, LANE_H, MAIN_W, ui(0, 70, 0));
  mainC->setTextSize(2);
  mainC->setTextColor(ui(200, 0, 0));   mainC->setCursor(6, 6);          mainC->print("IR");
  mainC->setTextColor(ui(255, 60, 60)); mainC->setCursor(6, LANE_H + 6); mainC->print("RED");
  drawTrace(irHist,  0,      ui(200, 0, 0),   true);
  drawTrace(redHist, LANE_H, ui(255, 60, 60), false);
  if (st != ST_OK && st != ST_MEAS) {
    mainC->setTextColor(statusColor(st));
    mainC->setCursor(60, 6);
    mainC->print(STATUS_LONG[st]);
  }
  mainC->flush();
}

void drawConfigPage() {
  mainC->fillScreen(RGB565_BLACK);
  mainC->setTextSize(2);
  char buf[40];
  int y = 10;
  auto line = [&](const char *text, uint16_t c) {
    mainC->setTextColor(c);
    mainC->setCursor(12, y);
    mainC->print(text);
    y += 22;
  };
  line("CONFIG (read-only)", colGreen());
  y += 4;
  snprintf(buf, sizeof(buf), "LED IR    %4.1f mA", ampIr * 0.2f);           line(buf, colLine());
  snprintf(buf, sizeof(buf), "LED RED   %4.1f mA", ampRed * 0.2f);          line(buf, colLine());
  snprintf(buf, sizeof(buf), "AUTO LED  %s", AGC_ENABLED ? "ON" : "OFF");   line(buf, colLine());
  snprintf(buf, sizeof(buf), "RATE      %3.0f Hz", FS);                     line(buf, colLine());
  snprintf(buf, sizeof(buf), "FILTER    %.1f-%.1f Hz", HP_CUTOFF_HZ, LP_CUTOFF_HZ); line(buf, colLine());
  snprintf(buf, sizeof(buf), "BPM AVG   %d beats", BPM_WINDOW_BEATS);       line(buf, colLine());
  snprintf(buf, sizeof(buf), "GRAPH     %.1f s", GRAPH_SECONDS);            line(buf, colLine());
  snprintf(buf, sizeof(buf), "BRIGHT    %3d/255", uiLevel);                 line(buf, colLine());
  snprintf(buf, sizeof(buf), "SPI       %ld MHz", SPI_SPEED / 1'000'000);   line(buf, colLine());
  snprintf(buf, sizeof(buf), "FREE RAM  %d KB", rp2040.getFreeHeap() / 1024); line(buf, colLine());
  mainC->flush();
}

// =====================================================================
//  PERMANENT FRAME
// =====================================================================
void drawSide(int st) {
  sideC->fillScreen(RGB565_BLACK);
  sideC->drawFastVLine(0, 0, MAIN_H, colLine());
  sideC->setTextColor(colLine());
  centerText(sideC, "SENSOR", 0, SIDE_W, 12, 2);

  const char *modes[2] = {"PPG", "ECG"};
  for (int i = 0; i < 2; i++) {
    int y = 40 + i * 44;
    bool available = (i == 0);             // ECG not implemented yet
    if (i == sensorMode) {
      sideC->fillRoundRect(10, y, SIDE_W - 20, 36, 6, colGreen());
      sideC->setTextColor(RGB565_BLACK);
    } else {
      sideC->drawRoundRect(10, y, SIDE_W - 20, 36, 6, available ? colLine() : colDim());
      sideC->setTextColor(available ? colLine() : colDim());
    }
    centerText(sideC, modes[i], 0, SIDE_W, y + 8, 3);
  }

  sideC->drawFastHLine(10, 140, SIDE_W - 20, colDim());
  sideC->setTextColor(colLine());
  centerText(sideC, "STATUS", 0, SIDE_W, 155, 2);
  sideC->fillCircle(18, 191, 6, statusColor(st));
  sideC->setTextColor(statusColor(st));
  sideC->setTextSize(2);
  sideC->setCursor(30, 184);
  sideC->print(STATUS_SHORT[st]);
  sideC->flush();
}

void drawBar() {
  barC->fillScreen(RGB565_BLACK);
  barC->drawFastHLine(0, 0, MAIN_W, colLine());
  int cw = MAIN_W / 3;
  for (int i = 0; i < 3; i++) {
    int x0 = i * cw;
    if (i > 0) barC->drawFastVLine(x0, 0, BAR_H, colDim());
    bool active = (i == page);
    barC->setTextColor(active ? colGreen() : colLine());
    centerText(barC, PAGE_NAMES[i], x0, cw, 15, 2);
    if (active) barC->fillRect(x0 + 20, BAR_H - 6, cw - 40, 3, colGreen());
  }
  barC->flush();
}

void drawCorner() {
  cornerC->fillScreen(RGB565_BLACK);
  cornerC->drawFastHLine(0, 0, SIDE_W, colLine());
  cornerC->drawFastVLine(0, 0, BAR_H, colLine());
  uint32_t s = millis() / 1000;
  char buf[12];
  snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu",
           (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
  cornerC->setTextColor(colDim());
  centerText(cornerC, "UPTIME", 0, SIDE_W, 5, 1);
  cornerC->setTextColor(colLine());
  centerText(cornerC, buf, 0, SIDE_W, 20, 2);
  cornerC->flush();
}

// =====================================================================
//  INPUT
// =====================================================================
// returns true if the page changed
bool pollButtons() {
  static bool wasDown[3] = {false, false, false};
  static uint32_t lastChange[3] = {0, 0, 0};
  bool changed = false;
  for (int i = 0; i < 3; i++) {
    bool down = digitalRead(PAGE_BTN[i]) == LOW;
    if (down != wasDown[i] && millis() - lastChange[i] > (uint32_t)DEBOUNCE_MS) {
      wasDown[i] = down;
      lastChange[i] = millis();
      if (down && page != i) { page = i; changed = true; }
    }
  }
  return changed;
}

// =====================================================================
//  CORE 0: processing + UI
// =====================================================================
void setup() {
  queue_init(&sampleQueue, sizeof(Sample), 64);
  queueReady = true;

  Serial.begin(115200);
  analogReadResolution(12);
  for (int i = 0; i < 3; i++) pinMode(PAGE_BTN[i], INPUT_PULLUP);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  irCh.begin(); redCh.begin();

  gfx->begin(SPI_SPEED);
  mainC->begin(GFX_SKIP_OUTPUT_BEGIN);
  sideC->begin(GFX_SKIP_OUTPUT_BEGIN);
  barC->begin(GFX_SKIP_OUTPUT_BEGIN);
  cornerC->begin(GFX_SKIP_OUTPUT_BEGIN);
  gfx->fillScreen(RGB565_BLACK);
}

void loop() {
  static bool mainDirty = true, sideDirty = true, barDirty = true, cornerDirty = true;

  // 1. brightness from the pot
  static float potSmooth = analogRead(POT_PIN);
  potSmooth += (analogRead(POT_PIN) - potSmooth) * 0.1f;
  int step = constrain((int)potSmooth * BRIGHTNESS_STEPS / 4096, 0, BRIGHTNESS_STEPS - 1);
  static int lastStep = -1;
  if (step != lastStep) {
    lastStep = step;
    float pos = (step + 1) / (float)BRIGHTNESS_STEPS;
    uiLevel = MIN_BRIGHTNESS + (uint8_t)(pos * pos * (255 - MIN_BRIGHTNESS));
    mainDirty = sideDirty = barDirty = cornerDirty = true;   // everything changes colour
  }

  // 2. page buttons
  if (pollButtons()) mainDirty = barDirty = true;

  // 3. process every waiting sample
  Sample s;
  while (queue_try_remove(&sampleQueue, &s)) {
    lastSample = s;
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
      lastBeatMs = millis();
    }
  }

  int st = currentStatus();
  static int lastSt = -1;
  if (st != lastSt) { lastSt = st; sideDirty = true; }

  // 4. redraw what's due
  uint32_t now = millis();

  static uint32_t lastMain = 0;
  uint32_t mainPeriod = page == PAGE_GRAPH ? GRAPH_FRAME_MS
                      : page == PAGE_STATS ? STATS_FRAME_MS : CONFIG_FRAME_MS;
  if (mainDirty || now - lastMain >= mainPeriod) {
    lastMain = now; mainDirty = false;
    if (page == PAGE_STATS)      drawStatsPage(st);
    else if (page == PAGE_GRAPH) drawGraphPage(st);
    else                         drawConfigPage();
  }

  static uint32_t lastSide = 0;
  if (sideDirty || now - lastSide >= (uint32_t)SIDE_UPDATE_MS) {
    lastSide = now; sideDirty = false;
    drawSide(st);
  }

  if (barDirty) { barDirty = false; drawBar(); }

  static uint32_t lastCorner = 0;
  if (cornerDirty || now - lastCorner >= 1000) {
    lastCorner = now; cornerDirty = false;
    drawCorner();
  }
}

// =====================================================================
//  CORE 1: sensor + automatic LED current
// =====================================================================
MAX30105 sensor;

bool adjust(volatile uint8_t &amp, uint32_t avg) {
  uint8_t a = amp;
  if (avg > AGC_TARGET_HI && a > AGC_MIN) {
    amp = max<int>(AGC_MIN, a * 3 / 4);
    return true;
  }
  if (avg < AGC_TARGET_LO && avg > FINGER_THRESHOLD && a < AGC_MAX) {
    amp = min<int>(AGC_MAX, a * 4 / 3 + 1);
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