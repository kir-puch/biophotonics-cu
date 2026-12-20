#pragma once
#include <Arduino.h>

// =====================================================================
//  ADJUSTABLE PARAMETERS
// =====================================================================

// --- mode ---
constexpr int MODE_PPG = 0, MODE_ECG = 1, MODE_BOTH = 2;   // BOTH = ECG and PPG at the same time
constexpr int DEFAULT_MODE = MODE_ECG;

// --- ECG (AD8232) ---
constexpr float ECG_FS               = 250.0f;  // samples per second
constexpr float ECG_HP_HZ            = 0.5f;    // removes baseline drift (breathing, movement)
constexpr float ECG_LP_HZ            = 40.0f;   // removes high-frequency noise
constexpr bool  ECG_NOTCH_ENABLED    = true;
constexpr float MAINS_HZ             = 50.0f;   // mains hum frequency (50 Hz; 60 in the Americas)
constexpr float NOTCH_Q              = 10.0f;   // notch sharpness: higher = narrower
constexpr bool  ECG_INVERT           = false;   // set true if the R spikes point down
constexpr bool  USE_LEADS_OFF        = true;    // start value of the LEADS setting (electrode-off detection)
constexpr int   LEADS_OFF_MS         = 150;     // LO pin must stay high this long before "electrode off"
constexpr int   LEADS_ON_MS          = 500;     // ...and low this long before measuring resumes
constexpr float QRS_LOW_HZ           = 5.0f;    // band used only for beat detection
constexpr float QRS_HIGH_HZ          = 15.0f;
constexpr float QRS_WINDOW_S         = 0.15f;   // energy averaging window (~ width of a heartbeat spike)
constexpr float ECG_LEARN_S          = 2.0f;    // learning time after electrodes (re)connect
constexpr float ECG_THRESH_FRACTION  = 0.25f;   // threshold = noise + this * (signal - noise)
constexpr float ECG_THRESH_EXPECTED  = 0.15f;   // lower threshold inside the predicted beat window
constexpr float ECG_SEARCHBACK_AFTER = 1.66f;   // no beat by 1.66x expected -> take best candidate
constexpr float ECG_MIN_BPM          = 30;
constexpr float ECG_MAX_BPM          = 220;
constexpr float ECG_R_SEARCH_S       = 0.25f;   // how far back to look for the R spike to mark
// --- "sharp spikes only" check: every beat must be a tall, narrow R spike ---
constexpr bool  ECG_SPIKE_CHECK      = true;
constexpr float SPIKE_SIDE_S         = 0.04f;   // look this far either side of the spike...
constexpr float SPIKE_DROP           = 0.5f;    // ...the trace must fall by >= half the spike height (T waves are too wide)
constexpr float SPIKE_AMP_FRACTION   = 0.5f;    // spike must be >= half the height of recent spikes
constexpr float SPIKE_AMP_HALF_LIFE_S = 4.0f;   // remembered spike height fades, so it adapts if the signal gets weaker
constexpr bool  ECG_SEARCHBACK       = false;   // false: never "fill in" a missed beat from a weaker candidate
constexpr int   ADC_CLIP_LO          = 20;      // raw ADC near the rails = clipped
constexpr int   ADC_CLIP_HI          = 4075;
constexpr float ECG_GRAPH_SECONDS    = 1.5f;    // shorter window = wider spikes on screen
constexpr float ECG_MIN_RANGE        = 50.0f;   // smallest range stretched to full height (ADC counts)

// --- PPG sensor (MAX30102) ---
constexpr uint8_t LED_START_CURRENT = 0x1F;
constexpr int     SAMPLE_AVERAGE    = 4;
constexpr int     SENSOR_RATE       = 400;
constexpr int     PULSE_WIDTH       = 411;
constexpr int     ADC_RANGE         = 16384;
constexpr float   FS = (float)SENSOR_RATE / SAMPLE_AVERAGE;   // PPG samples/s (100)

// --- PPG automatic LED current ---
constexpr bool     AGC_ENABLED   = true;
constexpr uint32_t AGC_TARGET_LO = 60'000;
constexpr uint32_t AGC_TARGET_HI = 190'000;
constexpr uint8_t  AGC_MIN       = 0x02;
constexpr uint8_t  AGC_MAX       = 0xC0;
constexpr float    AGC_PERIOD_S  = 0.5f;

// --- PPG signal checks + filters ---
constexpr uint32_t FINGER_THRESHOLD = 10'000;
constexpr uint32_t SATURATED        = 262'000;
constexpr float DC_CUTOFF_HZ = 0.5f;
constexpr bool  HP_ENABLED   = true;
constexpr float HP_CUTOFF_HZ = 0.5f;
constexpr float LP_CUTOFF_HZ = 4.0f;

// --- PPG beat detection ---
constexpr float MIN_BPM = 30;
constexpr float MAX_BPM = 180;
constexpr float MIN_PROMINENCE         = 10.0f;
constexpr float PEAK_FRACTION          = 0.5f;
constexpr float PEAK_FRACTION_EXPECTED = 0.3f;
constexpr float PEAK_FRACTION_EARLY    = 0.7f;
constexpr float SEARCHBACK_AFTER       = 1.5f;
constexpr float SEARCHBACK_FRACTION    = 0.25f;
constexpr float PROM_SMOOTHING         = 0.2f;
constexpr float PROM_HALF_LIFE_S       = 3.0f;

// --- combined mode: pulse transit time (R spike -> pulse peak at the finger) ---
constexpr float PTT_MIN_MS = 80;     // pairs outside this range are ignored
constexpr float PTT_MAX_MS = 600;
constexpr int   PTT_WINDOW = 8;      // shown value = median of this many beats

// --- shared rhythm / averaging ---
constexpr float RHYTHM_TOLERANCE  = 0.25f; // predicted beat window = expected interval +-25%
constexpr int   BPM_WINDOW_BEATS  = 8;     // BPM = median of this many recent intervals (max 16)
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
constexpr float GRAPH_SECONDS    = 2.4f;   // PPG graph span
constexpr int   GRAPH_FRAME_MS   = 40;
constexpr int   STATS_FRAME_MS   = 100;
constexpr int   CONFIG_FRAME_MS  = 500;
constexpr int   SIDE_UPDATE_MS   = 250;
constexpr float MIN_TRACE_RANGE  = 20.0f;
constexpr int   BRIGHTNESS_STEPS = 16;
constexpr int   MIN_BRIGHTNESS   = 40;
constexpr int   BEAT_FLASH_MS    = 150;    // heart dot on the STATS page

// --- controls ---
constexpr int SENSOR_SWITCH[3] = {7, 6, 8};             // rotary switch positions (centre pin to GND)
constexpr int SWITCH_MODES[3]  = {MODE_ECG, MODE_PPG, MODE_BOTH};  // what each position selects
constexpr int DEBOUNCE_MS    = 30;
constexpr int PAGE_BTN[3]    = {16, 17, 18};  // green buttons STATS / GRAPH / CONFIG on the Pico (other side to GND)
constexpr int TOGGLE_PIN     = 2;          // red latching button = enable (pressed = on)
constexpr int BEAT_LED_PIN   = 3;          // the toggle button's LED, blinks on each heartbeat
constexpr int BEAT_LED_MS    = 100;
constexpr int ENC_STEPS_PER_DETENT = 4;    // 4 for most EC11; set 2 if one click moves two rows
constexpr bool ENC_REVERSE   = false;      // set true if turning right moves up

// --- MCP23017 expander (same I2C bus as the MAX30102) ---
constexpr uint8_t MCP_ADDR       = 0x20;   // A0-A2 to GND
// everything on the expander is on port A
constexpr int  EXP_ENC_B_BIT     = 4;      // GPA4 = encoder S1
constexpr int  EXP_ENC_A_BIT     = 3;      // GPA3 = encoder S2
constexpr int  EXP_ENC_KEY_BIT   = 2;      // GPA2 = encoder KEY
constexpr int  EXP_LED_BIT[3]    = {7, 6, 5};  // GPA7/6/5 = LEDs of the STATS / GRAPH / CONFIG buttons
constexpr bool EXP_LED_ACTIVE_LOW = false; // true if the LEDs go 3V3 -> LED -> resistor -> pin (pin LOW = on)
constexpr uint32_t EXP_POLL_US   = 2000;   // read the expander inputs every 2 ms
constexpr uint32_t I2C_HZ        = 400'000;

// --- buzzer (passive, PWM) ---
constexpr int  BUZZER_PIN        = 20;
constexpr bool BUZZER_ACTIVE_LOW = false;  // true if it clicks/stays silent wrongly: module with a PNP transistor
constexpr int  BEEP_HZ           = 2000;
constexpr int  BEEP_MS           = 40;
constexpr bool BEEP_DEFAULT      = true;   // beep on every heartbeat (also switchable on the CONFIG page)

// --- derived: don't edit ---
constexpr int HIST             = (int)(GRAPH_SECONDS * FS);
constexpr int MIN_INTERVAL     = (int)(FS * 60 / MAX_BPM);
constexpr int MAX_INTERVAL     = (int)(FS * 60 / MIN_BPM);
constexpr int AGC_PERIOD       = (int)(AGC_PERIOD_S * FS);
constexpr int MAX_WINDOW       = 16;
constexpr int ECG_HIST         = (int)(ECG_GRAPH_SECONDS * ECG_FS);
constexpr int ECG_MWI_N        = (int)(QRS_WINDOW_S * ECG_FS);
constexpr int ECG_MIN_INTERVAL = (int)(ECG_FS * 60 / ECG_MAX_BPM);
constexpr int ECG_MAX_INTERVAL = (int)(ECG_FS * 60 / ECG_MIN_BPM);
constexpr int ECG_R_SEARCH     = (int)(ECG_R_SEARCH_S * ECG_FS);
constexpr int SPIKE_SIDE       = (int)(SPIKE_SIDE_S * ECG_FS);
constexpr int ECG_LEARN_N      = (int)(ECG_LEARN_S * ECG_FS);
constexpr uint32_t ECG_PERIOD_US = (uint32_t)(1'000'000 / ECG_FS);
constexpr uint32_t PPG_PERIOD_US = (uint32_t)(1'000'000 / FS);
constexpr int BOTH_PPG_SHOW = (int)(ECG_GRAPH_SECONDS * FS);   // PPG samples shown next to the ECG window

// =====================================================================
//  PINS
// =====================================================================
#define TFT_SCK  10
#define TFT_MOSI 11
#define TFT_MISO 12   // not wired (no SD card); kept for the bus setup
#define TFT_CS   13
#define TFT_DC   14   // LCD_RS on the board
#define TFT_RST  15
#define TFT_BL   9    // LED
#define POT_PIN  28   // analog
#define ECG_PIN  26   // AD8232 OUTPUT (analog)
#define LO_MINUS 0    // AD8232 LO-
#define LO_PLUS  1    // AD8232 LO+
#define I2C_SDA  4
#define I2C_SCL  5

// =====================================================================
//  LAYOUT, PAGES, STATUS CODES
// =====================================================================
constexpr int SCREEN_W = 480, SCREEN_H = 320;
constexpr int SIDE_W = 110;
constexpr int BAR_H  = 44;
constexpr int MAIN_W = SCREEN_W - SIDE_W;     // 370
constexpr int MAIN_H = SCREEN_H - BAR_H;      // 276
constexpr int LANE_H = MAIN_H / 2;

constexpr int PAGE_STATS = 0, PAGE_GRAPH = 1, PAGE_CONFIG = 2;
const char *const PAGE_NAMES[3] = {"STATS", "GRAPH", "CONFIG"};

constexpr int ST_OK = 0, ST_MEAS = 1, ST_FINGER = 2, ST_SAT = 3, ST_LOST = 4, ST_WAIT = 5,
              ST_LEADS = 6, ST_CLIP = 7;
const char *const STATUS_SHORT[8] = {"OK", "MEAS.", "FINGER", "SAT", "LOST", "WAIT", "LEADS", "CLIP"};
const char *const STATUS_LONG[8]  = {"", "measuring...", "place finger", "saturated: press closer",
                                     "sensor lost", "connect sensor", "attach electrodes",
                                     "signal clipped"};
