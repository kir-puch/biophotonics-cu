#pragma once
// =====================================================================
//  RUNTIME SETTINGS (changed on the CONFIG page with the encoder)
//  Start values come from config.h. They are NOT saved: unplugging
//  resets everything to the config.h values.
//  To add a setting: add a value list, an S_ id, and a line in settings[].
// =====================================================================

struct Setting {
  const char *name;
  const char *unit;
  const float *values;   // the allowed values, in order
  int count;
  int index;             // which value is selected
  bool onOff;            // show as ON/OFF instead of a number
  float get() const { return values[index]; }
};

// allowed values for each setting
const float V_OFF_ON[] = {0, 1};
const float V_MAINS[]  = {50, 60};
const float V_HP[]     = {0.05f, 0.1f, 0.25f, 0.5f, 1.0f, 2.0f};
const float V_LP[]     = {15, 25, 40, 60, 100};
const float V_THRESH[] = {0.10f, 0.15f, 0.20f, 0.25f, 0.30f, 0.35f, 0.40f, 0.50f};
const float V_AVG[]    = {3, 4, 6, 8, 12, 16};   // min 3: BPM needs 3 intervals to show

// position of the value closest to a config.h default
int nearestIndex(const float *v, int n, float def) {
  int best = 0;
  for (int i = 1; i < n; i++) if (fabsf(v[i] - def) < fabsf(v[best] - def)) best = i;
  return best;
}
#define LIST(v) v, (int)(sizeof(v) / sizeof(v[0]))

enum { S_NOTCH, S_MAINS, S_HP, S_LP, S_INVERT, S_THRESH, S_AVG, S_LED, S_BEEP, S_LEADS, S_COUNT };

Setting settings[S_COUNT] = {
  {"NOTCH",     "",       LIST(V_OFF_ON), nearestIndex(LIST(V_OFF_ON), ECG_NOTCH_ENABLED),   true},
  {"MAINS",     " Hz",    LIST(V_MAINS),  nearestIndex(LIST(V_MAINS),  MAINS_HZ),            false},
  {"HIGH-PASS", " Hz",    LIST(V_HP),     nearestIndex(LIST(V_HP),     ECG_HP_HZ),           false},
  {"LOW-PASS",  " Hz",    LIST(V_LP),     nearestIndex(LIST(V_LP),     ECG_LP_HZ),           false},
  {"INVERT",    "",       LIST(V_OFF_ON), nearestIndex(LIST(V_OFF_ON), ECG_INVERT),          true},
  {"THRESHOLD", "",       LIST(V_THRESH), nearestIndex(LIST(V_THRESH), ECG_THRESH_FRACTION), false},
  {"BPM AVG",   " beats", LIST(V_AVG),    nearestIndex(LIST(V_AVG),    BPM_WINDOW_BEATS),    false},
  {"BEAT LED",  "",       LIST(V_OFF_ON), 1,                                                 true},
  {"BEEP",      "",       LIST(V_OFF_ON), BEEP_DEFAULT ? 1 : 0,                              true},
  {"LEADS",     "",       LIST(V_OFF_ON), USE_LEADS_OFF ? 1 : 0,                             true},
};

float cfg(int id) { return settings[id].get(); }
bool  cfgOn(int id) { return settings[id].get() > 0.5f; }

void formatSetting(const Setting &s, char *buf, size_t n) {
  float v = s.get();
  if (s.onOff)  snprintf(buf, n, "%s", v > 0.5f ? "ON" : "OFF");
  else if (v < 1) snprintf(buf, n, "%.2f%s", v, s.unit);
  else          snprintf(buf, n, "%.0f%s", v, s.unit);
}

// CONFIG page cursor
int  cfgSel  = 0;       // highlighted row
bool cfgEdit = false;   // true = turning the knob changes the value
