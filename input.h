#pragma once
// =====================================================================
//  INPUT
//  Pico pins: red enable button (GP2), rotary sensor switch (GP6-8), green page buttons (GP16-18)
//  Expander:  encoder + green button LEDs, all on port A (read on core 1, see core1.h)
// =====================================================================

// ---------- rotary switch: sensor select ----------
// centre pin -> GND, positions -> GP6 / GP7 / GP8; the selected one reads LOW
int readSensorSwitchRaw() {               // -1 = between positions
  for (int i = 0; i < 3; i++)
    if (digitalRead(SENSOR_SWITCH[i]) == LOW) return SWITCH_MODES[i];
  return -1;
}

bool pollSensorSwitch() {                 // true if the sensor mode changed
  static int candidate = -1;
  static uint32_t since = 0;
  int m = readSensorSwitchRaw();
  if (m < 0) return false;
  if (m != candidate) { candidate = m; since = millis(); return false; }
  if (m != sensorMode && millis() - since > (uint32_t)DEBOUNCE_MS) {
    sensorMode = m;
    return true;
  }
  return false;
}

// ---------- green page buttons (Pico GP16-18) ----------
bool pollPageButtons() {                  // true if the page changed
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

// ---------- EC11 encoder (on the expander) ----------
// core 1 reads the expander every 2 ms and calls encDecode(); core 0 only reads encCount
volatile int32_t encCount = 0;
uint8_t encState = 0;                     // core 1 only

void encDecode(uint8_t g) {
  static const int8_t step[16] = {0, -1, 1, 0,  1, 0, 0, -1,  -1, 0, 0, 1,  0, 1, -1, 0};
  uint8_t s = (((g >> EXP_ENC_A_BIT) & 1) << 1) | ((g >> EXP_ENC_B_BIT) & 1);
  encCount += step[(encState << 2) | s];
  encState = s;
}

int pollEncoder() {                       // whole clicks since last call (+ = clockwise)
  static int32_t used = 0;
  int32_t c = encCount;
  int d = (c - used) / ENC_STEPS_PER_DETENT;
  used += d * ENC_STEPS_PER_DETENT;
  return ENC_REVERSE ? -d : d;
}

bool pollEncoderButton() {                // true once per press
  static bool wasDown = false;
  static uint32_t lastChange = 0;
  if (!expanderOk) return false;
  bool down = !((expInputs >> EXP_ENC_KEY_BIT) & 1);
  if (down != wasDown && millis() - lastChange > (uint32_t)DEBOUNCE_MS) {
    wasDown = down;
    lastChange = millis();
    return down;
  }
  return false;
}

// ---------- applying a changed setting ----------
void applySetting(int id) {
  if (id == S_NOTCH || id == S_MAINS || id == S_HP || id == S_LP) ecgProc.setDisplayFilters();
  if (id == S_AVG) {
    ecgRate.clear();
    ecgRate.iv.cap = min((int)cfg(S_AVG), MAX_WINDOW);
  }
}

// CONFIG page: turn = move between rows, press = start/stop editing, turn while editing = change value
bool handleEncoder() {                    // true if the screen needs redrawing
  int d = pollEncoder();
  bool pressed = pollEncoderButton();
  if (page != PAGE_CONFIG) { cfgEdit = false; return false; }

  bool changed = false;
  if (pressed) { cfgEdit = !cfgEdit; changed = true; }
  if (d != 0) {
    if (cfgEdit) {
      Setting &s = settings[cfgSel];
      int ni = constrain(s.index + d, 0, s.count - 1);
      if (ni != s.index) { s.index = ni; applySetting(cfgSel); }
    } else {
      cfgSel = constrain(cfgSel + d, 0, S_COUNT - 1);
    }
    changed = true;
  }
  return changed;
}

// ---------- buzzer ----------
uint32_t beepEnd = 0;
bool beeping = false;

void buzzerIdle() { analogWrite(BUZZER_PIN, BUZZER_ACTIVE_LOW ? 255 : 0); beeping = false; }
void beepStart()  { analogWrite(BUZZER_PIN, 128); beeping = true; beepEnd = millis() + BEEP_MS; }
void beepService() { if (beeping && (int32_t)(millis() - beepEnd) >= 0) buzzerIdle(); }
