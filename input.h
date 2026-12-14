#pragma once
// =====================================================================
//  INPUT: 3-position rotary page switch
//  centre pin -> GND, positions -> GP6 / GP7 / GP8 (STATS / GRAPH / CONFIG)
//  the selected position reads LOW; on power-up the first call picks up
//  wherever the knob already is
// =====================================================================

// returns true if the page changed
bool pollPageSwitch() {
  static bool wasLow[3] = {false, false, false};
  static uint32_t lastChange[3] = {0, 0, 0};
  bool changed = false;
  for (int i = 0; i < 3; i++) {
    bool low = digitalRead(PAGE_SWITCH[i]) == LOW;
    if (low != wasLow[i] && millis() - lastChange[i] > (uint32_t)DEBOUNCE_MS) {
      wasLow[i] = low;
      lastChange[i] = millis();
      if (low && page != i) { page = i; changed = true; }
    }
  }
  return changed;
}
