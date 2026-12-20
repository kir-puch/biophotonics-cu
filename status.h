#pragma once
// =====================================================================
//  UI STATE + STATUS
// =====================================================================

int page = PAGE_STATS;
Sample lastSample = {0, 0, false, 0};
uint16_t lastEcgRaw = 2048;
bool lastLeadsOff = true;
uint32_t lastEcgDataMs = 0;
uint32_t lastPpgDataMs = 0;
uint32_t lastBeatMs = 0;          // beat of the main sensor (ECG in combined mode): LED, beep, heart
uint32_t lastPpgBeatMs = 0;

int ecgStatus() {
  if (millis() - lastEcgDataMs > 500)                         return ST_LOST;
  if (lastLeadsOff)                                           return ST_LEADS;
  if (lastEcgRaw < ADC_CLIP_LO || lastEcgRaw > ADC_CLIP_HI)   return ST_CLIP;
  if (ecgRate.bpm <= 0)                                       return ST_MEAS;
  return ST_OK;
}

int ppgStatus() {
  if (!maxRunning)                                                 return ST_WAIT;
  if (millis() - lastPpgDataMs > 500)                              return ST_LOST;
  if (lastSample.ir >= SATURATED || lastSample.red >= SATURATED)   return ST_SAT;
  if (lastSample.ir < FINGER_THRESHOLD)                            return ST_FINGER;
  if (ppgRate.bpm <= 0 || piWin.count < MIN_BEATS_TO_SHOW)         return ST_MEAS;
  return ST_OK;
}

// main status (side panel, LED, beep): the PPG in PPG mode, otherwise the ECG
int currentStatus() { return sensorMode == MODE_PPG ? ppgStatus() : ecgStatus(); }
