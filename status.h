#pragma once
// =====================================================================
//  UI STATE + STATUS
// =====================================================================

int page = PAGE_STATS;               // set from the rotary switch on the first loop
Sample lastSample = {0, 0, false};
uint16_t lastEcgRaw = 2048;
bool lastLeadsOff = true;
uint32_t lastDataMs = 0;
uint32_t lastBeatMs = 0;

int currentStatus() {
  if (!sensorReady)                return ST_WAIT;
  if (millis() - lastDataMs > 500) return ST_LOST;
  if (sensorMode == MODE_ECG) {
    if (lastLeadsOff)                                              return ST_LEADS;
    if (lastEcgRaw < ADC_CLIP_LO || lastEcgRaw > ADC_CLIP_HI)      return ST_CLIP;
    if (ecgRate.bpm <= 0)                                          return ST_MEAS;
    return ST_OK;
  }
  if (lastSample.ir >= SATURATED || lastSample.red >= SATURATED)   return ST_SAT;
  if (lastSample.ir < FINGER_THRESHOLD)                            return ST_FINGER;
  if (ppgRate.bpm <= 0 || piWin.count < MIN_BEATS_TO_SHOW)         return ST_MEAS;
  return ST_OK;
}
