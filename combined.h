#pragma once
// =====================================================================
//  COMBINED MODE: ECG + PPG at the same time
//  Pulse transit time (PTT) = time from the ECG R spike to the pulse peak at the finger.
//  Each PPG peak is paired with the last R spike before it, once the ECG has caught up
//  past that moment (R spikes are confirmed ~0.25 s late). Relative measure only:
//  it includes the PPG filter delay and uses the pulse peak, not its foot.
// =====================================================================

uint32_t rTimes[8];   int rCount = 0;      // recent R spike times (micros)
uint32_t pkTimes[8];  int pkCount = 0;     // PPG peaks waiting to be paired
Rolling  pttWin(PTT_WINDOW);
uint32_t ecgNowUs = 0;                     // time of the newest ECG sample

void pushTime(uint32_t *arr, int &n, uint32_t t) {
  if (n == 8) { for (int i = 0; i < 7; i++) arr[i] = arr[i + 1]; n = 7; }
  arr[n++] = t;
}

void pttAddR(uint32_t t)    { pushTime(rTimes, rCount, t); }
void pttAddPeak(uint32_t t) { pushTime(pkTimes, pkCount, t); }

void pttService() {
  while (pkCount > 0 && (int32_t)(ecgNowUs - pkTimes[0]) > 300000) {   // ECG is 0.3 s past this peak
    uint32_t pk = pkTimes[0];
    int best = -1;
    for (int i = 0; i < rCount; i++)
      if ((int32_t)(pk - rTimes[i]) > 0) best = i;                       // last R before the peak
    if (best >= 0) {
      float ms = (pk - rTimes[best]) / 1000.0f;
      if (ms > PTT_MIN_MS && ms < PTT_MAX_MS) pttWin.push(ms);
    }
    for (int i = 0; i < pkCount - 1; i++) pkTimes[i] = pkTimes[i + 1];
    pkCount--;
  }
}

void pttReset() { rCount = pkCount = 0; pttWin.clear(); }
