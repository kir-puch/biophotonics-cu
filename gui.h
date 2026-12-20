#pragma once
// =====================================================================
//  DRAWING
// =====================================================================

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

void valueLine(int y, uint16_t color, const char *text, const char *note) {
  mainC->setTextSize(4);
  mainC->setTextColor(color);
  mainC->setCursor(150, y);
  mainC->print(text);
  if (note) {
    mainC->setTextSize(1);
    mainC->setTextColor(colDim());
    mainC->setCursor(152, y + 35);
    mainC->print(note);
  }
}

// ---------- pages (main area) ----------

// combined mode: the two sensors side by side
void statLine(int y, uint16_t color, const char *text, const char *note) {
  mainC->setTextSize(3);
  mainC->setTextColor(color);
  mainC->setCursor(150, y);
  mainC->print(text);
  if (note) {
    mainC->setTextSize(1);
    mainC->setTextColor(colDim());
    mainC->setCursor(152, y + 26);
    mainC->print(note);
  }
}

void drawStatsBoth() {
  int se = ecgStatus(), sp = ppgStatus();
  bool eOk = se == ST_OK, pOk = sp == ST_OK;
  char buf[24];

  if (eOk) snprintf(buf, sizeof(buf), "ECG %3.0f", ecgRate.bpm); else snprintf(buf, sizeof(buf), "ECG  --");
  statLine(10, ui(60, 220, 60), buf, "from the ECG R spikes, bpm");
  if (pOk) snprintf(buf, sizeof(buf), "PPG %3.0f", ppgRate.bpm); else snprintf(buf, sizeof(buf), "PPG  --");
  statLine(52, colRed(), buf, "from the finger pulse, bpm");
  if (eOk && pOk) snprintf(buf, sizeof(buf), "DIFF %+.0f", ppgRate.bpm - ecgRate.bpm); else snprintf(buf, sizeof(buf), "DIFF --");
  statLine(94, colLine(), buf, "PPG minus ECG, bpm");
  if (pOk && SHOW_SPO2) {
    float spo2 = constrain(SPO2_A - SPO2_B * rWin.median(), 0.0f, 100.0f);
    snprintf(buf, sizeof(buf), "SPO2 %2.0f", spo2);
  } else snprintf(buf, sizeof(buf), "SPO2 --");
  statLine(136, colGreen(), buf, "uncalibrated");
  if (eOk && pOk && pttWin.count >= MIN_BEATS_TO_SHOW) snprintf(buf, sizeof(buf), "PTT %.0fms", pttWin.median());
  else snprintf(buf, sizeof(buf), "PTT --");
  statLine(178, colBlue(), buf, "R spike to finger pulse peak");

  // per-sensor status
  mainC->setTextSize(2);
  mainC->setTextColor(statusColor(se));
  mainC->setCursor(150, 222);
  mainC->print("ECG: "); mainC->print(STATUS_SHORT[se]);
  mainC->setTextColor(statusColor(sp));
  mainC->setCursor(150, 246);
  mainC->print("PPG: "); mainC->print(STATUS_SHORT[sp]);
}

void drawStatsPage(int st) {
  mainC->fillScreen(RGB565_BLACK);

  int cx = 75;
  uint16_t fc = colLine();
  mainC->drawCircle(cx, 55, 22, fc);
  mainC->drawCircle(cx, 55, 21, fc);
  thickLine(mainC, cx, 77, cx, 165, fc);
  thickLine(mainC, cx, 95, cx - 42, 145, fc);
  thickLine(mainC, cx, 95, cx + 42, 145, fc);
  thickLine(mainC, cx, 165, cx - 32, 240, fc);
  thickLine(mainC, cx, 165, cx + 32, 240, fc);

  bool flash = st == ST_OK && millis() - lastBeatMs < (uint32_t)BEAT_FLASH_MS;
  if (flash) mainC->fillCircle(cx + 9, 108, 8, ui(255, 70, 70));
  else       mainC->drawCircle(cx + 9, 108, 8, ui(140, 50, 50));

  bool ok = st == ST_OK;
  char buf[24];

  if (sensorMode == MODE_BOTH) {
    drawStatsBoth();
    mainC->flush();
    return;
  }

  if (sensorMode == MODE_ECG) {
    if (ok) snprintf(buf, sizeof(buf), "BPM %3.0f", ecgRate.bpm); else snprintf(buf, sizeof(buf), "BPM  --");
    valueLine(30, colRed(), buf, nullptr);
    float rr = ecgRate.expected() * 1000.0f / ECG_FS;
    if (ok) snprintf(buf, sizeof(buf), "RR %.0fms", rr); else snprintf(buf, sizeof(buf), "RR   --");
    valueLine(95, colGreen(), buf, "time between beats (median)");
    if (ok) snprintf(buf, sizeof(buf), "HRV %.0fms", ecgRate.rmssdMs()); else snprintf(buf, sizeof(buf), "HRV  --");
    valueLine(160, colBlue(), buf, "beat-to-beat variability (RMSSD)");
  } else {
    if (ok) snprintf(buf, sizeof(buf), "BPM %3.0f", ppgRate.bpm); else snprintf(buf, sizeof(buf), "BPM  --");
    valueLine(30, colRed(), buf, nullptr);
    if (ok && SHOW_SPO2) {
      float spo2 = constrain(SPO2_A - SPO2_B * rWin.median(), 0.0f, 100.0f);
      snprintf(buf, sizeof(buf), "SPO2 %2.0f", spo2);
    } else snprintf(buf, sizeof(buf), "SPO2 --");
    valueLine(95, colGreen(), buf, "uncalibrated");
    if (ok) snprintf(buf, sizeof(buf), "PI %.2f", piWin.median()); else snprintf(buf, sizeof(buf), "PI   --");
    valueLine(160, colBlue(), buf, nullptr);
  }

  if (!ok) {
    mainC->setTextColor(statusColor(st));
    mainC->setTextSize(2);
    mainC->setCursor(150, 235);
    mainC->print(STATUS_LONG[st]);
  }
  mainC->flush();
}

// PPG trace in a lane, scaled to the actual min/max so peaks and markers stay inside the lane.
// nShow = how many of the newest samples to show (fewer = same time span as the ECG window)
void drawTrace(const std::array<float, HIST> &h, int laneTop, int laneH, uint16_t color, bool peaks, int nShow = HIST) {
  if (filled < 2) return;
  int n = min((int)filled, nShow);
  int first = (int)filled - n;
  float lo = h[first], hi = h[first];
  for (int i = first + 1; i < (int)filled; i++) { lo = min(lo, h[i]); hi = max(hi, h[i]); }
  float range = max(hi - lo, MIN_TRACE_RANGE);
  float mid = (hi + lo) / 2;
  auto yOf = [&](float v) {
    int y = laneTop + laneH / 2 - (int)((v - mid) / range * (laneH - 16));
    return constrain(y, laneTop + 2, laneTop + laneH - 3);
  };
  // newest sample at the right edge, like the ECG trace
  int offset = nShow - n;
  auto xOf = [&](int i) { return (i - first + offset) * (MAIN_W - 1) / (nShow - 1); };
  for (int i = first + 1; i < (int)filled; i++) {
    int x0 = xOf(i - 1), x1 = xOf(i);
    int y0 = yOf(h[i - 1]), y1 = yOf(h[i]);
    mainC->drawLine(x0, y0, x1, y1, color);
    mainC->drawLine(x0, y0 + 1, x1, y1 + 1, color);
    if (peaks && peakHist[i]) mainC->fillCircle(x1, y1, 5, ui(255, 255, 255));
  }
}

void drawEcgTrace(int top, int h) {
  if (ecgFilled < 2) return;
  float lo = ecgHist[0], hi = ecgHist[0];
  for (size_t i = 1; i < ecgFilled; i++) { lo = min(lo, ecgHist[i]); hi = max(hi, ecgHist[i]); }
  float range = max(hi - lo, ECG_MIN_RANGE);
  float mid = (hi + lo) / 2;
  auto yOf = [&](float v) {
    int y = top + h / 2 - (int)((v - mid) / range * (h - 40));
    return constrain(y, top + 2, top + h - 3);
  };
  uint16_t c = ui(60, 220, 60);
  for (size_t i = 1; i < ecgFilled; i++) {
    int x0 = (i - 1) * (MAIN_W - 1) / (ECG_HIST - 1), x1 = i * (MAIN_W - 1) / (ECG_HIST - 1);
    int y0 = yOf(ecgHist[i - 1]), y1 = yOf(ecgHist[i]);
    mainC->drawLine(x0, y0, x1, y1, c);
    mainC->drawLine(x0, y0 + 1, x1, y1 + 1, c);
    mainC->drawLine(x0 + 1, y0, x1 + 1, y1, c);       // third pass: thicker line
  }
  for (size_t i = 0; i < ecgFilled; i++)
    if (ecgPeak[i]) {
      int x = i * (MAIN_W - 1) / (ECG_HIST - 1);
      mainC->fillCircle(x, yOf(ecgHist[i]), 5, ui(255, 255, 255));
    }
}

void laneLabel(int x, int y, uint16_t c, const char *text) {
  mainC->setTextSize(2);
  mainC->setTextColor(c);
  mainC->setCursor(x, y);
  mainC->print(text);
}

void laneStatus(int x, int y, int st) {
  if (st == ST_OK || st == ST_MEAS) return;
  mainC->setTextSize(2);
  mainC->setTextColor(statusColor(st));
  mainC->setCursor(x, y);
  mainC->print(STATUS_LONG[st]);
}

void drawGraphPage(int st) {
  mainC->fillScreen(RGB565_BLACK);
  if (sensorMode == MODE_ECG) {
    drawEcgTrace(0, MAIN_H);
    laneLabel(6, 6, ui(60, 220, 60), "ECG");
    laneStatus(60, 6, st);
  } else if (sensorMode == MODE_PPG) {
    mainC->drawFastHLine(0, LANE_H, MAIN_W, ui(0, 70, 0));
    drawTrace(irHist,  0,      LANE_H, ui(200, 0, 0),   true);
    drawTrace(redHist, LANE_H, LANE_H, ui(255, 60, 60), false);
    laneLabel(6, 6, ui(200, 0, 0), "IR");
    laneLabel(6, LANE_H + 6, ui(255, 60, 60), "RED");
    laneStatus(60, 6, st);
  } else {
    // combined: same time span in both lanes, newest at the right edge
    mainC->drawFastHLine(0, LANE_H, MAIN_W, ui(0, 70, 0));
    drawEcgTrace(0, LANE_H);
    drawTrace(irHist, LANE_H, LANE_H, ui(200, 0, 0), true, BOTH_PPG_SHOW);
    laneLabel(6, 6, ui(60, 220, 60), "ECG");
    laneLabel(6, LANE_H + 6, ui(200, 0, 0), "PPG");
    laneStatus(60, 6, ecgStatus());
    laneStatus(60, LANE_H + 6, ppgStatus());
  }
  mainC->flush();
}

void drawConfigPage() {
  mainC->fillScreen(RGB565_BLACK);
  mainC->setTextSize(2);
  mainC->setTextColor(colGreen());
  mainC->setCursor(14, 8);
  mainC->print("SETTINGS");

  char buf[24];
  const int top = 34, rowH = 22;
  for (int i = 0; i < S_COUNT; i++) {
    const Setting &s = settings[i];
    int y = top + i * rowH;
    bool sel = i == cfgSel, edit = sel && cfgEdit;
    if (edit)     mainC->fillRect(6, y - 5, MAIN_W - 12, rowH - 2, colGreen());
    else if (sel) mainC->drawRect(6, y - 5, MAIN_W - 12, rowH - 2, colLine());

    mainC->setTextColor(edit ? RGB565_BLACK : colLine());
    mainC->setCursor(14, y);
    mainC->print(s.name);

    formatSetting(s, buf, sizeof(buf));
    mainC->setTextColor(edit ? RGB565_BLACK : colAmber());
    mainC->setCursor(MAIN_W - 16 - (int)strlen(buf) * 12, y);
    mainC->print(buf);
  }

  mainC->setTextSize(1);
  mainC->setTextColor(colDim());
  mainC->setCursor(14, MAIN_H - 14);
  mainC->print(cfgEdit ? "TURN: change value   PRESS: done" : "TURN: choose   PRESS: edit   (reset on unplug)");
  mainC->flush();
}

// ---------- permanent frame ----------

void drawSide(int st) {
  sideC->fillScreen(RGB565_BLACK);
  sideC->drawFastVLine(0, 0, MAIN_H, colLine());
  sideC->setTextColor(colLine());
  centerText(sideC, "SENSOR", 0, SIDE_W, 12, 2);

  const char *modes[3] = {"PPG", "ECG", "BOTH"};
  for (int i = 0; i < 3; i++) {
    int y = 36 + i * 36;
    if (i == sensorMode) {
      sideC->fillRoundRect(10, y, SIDE_W - 20, 30, 6, colGreen());
      sideC->setTextColor(RGB565_BLACK);
    } else {
      sideC->drawRoundRect(10, y, SIDE_W - 20, 30, 6, colDim());
      sideC->setTextColor(colDim());
    }
    centerText(sideC, modes[i], 0, SIDE_W, y + 8, 2);
  }

  sideC->drawFastHLine(10, 146, SIDE_W - 20, colDim());
  sideC->setTextColor(colLine());
  centerText(sideC, "STATUS", 0, SIDE_W, 158, 2);
  auto statusRow = [&](int y, int s, const char *label) {
    if (label) {
      sideC->setTextSize(1);
      sideC->setTextColor(colDim());
      sideC->setCursor(12, y - 12);
      sideC->print(label);
    }
    sideC->fillCircle(18, y + 7, 6, statusColor(s));
    sideC->setTextColor(statusColor(s));
    sideC->setTextSize(2);
    sideC->setCursor(30, y);
    sideC->print(STATUS_SHORT[s]);
  };
  if (sensorMode == MODE_BOTH) {
    statusRow(198, ecgStatus(), "ECG");
    statusRow(240, ppgStatus(), "PPG");
  } else {
    statusRow(186, st, nullptr);
  }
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
