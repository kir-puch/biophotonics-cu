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

// PPG lane trace, scaled to the actual min/max so peaks and markers stay inside the lane
void drawTrace(const std::array<float, HIST> &h, int laneTop, uint16_t color, bool peaks) {
  if (filled < 2) return;
  float lo = h[0], hi = h[0];
  for (size_t i = 1; i < filled; i++) { lo = min(lo, h[i]); hi = max(hi, h[i]); }
  float range = max(hi - lo, MIN_TRACE_RANGE);
  float mid = (hi + lo) / 2;
  auto yOf = [&](float v) {
    int y = laneTop + LANE_H / 2 - (int)((v - mid) / range * (LANE_H - 16));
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

void drawEcgTrace() {
  if (ecgFilled < 2) return;
  float lo = ecgHist[0], hi = ecgHist[0];
  for (size_t i = 1; i < ecgFilled; i++) { lo = min(lo, ecgHist[i]); hi = max(hi, ecgHist[i]); }
  float range = max(hi - lo, ECG_MIN_RANGE);
  float mid = (hi + lo) / 2;
  auto yOf = [&](float v) {
    int y = MAIN_H / 2 - (int)((v - mid) / range * (MAIN_H - 40));
    return constrain(y, 2, MAIN_H - 3);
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

void drawGraphPage(int st) {
  mainC->fillScreen(RGB565_BLACK);
  mainC->setTextSize(2);
  if (sensorMode == MODE_ECG) {
    mainC->setTextColor(ui(60, 220, 60));
    mainC->setCursor(6, 6);
    mainC->print("ECG");
    drawEcgTrace();
  } else {
    mainC->drawFastHLine(0, LANE_H, MAIN_W, ui(0, 70, 0));
    mainC->setTextColor(ui(200, 0, 0));   mainC->setCursor(6, 6);          mainC->print("IR");
    mainC->setTextColor(ui(255, 60, 60)); mainC->setCursor(6, LANE_H + 6); mainC->print("RED");
    drawTrace(irHist,  0,      ui(200, 0, 0),   true);
    drawTrace(redHist, LANE_H, ui(255, 60, 60), false);
  }
  if (st != ST_OK && st != ST_MEAS) {
    mainC->setTextColor(statusColor(st));
    mainC->setTextSize(2);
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
  if (sensorMode == MODE_ECG) {
    line("MODE      ECG", colLine());
    snprintf(buf, sizeof(buf), "RATE      %3.0f Hz", ECG_FS);                      line(buf, colLine());
    snprintf(buf, sizeof(buf), "FILTER    %.1f-%.0f Hz", ECG_HP_HZ, ECG_LP_HZ);    line(buf, colLine());
    snprintf(buf, sizeof(buf), "NOTCH     %.0f Hz %s", MAINS_HZ, ECG_NOTCH_ENABLED ? "ON" : "OFF"); line(buf, colLine());
    snprintf(buf, sizeof(buf), "QRS BAND  %.0f-%.0f Hz", QRS_LOW_HZ, QRS_HIGH_HZ); line(buf, colLine());
    snprintf(buf, sizeof(buf), "LEADS-OFF %s", USE_LEADS_OFF ? "ON" : "OFF");      line(buf, colLine());
  } else {
    line("MODE      PPG", colLine());
    snprintf(buf, sizeof(buf), "LED IR    %4.1f mA", ampIr * 0.2f);                line(buf, colLine());
    snprintf(buf, sizeof(buf), "LED RED   %4.1f mA", ampRed * 0.2f);               line(buf, colLine());
    snprintf(buf, sizeof(buf), "RATE      %3.0f Hz", FS);                          line(buf, colLine());
    snprintf(buf, sizeof(buf), "FILTER    %.1f-%.1f Hz", HP_CUTOFF_HZ, LP_CUTOFF_HZ); line(buf, colLine());
  }
  snprintf(buf, sizeof(buf), "BPM AVG   %d beats", BPM_WINDOW_BEATS);              line(buf, colLine());
  snprintf(buf, sizeof(buf), "BRIGHT    %3d/255", uiLevel);                        line(buf, colLine());
  snprintf(buf, sizeof(buf), "SPI       %ld MHz", SPI_SPEED / 1'000'000);          line(buf, colLine());
  snprintf(buf, sizeof(buf), "FREE RAM  %d KB", rp2040.getFreeHeap() / 1024);      line(buf, colLine());
  mainC->flush();
}

// ---------- permanent frame ----------

void drawSide(int st) {
  sideC->fillScreen(RGB565_BLACK);
  sideC->drawFastVLine(0, 0, MAIN_H, colLine());
  sideC->setTextColor(colLine());
  centerText(sideC, "SENSOR", 0, SIDE_W, 12, 2);

  const char *modes[2] = {"PPG", "ECG"};
  for (int i = 0; i < 2; i++) {
    int y = 40 + i * 44;
    if (i == sensorMode) {
      sideC->fillRoundRect(10, y, SIDE_W - 20, 36, 6, colGreen());
      sideC->setTextColor(RGB565_BLACK);
    } else {
      sideC->drawRoundRect(10, y, SIDE_W - 20, 36, 6, colDim());
      sideC->setTextColor(colDim());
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
