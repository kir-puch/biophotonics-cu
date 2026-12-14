#pragma once
// =====================================================================
//  CORE 0: processing + UI
// =====================================================================

void setup() {
  queue_init(&sampleQueue, sizeof(Sample), 64);
  queue_init(&ecgQueue, sizeof(EcgSample), 128);     // ~0.5 s of ECG
  queueReady = true;

  Serial.begin(115200);
  for (int i = 0; i < 3; i++) pinMode(PAGE_SWITCH[i], INPUT_PULLUP);
  pinMode(TOGGLE_PIN, INPUT_PULLUP);
  pinMode(BEAT_LED_PIN, OUTPUT);
  gpio_set_drive_strength(BEAT_LED_PIN, GPIO_DRIVE_STRENGTH_12MA);   // brighter LED from the pin

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW);                  // turned on by the enable button in loop()

  irCh.begin(); redCh.begin();
  ecgProc.begin();

  gfx->begin(SPI_SPEED);
  mainC->begin(GFX_SKIP_OUTPUT_BEGIN);
  sideC->begin(GFX_SKIP_OUTPUT_BEGIN);
  barC->begin(GFX_SKIP_OUTPUT_BEGIN);
  cornerC->begin(GFX_SKIP_OUTPUT_BEGIN);
  gfx->fillScreen(RGB565_BLACK);
  if (digitalRead(TOGGLE_PIN) == LOW) digitalWrite(TFT_BL, HIGH);
}

void loop() {
  static bool mainDirty = true, sideDirty = true, barDirty = true, cornerDirty = true;

  // 0. enable button (red, latching): released = everything dark, pressed = running
  static bool wasOn = true;
  bool on = digitalRead(TOGGLE_PIN) == LOW;
  if (!on) {
    if (wasOn) {                                   // just switched off
      wasOn = false;
      digitalWrite(BEAT_LED_PIN, LOW);
      digitalWrite(TFT_BL, LOW);
      gfx->fillScreen(RGB565_BLACK);
    }
    EcgSample e; Sample s;                         // throw away incoming samples
    while (queue_try_remove(&ecgQueue, &e)) { }
    while (queue_try_remove(&sampleQueue, &s)) { }
    return;
  }
  if (!wasOn) {                                    // just switched back on
    wasOn = true;
    ecgReset(); ppgReset();                        // start measuring fresh
    digitalWrite(TFT_BL, HIGH);
    mainDirty = sideDirty = barDirty = cornerDirty = true;
  }

  // 1. brightness (pot is read on core 1)
  static float potSmooth = potRaw;
  potSmooth += (potRaw - potSmooth) * 0.1f;
  int step = constrain((int)potSmooth * BRIGHTNESS_STEPS / 4096, 0, BRIGHTNESS_STEPS - 1);
  static int lastStep = -1;
  if (step != lastStep) {
    lastStep = step;
    float pos = (step + 1) / (float)BRIGHTNESS_STEPS;
    uiLevel = MIN_BRIGHTNESS + (uint8_t)(pos * pos * (255 - MIN_BRIGHTNESS));
    mainDirty = sideDirty = barDirty = cornerDirty = true;
  }

  // 2. page switch
  if (pollPageSwitch()) mainDirty = barDirty = true;

  // 3. process samples
  if (sensorMode == MODE_ECG) {
    EcgSample e;
    while (queue_try_remove(&ecgQueue, &e)) {
      lastDataMs = millis();
      lastEcgRaw = e.v;
      lastLeadsOff = e.leadsOff;
      if (e.leadsOff) { ecgReset(); continue; }    // electrode off: start over when it's back

      float disp, mwi;
      ecgProc.process(e.v, disp, mwi);
      if (ECG_INVERT) disp = -disp;
      pushEcg(disp);
      int off = ecgOnSample(mwi);
      if (off >= 0) { markRPeak(off); lastBeatMs = millis(); }
      Serial.printf("ecg:%.1f\n", disp);
    }
  } else {
    Sample s;
    while (queue_try_remove(&sampleQueue, &s)) {
      lastSample = s;
      lastDataMs = millis();
      bool bad = s.ir < FINGER_THRESHOLD || s.ir >= SATURATED || s.red >= SATURATED;
      if (bad || s.ledChanged) ppgReset();
      if (bad) continue;
      float yi = irCh.process(s.ir);
      float yr = redCh.process(s.red);
      pushHistory(yi, yr);
      int mark = ppgOnSample(yi, yr);
      if (mark >= 0) {
        int idx = (int)filled - 1 - mark;
        if (idx >= 0) peakHist[idx] = true;
        lastBeatMs = millis();
      }
    }
  }

  int st = currentStatus();
  static int lastSt = -1;
  if (st != lastSt) { lastSt = st; sideDirty = true; }

  // beat LED on the toggle button
  digitalWrite(BEAT_LED_PIN, (st == ST_OK && millis() - lastBeatMs < (uint32_t)BEAT_LED_MS) ? HIGH : LOW);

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