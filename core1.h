#pragma once
// =====================================================================
//  CORE 1: sensors and the I2C bus
//  All ADC reads and all I2C traffic (MAX30102 + MCP23017) happen here,
//  so the two cores never fight over the ADC or the bus.
// =====================================================================

MAX30105 sensor;
bool maxInited = false;
uint32_t lastMaxSampleMs = 0;

// ---------- MCP23017 ----------
constexpr uint8_t MCP_IODIRA = 0x00, MCP_IODIRB = 0x01, MCP_GPPUA = 0x0C, MCP_GPPUB = 0x0D,
                  MCP_GPIOA = 0x12, MCP_OLATA = 0x14;
uint8_t ledShown = 0;

bool expWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

int expRead(uint8_t reg) {
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(MCP_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

uint8_t ledPortValue(uint8_t mask) { return EXP_LED_ACTIVE_LOW ? (uint8_t)~mask : mask; }

bool expanderBegin() {
  uint8_t ledBits = 0;
  for (int i = 0; i < 3; i++) ledBits |= 1 << EXP_LED_BIT[i];
  if (!expWrite(MCP_OLATA, ledPortValue(0))) return false;   // LEDs off before they become outputs
  if (!expWrite(MCP_IODIRA, (uint8_t)~ledBits)) return false; // port A: LED pins outputs, rest inputs
  if (!expWrite(MCP_GPPUA, (uint8_t)~ledBits)) return false;  // pull-ups on the inputs (encoder)
  if (!expWrite(MCP_IODIRB, 0xFF)) return false;              // port B unused: inputs
  if (!expWrite(MCP_GPPUB, 0xFF)) return false;               // with pull-ups so nothing floats
  int g = expRead(MCP_GPIOA);
  if (g < 0) return false;
  expInputs = g;
  encState = (((g >> EXP_ENC_A_BIT) & 1) << 1) | ((g >> EXP_ENC_B_BIT) & 1);
  ledShown = 0;
  return true;
}

void expanderService() {
  static uint32_t lastPoll = 0, lastRetry = 0;
  uint32_t now = micros();
  if (now - lastPoll < EXP_POLL_US) return;
  lastPoll = now;

  if (!expanderOk) {                                   // not found: retry once a second
    if (millis() - lastRetry < 1000) return;
    lastRetry = millis();
    expanderOk = expanderBegin();
    return;
  }
  int g = expRead(MCP_GPIOA);
  if (g < 0) { expanderOk = false; return; }
  static int prevG = -1;
  if (g != prevG) { prevG = g; return; }   // accept a value only after two identical reads 2 ms apart
  expInputs = g;
  encDecode(g);

  uint8_t want = deviceOn ? ledRequest : 0;
  if (want != ledShown && expWrite(MCP_OLATA, ledPortValue(want))) ledShown = want;
}

// ---------- MAX30102 ----------
// Started when the switch selects PPG, put to sleep (LEDs off) otherwise.
// Unplugged or missing: retried once a second, the screen shows "connect sensor".
void maxService(bool wanted) {
  static uint32_t lastTry = 0;
  if (!wanted) {
    if (maxRunning) { sensor.shutDown(); maxRunning = false; }
    return;
  }
  if (maxRunning) return;
  if (lastTry != 0 && millis() - lastTry < 1000) return;
  lastTry = millis();

  if (!maxInited) {
    if (!sensor.begin(Wire, I2C_HZ)) return;          // not connected
    sensor.setup(LED_START_CURRENT, SAMPLE_AVERAGE, 2, SENSOR_RATE, PULSE_WIDTH, ADC_RANGE);
    ampIr = ampRed = LED_START_CURRENT;
    maxInited = true;
  } else {
    sensor.wakeUp();
    sensor.clearFIFO();
  }
  lastMaxSampleMs = millis();
  maxRunning = true;
}

// ---------- shared helpers ----------
void readPotIfDue() {
  static uint32_t lastPot = 0;
  if (millis() - lastPot >= 20) {
    lastPot = millis();
    potRaw = analogRead(POT_PIN);
  }
}

bool adjust(volatile uint8_t &amp, uint32_t avg) {
  uint8_t a = amp;
  if (avg > AGC_TARGET_HI && a > AGC_MIN) {
    amp = max<int>(AGC_MIN, a * 3 / 4);
    return true;
  }
  if (avg < AGC_TARGET_LO && avg > FINGER_THRESHOLD && a < AGC_MAX) {
    amp = min<int>(AGC_MAX, a * 4 / 3 + 1);
    return true;
  }
  return false;
}

// read whatever the MAX30102 has ready (one or two samples per call at 100 Hz)
void ppgPoll() {
  static uint32_t sumIr = 0, sumRed = 0;
  static int count = 0;
  static bool changed = false;

  sensor.check();
  while (sensor.available()) {
    Sample s = { sensor.getFIFORed(), sensor.getFIFOIR(), changed, micros() };
    changed = false;
    lastMaxSampleMs = millis();
    queue_try_add(&sampleQueue, &s);
    sensor.nextSample();

    if (!AGC_ENABLED) continue;
    sumIr += s.ir; sumRed += s.red;
    if (++count >= AGC_PERIOD) {
      bool c1 = adjust(ampIr,  sumIr / count);
      bool c2 = adjust(ampRed, sumRed / count);
      if (c1) sensor.setPulseAmplitudeIR(ampIr);
      if (c2) sensor.setPulseAmplitudeRed(ampRed);
      changed = c1 || c2;
      sumIr = sumRed = 0; count = 0;
    }
  }
  if (millis() - lastMaxSampleMs > 1000) {             // no data for 1 s: unplugged -> start over
    maxRunning = false;
    maxInited = false;
  }
}

// ---------- sampling loops ----------
void ecgSampleLoop(bool withPpg) {
  static uint32_t next = micros();
  while ((int32_t)(micros() - next) < 0) { }          // wait for the next 4 ms tick
  next += ECG_PERIOD_US;
  if ((int32_t)(micros() - next) > (int32_t)(10 * ECG_PERIOD_US)) next = micros();  // far behind: resync

  EcgSample s;
  s.t = micros();
  s.v = analogRead(ECG_PIN);
  s.leadsOff = digitalRead(LO_PLUS) == HIGH || digitalRead(LO_MINUS) == HIGH;   // raw; core 0 filters it
  queue_try_add(&ecgQueue, &s);
  readPotIfDue();
  expanderService();                                   // ~0.1 ms, well inside the 4 ms tick
  if (withPpg && maxRunning) ppgPoll();                // combined mode: MAX30102 between ECG ticks
}

void ppgSampleLoop() {
  readPotIfDue();
  expanderService();
  if (!maxRunning) { delay(1); return; }
  ppgPoll();
}

void setup1() {
  while (!queueReady) delay(1);
  analogReadResolution(12);
  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);
  potRaw = analogRead(POT_PIN);

  Wire.setSDA(I2C_SDA);
  Wire.setSCL(I2C_SCL);
  Wire.begin();
  Wire.setClock(I2C_HZ);
  expanderOk = expanderBegin();
}

void loop1() {
  int mode = sensorMode;
  maxService((mode == MODE_PPG || mode == MODE_BOTH) && deviceOn);
  if (mode == MODE_PPG) ppgSampleLoop();
  else                  ecgSampleLoop(mode == MODE_BOTH);
}
