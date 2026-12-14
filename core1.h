#pragma once
// =====================================================================
//  CORE 1: sensors (all ADC reads happen here: one ADC, one core)
// =====================================================================

MAX30105 sensor;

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

void ecgSampleLoop() {
  static uint32_t next = micros();
  while ((int32_t)(micros() - next) < 0) { }          // wait for the next 4 ms tick
  next += ECG_PERIOD_US;
  if ((int32_t)(micros() - next) > (int32_t)(10 * ECG_PERIOD_US)) next = micros();  // far behind: resync

  EcgSample s;
  s.v = analogRead(ECG_PIN);
  s.leadsOff = USE_LEADS_OFF && (digitalRead(LO_PLUS) == HIGH || digitalRead(LO_MINUS) == HIGH);
  queue_try_add(&ecgQueue, &s);
  readPotIfDue();
}

void ppgSampleLoop() {
  static uint32_t sumIr = 0, sumRed = 0;
  static int count = 0;
  static bool changed = false;

  readPotIfDue();
  sensor.check();
  while (sensor.available()) {
    Sample s = { sensor.getFIFORed(), sensor.getFIFOIR(), changed };
    changed = false;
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
}

void setup1() {
  while (!queueReady) delay(1);
  analogReadResolution(12);
  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);
  potRaw = analogRead(POT_PIN);

  if (sensorMode == MODE_PPG) {
    Wire.setSDA(I2C_SDA);
    Wire.setSCL(I2C_SCL);
    Wire.begin();
    while (!sensor.begin(Wire, I2C_SPEED_FAST)) delay(500);
    sensor.setup(LED_START_CURRENT, SAMPLE_AVERAGE, 2, SENSOR_RATE, PULSE_WIDTH, ADC_RANGE);
  }
  sensorReady = true;
}

void loop1() {
  if (sensorMode == MODE_ECG) ecgSampleLoop();
  else                        ppgSampleLoop();
}
