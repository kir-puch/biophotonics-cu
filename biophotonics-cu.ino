const int POT_PIN = 28;

void setup() {
    Serial.begin(115200);
    pinMode(POT_PIN, INPUT);
    analogReadResolution(12);
}

void loop() {
    int value = analogRead(POT_PIN);

    float voltage = value * 3.3f / 4095.0f;
    float percent = value * 100.0f / 4095.0f;

    Serial.print("ADC:");
    Serial.print(value);

    Serial.print("\tVoltage:");
    Serial.print(voltage, 3);

    Serial.print("\tPosition:");
    Serial.println(percent, 1);

    delay(50);
}
