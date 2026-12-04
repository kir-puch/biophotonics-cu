#include <Wire.h>

#define ECG_PIN 26
#define SDA_PIN 4
#define SCL_PIN 5

#define MCP_ADDR 0x20
#define IODIRA   0x00
#define GPIOA    0x12

// true  - Serial Plotter
// false - Serial Monitor
const bool PLOTTER_MODE = true;

// Sampling period: 4 ms (250 Hz)
const uint32_t SAMPLE_PERIOD = 4000;

uint32_t lastSample = 0;

// Write to MCP23017 register
bool writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MCP_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

// Read MCP23017 register
int readRegister(uint8_t reg) {
    Wire.beginTransmission(MCP_ADDR);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
        return -1;

    if (Wire.requestFrom(MCP_ADDR, 1) != 1)
        return -1;

    return Wire.read();
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    // I2C initialization
    Wire.setSDA(SDA_PIN);
    Wire.setSCL(SCL_PIN);
    Wire.begin();
    Wire.setClock(100000);

    // ADC initialization
    pinMode(ECG_PIN, INPUT);
    analogReadResolution(12);

    // Configure MCP23017 port A as input
    bool connected = writeRegister(IODIRA, 0xFF);

    if (!PLOTTER_MODE) {
        if (connected) {
            Serial.println("WCMCU connected!");
        } else {
            Serial.println("WCMCU connection error!");
        }

        Serial.println("AD8232 started!");
    }
}

void loop() {
    // Maintain approximately 250 Hz sampling
    uint32_t now = micros();

    if (now - lastSample < SAMPLE_PERIOD)
        return;

    lastSample = now;

    // Read ECG signal
    int ecg = analogRead(ECG_PIN);
    float voltage = ecg * 3.3f / 4095.0f;

    // Read electrode status
    int gpio = readRegister(GPIOA);

    int loMinus = (gpio == -1) ? -1 : bitRead(gpio, 0);
    int loPlus  = (gpio == -1) ? -1 : bitRead(gpio, 1);

    // SERIAL PLOTTER
    if (PLOTTER_MODE) {
        Serial.print("ECG:");
        Serial.print(voltage, 4);

        Serial.print("\tLO_minus:");
        Serial.print(loMinus);

        Serial.print("\tLO_plus:");
        Serial.println(loPlus);
    }

    // SERIAL MONITOR
    else {
        Serial.print("ECG: ");
        Serial.print(ecg);

        Serial.print(" | Voltage: ");
        Serial.print(voltage, 3);

        Serial.print(" V | LO-: ");
        Serial.print(loMinus);

        Serial.print(" | LO+: ");
        Serial.print(loPlus);

        if (gpio == -1) {
            Serial.println(" | I2C error");
        } else if (loMinus || loPlus) {
            Serial.println(" | Electrodes disconnected");
        } else {
            Serial.println(" | Electrodes OK");
        }
    }
}
