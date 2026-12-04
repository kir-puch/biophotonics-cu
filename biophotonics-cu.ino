#include <Wire.h>

#define SDA_PIN 4
#define SCL_PIN 5

#define MCP_ADDR 0x20

// MCP23017 registers
#define IODIRB 0x01
#define GPPUB  0x0D
#define GPIOB  0x13

// WCMCU port B
const int PIN_A   = 1;  // GPB1 - S2
const int PIN_B   = 0;  // GPB0 - S1
const int PIN_KEY = 2;  // GPB2 - KEY

const int STEPS_PER_CLICK = 4;

// Quadrature transition table
const int8_t TABLE[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

int32_t steps = 0;
uint8_t state = 0;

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

    // Initialize I2C
    Wire.setSDA(SDA_PIN);
    Wire.setSCL(SCL_PIN);
    Wire.begin();
    Wire.setClock(100000);

    // Configure port B as input
    // Enable pull-ups on GPB0, GPB1, GPB2
    if (!writeRegister(IODIRB, 0xFF) ||
        !writeRegister(GPPUB, 0b00000111)) {

        Serial.println("WCMCU connection error!");

        while (true) delay(1000);
    }

    int gpio = readRegister(GPIOB);

    if (gpio == -1) {
        Serial.println("WCMCU read error!");
        while (true) delay(1000);
    }

    state = (bitRead(gpio, PIN_A) << 1) |
             bitRead(gpio, PIN_B);

    Serial.println("WCMCU connected!");
    Serial.println("EC11 ready!");
}

void loop() {
    static int32_t lastPos = 0;

    static bool lastKey = HIGH;
    static bool rawKey = HIGH;
    static uint32_t keyTime = 0;

    // Read all encoder pins at once
    int gpio = readRegister(GPIOB);

    if (gpio == -1)
        return;

    // Read encoder channels
    uint8_t s = (bitRead(gpio, PIN_A) << 1) |
                 bitRead(gpio, PIN_B);

    steps += TABLE[(state << 2) | s];
    state = s;

    // Calculate encoder position
    int32_t pos = steps / STEPS_PER_CLICK;

    if (pos != lastPos) {
        Serial.print("position ");
        Serial.println(pos);
        lastPos = pos;
    }

    // Read encoder button
    bool key = bitRead(gpio, PIN_KEY);

    // Detect changes in raw button state
    if (key != rawKey) {
        rawKey = key;
        keyTime = millis();
    }

    // 30 ms button debounce
    if (rawKey != lastKey &&
        millis() - keyTime >= 30) {

        lastKey = rawKey;

        if (lastKey == LOW) {
            Serial.println("pressed");
        } else {
            Serial.println("released");
        }
    }
}
