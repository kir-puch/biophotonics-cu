#pragma once
// =====================================================================
//  SHARED BETWEEN CORES, DISPLAY OBJECTS, COLOURS
// =====================================================================

struct Sample    { uint32_t red, ir; bool ledChanged; uint32_t t; };   // PPG, t = micros() when read
struct EcgSample { uint16_t v; bool leadsOff; uint32_t t; };            // ECG, t = micros() when read

queue_t sampleQueue;
queue_t ecgQueue;
volatile bool queueReady  = false;
volatile uint8_t ampIr  = LED_START_CURRENT;
volatile uint8_t ampRed = LED_START_CURRENT;
volatile uint16_t potRaw = 0;          // pot reading, taken on core 1 (one ADC, one core)
volatile int sensorMode = DEFAULT_MODE;   // set by core 0 from the rotary switch
volatile bool deviceOn = true;            // red enable button
volatile bool maxRunning = false;         // MAX30102 found and running (core 1)
volatile bool expanderOk = false;         // MCP23017 answering (core 1)
volatile uint8_t expInputs = 0xFF;        // last read of expander port A (inputs are active low)
volatile uint8_t ledRequest = 0;          // expander port A LEDs wanted by core 0

Arduino_DataBus *bus = new Arduino_RPiPicoSPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, TFT_MISO, spi1);
Arduino_GFX *gfx = new Arduino_ST7796(bus, TFT_RST, ROTATION, true /* IPS */);
Arduino_Canvas *mainC   = new Arduino_Canvas(MAIN_W, MAIN_H, gfx, 0, 0);
Arduino_Canvas *sideC   = new Arduino_Canvas(SIDE_W, MAIN_H, gfx, MAIN_W, 0);
Arduino_Canvas *barC    = new Arduino_Canvas(MAIN_W, BAR_H, gfx, 0, MAIN_H);
Arduino_Canvas *cornerC = new Arduino_Canvas(SIDE_W, BAR_H, gfx, MAIN_W, MAIN_H);

uint8_t uiLevel = 255;   // brightness, applied to every colour

uint16_t ui(uint8_t r, uint8_t g, uint8_t b) {
  return RGB565(r * uiLevel / 255, g * uiLevel / 255, b * uiLevel / 255);
}
uint16_t colLine()  { return ui(200, 200, 200); }
uint16_t colDim()   { return ui(90, 90, 90); }
uint16_t colGreen() { return ui(60, 200, 60); }
uint16_t colAmber() { return ui(230, 170, 40); }
uint16_t colRed()   { return ui(255, 100, 100); }
uint16_t colBlue()  { return ui(90, 150, 255); }

uint16_t statusColor(int st) {
  if (st == ST_OK) return colGreen();
  if (st == ST_MEAS) return colAmber();
  return colRed();
}
