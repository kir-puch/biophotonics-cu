#include <Arduino_GFX_Library.h>

#define TFT_SCK  10
#define TFT_MOSI 11
#define TFT_MISO 12
#define TFT_CS   13
#define TFT_DC   14   // LCD_RS on the board
#define TFT_RST  15
#define TFT_BL   9    // LED

#define POT_PIN  28   // must be 26, 27 or 28: the only analog pins

#define SPI_SPEED 75'000'000

Arduino_DataBus *bus = new Arduino_RPiPicoSPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, TFT_MISO, spi1);
Arduino_GFX *gfx = new Arduino_ST7796(bus, TFT_RST, 3 /* landscape */, true /* IPS */);

const int STEPS     = 16;   // number of brightness steps on the pot
const int MIN_LEVEL = 40;   // darkest level (0..255), so the screen never goes fully black

uint8_t uiLevel = 255;      // current brightness, 0..255

// every UI colour goes through this, so it follows the brightness setting
uint16_t ui(uint8_t r, uint8_t g, uint8_t b) {
  return RGB565(r * uiLevel / 255, g * uiLevel / 255, b * uiLevel / 255);
}

void redrawAll() {
  // colour bars: white, yellow, cyan, green, magenta, red, blue, black
  const uint8_t bars[8][3] = {
    {255, 255, 255}, {255, 255, 0}, {0, 255, 255}, {0, 255, 0},
    {255, 0, 255},   {255, 0, 0},   {0, 0, 255},   {0, 0, 0}
  };
  int W = gfx->width(), H = gfx->height();
  for (int i = 0; i < 8; i++)
    gfx->fillRect(i * W / 8, 60, W / 8, H - 60, ui(bars[i][0], bars[i][1], bars[i][2]));

  // label strip at the top
  gfx->fillRect(0, 0, W, 60, RGB565_BLACK);
  gfx->setTextSize(3);
  gfx->setTextColor(ui(0, 255, 0));
  gfx->setCursor(10, 20);
  gfx->printf("BRIGHTNESS %3d", uiLevel);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);       // readings 0..4095

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);     // backlight always fully on: dimming is done in the colours

  gfx->begin(SPI_SPEED);
}

void loop() {
  static float smooth = analogRead(POT_PIN);
  smooth += (analogRead(POT_PIN) - smooth) * 0.1f;     // smoothing

  int step = constrain((int)smooth * STEPS / 4096, 0, STEPS - 1);
  static int lastStep = -1;
  if (step != lastStep) {                               // redraw only when the step changes
    lastStep = step;
    float pos = (step + 1) / (float)STEPS;              // 0..1
    uiLevel = MIN_LEVEL + (uint8_t)(pos * pos * (255 - MIN_LEVEL));  // brightness curve
    redrawAll();
  }

  Serial.printf("pot:%d level:%d\n", (int)smooth, uiLevel);
  delay(5);
}