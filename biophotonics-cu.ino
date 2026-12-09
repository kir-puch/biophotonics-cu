#include <Arduino_GFX_Library.h>

#define TFT_SCK  10
#define TFT_MOSI 11
#define TFT_MISO 12
#define TFT_CS   13
#define TFT_DC   14   // LCD_RS on the board
#define TFT_RST  15
#define TFT_BL   9    // LED

#define SPI_SPEED 40'000'000

Arduino_DataBus *bus = new Arduino_RPiPicoSPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, TFT_MISO, spi1);
Arduino_GFX *gfx = new Arduino_ST7796(bus, TFT_RST, 3 /* landscape */, true /* IPS */);

void setup() {
  Serial.begin(115200);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);   // backlight on

  if (!gfx->begin(SPI_SPEED)) Serial.println("gfx->begin() failed");

  // colour bars: white, yellow, cyan, green, magenta, red, blue, black
  const uint16_t bars[] = {RGB565_WHITE, RGB565_YELLOW, RGB565_CYAN, RGB565_GREEN,
                           RGB565_MAGENTA, RGB565_RED, RGB565_BLUE, RGB565_BLACK};
  int W = gfx->width(), H = gfx->height();
  for (int i = 0; i < 8; i++) gfx->fillRect(i * W / 8, 0, W / 8, H, bars[i]);

  gfx->setTextColor(RGB565_BLACK, RGB565_WHITE);
  gfx->setTextSize(4);
  gfx->setCursor(20, 20);
  gfx->print("BFB 9000 OK");
}

void loop() {}