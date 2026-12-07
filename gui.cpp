#include "gui.h"
#include <Arduino_GFX_Library.h>

#define DISPLAY_WIDTH  480
#define DISPLAY_HEIGHT 320
#define SPI_SPEED 75'000'000

#define TFT_CS   17
#define TFT_SCK  18
#define TFT_MOSI 19
#define TFT_DC   20
#define TFT_RST  21
#define TFT_BL   22

#define RGB565_IR RGB565(168, 0, 0)

Arduino_DataBus *bus = new Arduino_RPiPicoSPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED, spi0);
Arduino_GFX *gfx = new Arduino_ST7796(bus, TFT_RST, 1 /* landscape */, true /* IPS */);
// Arduino_Canvas *graph = new Arduino_Canvas(480, GRAPH_H, gfx, 0, DISPLAY_Y_MIN); // RAM copy of just the graph area (480 x 230 x 2 bytes = ~220 KB), shown at (0, DISPLAY_Y_MIN)

void BFB_gui_init() {
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);   // backlight on

  gfx->begin(SPI_SPEED);
  // graph->begin(GFX_SKIP_OUTPUT_BEGIN);
  gfx->fillScreen(RGB565_BLACK);
  gfx->setTextColor(RGB565_GREEN, RGB565_BLACK);
  gfx->setTextSize(2);
  gfx->setCursor(40, 20); // 40 140 is middle ish
  gfx->print("bfb: waiting\n");
}

void BFB_gui_loop() {
  gfx->printf("bfb: %d              \n", millis());
}

void _draw_page_select() {

}
