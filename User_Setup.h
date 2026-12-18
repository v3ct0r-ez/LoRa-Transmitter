// =============================================================================
//  User_Setup.h — TFT_eSPI per CYD ESP32-2432S028
//  Copiare nella cartella della libreria TFT_eSPI (sostituisce User_Setup.h).
// =============================================================================

#define ILI9341_2_DRIVER       // NON ILI9341_DRIVER: sul CYD dà colori/immagine errati
#define TFT_WIDTH  240         // dimensioni NATIVE (portrait);
#define TFT_HEIGHT 320         // setRotation(1) nello sketch → 320x240 landscape
#define TFT_INVERSION_ON

#define USE_HSPI_PORT          // display su HSPI; il touch XPT2046 usa VSPI separato

#define TFT_MISO  12
#define TFT_MOSI  13
#define TFT_SCLK  14
#define TFT_CS    15
#define TFT_DC     2
#define TFT_RST   -1
#define TFT_BL    21
#define TFT_BACKLIGHT_ON HIGH

#define LOAD_GLCD
#define LOAD_FONT2
#define SMOOTH_FONT

#define SPI_FREQUENCY      40000000
#define SPI_READ_FREQUENCY 20000000
