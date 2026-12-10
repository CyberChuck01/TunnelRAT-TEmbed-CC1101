// TFT_eSPI User_Setup for the LilyGO T-Embed CC1101 (ESP32-S3, ST7789 170x320).
// Put this in TFT_eSPI/User_Setups/ and select it in User_Setup_Select.h, e.g.:
//   #include <User_Setups/Setup901_TunnelRAT_TEmbed_CC1101.h>
// USE_HSPI_PORT + 80MHz is the key to a working display on the S3.
#define USER_SETUP_ID 901
#define ST7789_DRIVER
#define TFT_WIDTH  170
#define TFT_HEIGHT 320
#define TFT_INVERSION_ON
#define USE_HSPI_PORT
#define TFT_MISO 10
#define TFT_MOSI 9
#define TFT_SCLK 11
#define TFT_CS   41
#define TFT_DC   16
#define TFT_RST  40
#define TFT_BL   21
#define TFT_BACKLIGHT_ON HIGH
#define LOAD_GLCD
#define LOAD_GFXFF
#define SMOOTH_FONT
#define SPI_FREQUENCY       80000000
#define SPI_READ_FREQUENCY  20000000
