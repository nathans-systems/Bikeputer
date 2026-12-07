// Bikeputer - hardware pins and tunables
#pragma once

#define FW_VERSION "0.8.0"

// ---- buttons (all pull to GND when pressed) ----
// Swap these three numbers if your buttons end up in a different physical order.
#define PIN_BTN_UP    4    // BTN1: previous / up
#define PIN_BTN_OK    5    // BTN2: select / start / pause
#define PIN_BTN_DOWN  6    // BTN3: next / down
#define PIN_BTN_BACK  0    // BOOT button: back

// ---- display (ST7789 240x240) ----
#define PIN_TFT_CS    10
#define PIN_TFT_DC    9
#define PIN_TFT_RST   8
#define PIN_TFT_BL    7    // P-FET: LOW = on (PWM inverted)
#define TFT_SPI_MODE  SPI_MODE3   // change to SPI_MODE0 if the panel stays blank

// ---- shared SPI bus ----
#define PIN_SCK       12
#define PIN_MOSI      11
#define PIN_MISO      13
#define PIN_SD_CS     14

// ---- GPS (u-blox MAX-M10S) ----
#define PIN_GPS_EN    16   // P-FET: LOW = GPS powered
#define PIN_GPS_TX    17   // ESP TX -> GPS RX
#define PIN_GPS_RX    18   // ESP RX <- GPS TX
#define GPS_BAUD      38400

// ---- I2C (BME280) ----
#define PIN_SDA       41
#define PIN_SCL       42

// ---- misc ----
#define PIN_LED       21
#define PIN_VBAT      1
#define PIN_VBUS      2
#define VBAT_RATIO    2.0f    // R17/R18 equal pair
#define VBUS_RATIO    2.0f    // 2.0 if R20 = 100K, 1.667 if R20 = 150K

// ---- ride logic ----
#define AUTOPAUSE_KMH     3.0f   // below this the ride auto-pauses
#define MAX_JUMP_M        60.0f  // ignore GPS jumps bigger than this per fix
#define GOOD_HDOP         5.0f   // fixes worse than this are ignored
#define MIN_SATS          4
#define CLIMB_HYST_M      2.0f   // ascent counter hysteresis
#define LONG_PRESS_MS     700
