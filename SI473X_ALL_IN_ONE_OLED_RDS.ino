/*
  This sketch SHOULD work with the Chinese KIT sold on AliExpress, eBay and Amazon
  The author of this sketch and Arduino Library does not know the seller of this kit and does not have a commercial relationship with any commercial product that uses the Arduino Library.
  It is important you understand that there is no guarantee that this sketch will work correctly in your current product.
  SO, DO NOT TRY IT IF YOU DON'T KNOW WHAT ARE YOU DOING. YOU MUST BE ABLE TO GO BACK TO THE PREVIOUS VERSION IF THIS SKETCH DOES NOT WORK FOR YOU.

  The user interface and commands are different if compared with the original sketch.
  Please, read the user_manual.txt for more details about this sketch before updating your receiver.
  PLEASE, READ THE user_manual.txt FOR MORE DETAILS ABOUT THIS SKETCH BEFORE UPDATING YOUR RECEIVER.

  ATTENTION: Turn your receiver on with the encoder push button pressed at first time to RESET the eeprom content.
  ARDUINO LIBRARIES:
  1) This sketch uses the Rotary Encoder Class implementation from Ben Buxton (the source code is included together with this sketch). You do not need to install it;
  2) Tiny4kOLED Library and TinyOLED-Fonts (on your Arduino IDE, look for this library on Tools->Manage Libraries).
  3) PU2CLR SI4735 Arduino Library (on your Arduino IDE look for this library on Tools->Manage Libraries).

  ABOUT THE EEPROM:

  ATMEL says the lifetime of an EEPROM memory position is about 100,000 writes.
  For this reason, this sketch tries to avoid save unnecessary writes into the eeprom.
  Most receiver status changes are stored after 10 seconds of inactivity. Mute status is stored immediately.
  For example, if you switch the band and turn the receiver off immediately, no new information will be written into the eeprom.
  But you wait 10 seconds after changing anything, all new information will be written.

  ABOUT SSB PATCH:

  First of all, it is important to say that the SSB patch content is not part of this library. The paches used here were made available by Mr.
  Vadim Afonkin on his Dropbox repository. It is important to note that the author of this library does not encourage anyone to use the SSB patches
  content for commercial purposes. In other words, this library only supports SSB patches, the patches themselves are not part of this library.

  In this context, a patch is a piece of software used to change the behavior of the SI4735 device.
  There is little information available about patching the SI4735 or Si4732 devices. The following information is the understanding of the author of
  this project and it is not necessarily correct. A patch is executed internally (run by internal MCU) of the device.
  Usually, patches are used to fixes bugs or add improvements and new features of the firmware installed in the internal ROM of the device.
  Patches to the SI473X are distributed in binary form and have to be transferred to the internal RAM of the device by
  the host MCU (in this case Arduino). Since the RAM is volatile memory, the patch stored into the device gets lost when you turn off the system.
  Consequently, the content of the patch has to be transferred again to the device each time after turn on the system or reset the device.

  Wire up on Arduino UNO, Pro mini and SI4735-D60

  | Device name               | Device Pin / Description      |  Arduino Pin  |
  | ----------------          | ----------------------------- | ------------  |
  | Display OLED              |                               |               |
  |                           | SDA                           |     A4        |
  |                           | CLK                           |     A5        |
  |     (*1) SI4735           |                               |               |
  |                           | RESET (pin 15)                |     12        |
  |                           | SDIO (pin 18)                 |     A4        |
  |                           | SCLK (pin 17)                 |     A5        |
  |                           | SEN (pin 16)                  |    GND        |
  |     (*2) Buttons          |                               |               |
  |                           | Switch MODE (AM/LSB/AM)       |      4        |
  |                           | Banddwith                     |      5        |
  |                           | Volume                        |      6        |
  |                           | Custom button 1 (*3)          |      7        |
  |                           | Band                          |      8        |
  |                           | Custom button 2 (*3)          |      9        |
  |                           | Step                          |     10        |
  |                           | AGC / Attentuation            |     11        |
  |                           | VFO/VFO Switch (Encoder)      |     14 / A0   |
  |    Encoder (*4)           |                               |               |
  |                           | A                             |       2       |
  |                           | B                             |       3       |

   1 - You can use the SI4732-A10. Check on the SI4732 package the pins: RESET, SDIO, SCLK and SEN.
   2 - Please, read the file user_manual.txt for more detail.
   3 - You can remove this buttons from your circuit and sketch if you dont want to use them.
   4 - Some encoder devices have pins A and B inverted. So, if the clockwise and counterclockwise directions
       are not correct for you, please, invert the settings for pins A and B.

  Prototype documentation: https://pu2clr.github.io/SI4735/
  PU2CLR Si47XX API documentation: https://pu2clr.github.io/SI4735/extras/apidoc/html/

  Donate 
  If you find this project useful, consider making a donation so that the author of this library can purchase components
  and modules for improvements and testing of this library. 
  Click here to donate: https://www.paypal.com/donate/?business=LLV4PHKTXC4JW&no_recurring=0&item_name=Consider+making+a+donation.+So%2C+I+can+purchase+components+and+modules+for+improvements+and+testing+of+this+library.&currency_code=USD

  By Ricardo Lima Caratti, April  2021.
  Improved by EFWob (https://github.com/EFWob) Jan 2022.

*/

//#define DEBUG  // Comment/uncomment for disabling/enabling debug output on Serial (disabled to save flash memory)
//#define DEBUG_BUTTONS_ONLY  // If defined (in addition to DEBUG), just do DEBUG output for Buttons (radio will not play at all)

#include <SI4735.h>
#include <EEPROM.h>
#include <avr/sleep.h>
#include <avr/interrupt.h>
#include "Rotary.h"
#include "SimpleButton.h"

#include <patch_ssb_compressed.h>  // Compressed SSB patch version (saving almost 1KB)

// Minimal SSD1306 128x32 I2C driver (compact replacement for Tiny4kOLED).
#define OLED_ADDR 0x3C
#define FONT6X8 0
#define FONT8X16CAPS 1

const uint8_t oledFont[] PROGMEM = {
  // 5x7 glyphs, ASCII 32..95
  0x00, 0x00, 0x00, 0x00, 0x00,  // 32
  0x00, 0x00, 0x2f, 0x00, 0x00,  // 33
  0x00, 0x07, 0x00, 0x07, 0x00,  // 34
  0x14, 0x7f, 0x14, 0x7f, 0x14,  // 35
  0x24, 0x2a, 0x7f, 0x2a, 0x12,  // 36
  0x23, 0x13, 0x08, 0x64, 0x62,  // 37
  0x36, 0x49, 0x55, 0x22, 0x50,  // 38
  0x00, 0x05, 0x03, 0x00, 0x00,  // 39
  0x00, 0x1c, 0x22, 0x41, 0x00,  // 40
  0x00, 0x41, 0x22, 0x1c, 0x00,  // 41
  0x14, 0x08, 0x3E, 0x08, 0x14,  // 42
  0x08, 0x08, 0x3E, 0x08, 0x08,  // 43
  0x00, 0x00, 0xA0, 0x60, 0x00,  // 44
  0x08, 0x08, 0x08, 0x08, 0x08,  // 45
  0x00, 0x60, 0x60, 0x00, 0x00,  // 46
  0x20, 0x10, 0x08, 0x04, 0x02,  // 47
  0x3E, 0x51, 0x49, 0x45, 0x3E,  // 48
  0x00, 0x42, 0x7F, 0x40, 0x00,  // 49
  0x42, 0x61, 0x51, 0x49, 0x46,  // 50
  0x21, 0x41, 0x45, 0x4B, 0x31,  // 51
  0x18, 0x14, 0x12, 0x7F, 0x10,  // 52
  0x27, 0x45, 0x45, 0x45, 0x39,  // 53
  0x3C, 0x4A, 0x49, 0x49, 0x30,  // 54
  0x01, 0x71, 0x09, 0x05, 0x03,  // 55
  0x36, 0x49, 0x49, 0x49, 0x36,  // 56
  0x06, 0x49, 0x49, 0x29, 0x1E,  // 57
  0x00, 0x36, 0x36, 0x00, 0x00,  // 58
  0x00, 0x56, 0x36, 0x00, 0x00,  // 59
  0x08, 0x14, 0x22, 0x41, 0x00,  // 60
  0x14, 0x14, 0x14, 0x14, 0x14,  // 61
  0x00, 0x41, 0x22, 0x14, 0x08,  // 62
  0x02, 0x01, 0x51, 0x09, 0x06,  // 63
  0x32, 0x49, 0x59, 0x51, 0x3E,  // 64
  0x7C, 0x12, 0x11, 0x12, 0x7C,  // 65
  0x7F, 0x49, 0x49, 0x49, 0x36,  // 66
  0x3E, 0x41, 0x41, 0x41, 0x22,  // 67
  0x7F, 0x41, 0x41, 0x22, 0x1C,  // 68
  0x7F, 0x49, 0x49, 0x49, 0x41,  // 69
  0x7F, 0x09, 0x09, 0x09, 0x01,  // 70
  0x3E, 0x41, 0x49, 0x49, 0x7A,  // 71
  0x7F, 0x08, 0x08, 0x08, 0x7F,  // 72
  0x00, 0x41, 0x7F, 0x41, 0x00,  // 73
  0x20, 0x40, 0x41, 0x3F, 0x01,  // 74
  0x7F, 0x08, 0x14, 0x22, 0x41,  // 75
  0x7F, 0x40, 0x40, 0x40, 0x40,  // 76
  0x7F, 0x02, 0x0C, 0x02, 0x7F,  // 77
  0x7F, 0x04, 0x08, 0x10, 0x7F,  // 78
  0x3E, 0x41, 0x41, 0x41, 0x3E,  // 79
  0x7F, 0x09, 0x09, 0x09, 0x06,  // 80
  0x3E, 0x41, 0x51, 0x21, 0x5E,  // 81
  0x7F, 0x09, 0x19, 0x29, 0x46,  // 82
  0x46, 0x49, 0x49, 0x49, 0x31,  // 83
  0x01, 0x01, 0x7F, 0x01, 0x01,  // 84
  0x3F, 0x40, 0x40, 0x40, 0x3F,  // 85
  0x1F, 0x20, 0x40, 0x20, 0x1F,  // 86
  0x3F, 0x40, 0x38, 0x40, 0x3F,  // 87
  0x63, 0x14, 0x08, 0x14, 0x63,  // 88
  0x07, 0x08, 0x70, 0x08, 0x07,  // 89
  0x61, 0x51, 0x49, 0x45, 0x43,  // 90
  0x00, 0x7F, 0x41, 0x41, 0x00,  // 91
  0x02, 0x04, 0x08, 0x10, 0x20,  // 92
  0x00, 0x41, 0x41, 0x7F, 0x00,  // 93
  0x04, 0x02, 0x01, 0x02, 0x04,  // 94
  0x40, 0x40, 0x40, 0x40, 0x40   // 95
};

// Band scale geometry: horizontal line on page 1 (rows 8..15),
// between the SM indicator (x=0..23) and the step indicator (x=98..127).
#define SCALE_X0 26
#define SCALE_X1 97
#define SCALE_W (SCALE_X1 - SCALE_X0 + 1)
#define SCALE_PAGE 1
#define SCALE_LINE_BIT 0x08  // centre row of page 1 (y=11)
#define SCALE_MARK_BITS 0x7F  // 3x7 vertical marker across the scale line

struct OLED {
  uint8_t x, y;
  bool inv;

  __attribute__((noinline)) void cmd(uint8_t c) {
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x00);
    Wire.write(c);
    Wire.endTransmission();
  }
  __attribute__((noinline)) void cmd2(uint8_t a, uint8_t b) {
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x00);
    Wire.write(a);
    Wire.write(b);
    Wire.endTransmission();
  }
  __attribute__((noinline)) void pos(uint8_t px, uint8_t py) {
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x00);
    Wire.write(0xB0 | py);
    Wire.write(0x10 | (px >> 4));
    Wire.write(px & 0x0F);
    Wire.endTransmission();
  }
  __attribute__((noinline)) void begin() {
    Wire.begin();
    cmd(0xC8);
    cmd(0xA1);
    cmd2(0xA8, 0x1F);
    cmd2(0xDA, 0x02);
    cmd2(0x8D, 0x14);
  }
  void on() {
    cmd(0xAF);
  }
  void off() {
    cmd(0xAE);
  }
  __attribute__((noinline)) void setContrast(uint8_t c) {
    cmd2(0x81, c);
  }
  __attribute__((noinline)) void setCursor(uint8_t cx, uint8_t cy) {
    x = cx;
    y = cy;
  }
  __attribute__((noinline)) void setFont(uint8_t) {}
  __attribute__((noinline)) void invertOutput(bool i) {
    inv = i;
  }
  __attribute__((noinline)) void fill(uint8_t px, uint8_t py, uint8_t w) {
    pos(px, py);
    while (w) {
      uint8_t k = w > 31 ? 31 : w;
      Wire.beginTransmission(OLED_ADDR);
      Wire.write(0x40);
      for (uint8_t i = 0; i < k; i++) Wire.write(0);
      Wire.endTransmission();
      w -= k;
    }
  }
  // Draws a horizontal line with a 3x7 vertical marker on the given page.
  __attribute__((noinline)) void drawScale(uint8_t px, uint8_t py, uint8_t w, uint8_t markerX) {
    pos(px, py);
    while (w) {
      uint8_t k = w > 30 ? 30 : w;
      Wire.beginTransmission(OLED_ADDR);
      Wire.write(0x40);
      for (uint8_t i = 0; i < k; i++, px++) {
        uint8_t b = SCALE_LINE_BIT;
        if (px >= (uint8_t)(markerX - 1) && px <= (uint8_t)(markerX + 1))
          b |= SCALE_MARK_BITS;
        Wire.write(b);
      }
      Wire.endTransmission();
      w -= k;
    }
  }
  __attribute__((noinline)) void clear() {
    for (uint8_t p = 0; p < 4; p++) fill(0, p, 128);
    x = 0;
    y = 0;
  }
  __attribute__((noinline)) void clearRange(uint8_t cx, uint8_t w) {
    fill(cx, y, w);
  }
  __attribute__((noinline)) void clearToEOL() {
    clearRange(x, 128 - x);
  }
  __attribute__((noinline)) void put(uint8_t c) {
    if (c >= 'a' && c <= 'z') c -= 32;
    if (c < 32 || c > 95) c = ' ';
    if (x + 6 > 128) return;
    const uint8_t *g = oledFont + (uint16_t)(c - 32) * 5;
    uint8_t o = inv ? 0xFF : 0x00;
    pos(x, y);
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x40);
    for (uint8_t k = 0; k < 5; k++)
      Wire.write(pgm_read_byte(g + k) ^ o);
    Wire.write(o);
    Wire.endTransmission();
    x += 6;
  }
  // Faux-bold single-line glyph: 5 source columns horizontally dilated
  // to 6 columns (2 px wide strokes), followed by 2 spacing columns.
  __attribute__((noinline)) void putBold(uint8_t c) {
    if (x + 8 > 128) return;
    const uint8_t *g = oledFont + (uint16_t)(c - 32) * 5;
    pos(x, y);
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x40);
    uint8_t prev = pgm_read_byte(g);
    Wire.write(prev);
    for (uint8_t k = 1; k < 5; k++) {
      uint8_t cur = pgm_read_byte(g + k);
      Wire.write(prev | cur);
      prev = cur;
    }
    Wire.write(prev);
    Wire.write(0);
    Wire.write(0);
    Wire.endTransmission();
    x += 8;
  }
  __attribute__((noinline)) void print(char c) {
    put((uint8_t)c);
  }
  __attribute__((noinline)) void print(const char *s) {
    while (*s) put((uint8_t)*s++);
  }
  __attribute__((noinline)) void print(const __FlashStringHelper *s) {
    PGM_P p = (PGM_P)s;
    char c;
    while ((c = pgm_read_byte(p++))) put((uint8_t)c);
  }
  __attribute__((noinline)) void printNum(unsigned int u, bool neg) {
    char b[7];
    char *p = b + 6;
    *p = 0;
    do {
      *--p = '0' + u % 10;
      u /= 10;
    } while (u);
    if (neg) *--p = '-';
    while (*p) put((uint8_t)*p++);
  }
  void print(int v) {
    printNum(v < 0 ? -v : v, v < 0);
  }
  void print(unsigned int v) {
    printNum(v, false);
  }
};
OLED oled;

const uint16_t size_content = sizeof ssb_patch_content;  // See ssb_patch_content.h
const uint16_t cmd_0x15_size = sizeof cmd_0x15;          // Array of lines where the 0x15 command occurs in the patch content.

#define FM_BAND_TYPE 0
#define MW_BAND_TYPE 1
#define SW_BAND_TYPE 2
#define LW_BAND_TYPE 3

// OLED Diaplay constants
#define RST_PIN -1  // Define proper RST_PIN if required.

#define RESET_PIN 12

// Enconder PINs - if the clockwise and counterclockwise directions are not correct for you, please, invert this settings.
#define ENCODER_PIN_A 2
#define ENCODER_PIN_B 3

// Buttons controllers
#define MODE_SWITCH 4         // Switch MODE (Am/LSB/USB)
#define BANDWIDTH_BUTTON 5    // Used to select the banddwith.
#define VOLUME_BUTTON 6       // Volume Up
#define VOLUME_DOWN_BUTTON 7  // Mute / Unmute
#define BAND_BUTTON 8         // Next band
#define SOFTMUTE_BUTTON 9     // **** Use thi button to implement a new function
#define AGC_BUTTON 11         // Switch AGC ON/OF
#define STEP_BUTTON 10        // Used to select the increment or decrement frequency step (see tabStep)
#define ENCODER_BUTTON 14     // Used to select the enconder control (BFO or VFO) and SEEK function on AM and FM modes

#define MIN_ELAPSED_TIME 100
#define MIN_ELAPSED_RSSI_TIME 150

#define DEFAULT_VOLUME 36  // change it for your favorite sound volume


#define FM 0
#define LSB 1
#define USB 2
#define AM 3
#define LW 4

#define SSB 1

#define STORE_TIME 10000  // Time of inactivity to make the current receiver status writable (10s / 10000 milliseconds).
#define TUNE_DELAY 100    // Time of encoder inactivity (ms) before the accumulated frequency is sent to the SI473x.

// Saved radio stations (global presets, common list for all bands)
#define MAX_STATIONS 128               // Global preset capacity (see EEPROM layout note)
#define STATION_MENU_ROWS 4            // Visible rows in the scrolling preset list (same as settings)
#define STATION_MENU_TIMEOUT 4000      // Menu closes after 4 s of inactivity
#define STATION_RECORD_SIZE 5          // Packed record: band+mode(1) + freq(2) + BFO(2)
#define SCAN_BAND 0
#define SCAN_SAVE 1
#define SCAN_PRESET 2
const int stationEepromAddress = 256;
const int stationEepromEnd = stationEepromAddress + MAX_STATIONS * STATION_RECORD_SIZE;  // 256 + 128 * 5 = 896
/*
   EEPROM layout (ATmega328P / Arduino Nano, 1024 bytes):
     0..255    receiver settings: SavedState (209 bytes) + 47 bytes reserved
     256..895  global presets: 128 * 5 bytes = 640 bytes
     896..1023 128 bytes reserved for future settings/features
   A 5-byte packed record gives a theoretical maximum of (1024 - 256) / 5 = 153
   presets, but MAX_STATIONS is limited to 128 to keep 128 bytes free for
   further improvements without touching existing settings.
*/
const uint8_t app_id = 46;  // Useful to check the EEPROM content before processing useful data
const int eeprom_address = 0;
unsigned long storeTime = 0;
bool eepromValid = false;  // True when EEPROM already holds valid data for this app_id

// --- Extended features ---
#define MENU_TIMEOUT 20000UL
#define DIM_CONTRAST 4
#define DOUBLE_CLICK_MS 280
#define TUNE_ACCEL_MS 40
#define BATT_UPDATE_MS 60000UL
#define LOW_BATT_PCT 10
#define SCAN_DWELL_MS 75
#define PRESET_SCAN_DWELL_MS 5000UL

#define DEFAULT_SCAN_RSSI 20
#define DEFAULT_SCAN_RSSI_SSB 20
#define DEFAULT_SCAN_SNR 15
#define DEFAULT_SCAN_SNR_SSB 15

#define MENU_SQL 0
#define MENU_SLEEP 1
#define MENU_BRIGHT 2
#define MENU_DIM 3
#define MENU_AVC 4
#define MENU_FM 5
#define MENU_METER 6
#define MENU_BAT 7
#define MENU_LOCK 8
#define MENU_EXIT 9
#define MENU_COUNT 10

const uint8_t sleepMinutesTab[] = { 0, 15, 30, 45, 60, 90, 120 };
const uint32_t sleepMsTab[] = { 0, 900000UL, 1800000UL, 2700000UL, 3600000UL, 5400000UL, 7200000UL };
const uint8_t dimTimeoutTab[] = { 0, 10, 30, 60 };  // seconds
const uint16_t dimTimeoutMs[] = { 0, 10000, 30000, 60000 };
const uint8_t battPctTab[] = { 0, 1, 2, 2, 3, 4, 5, 7, 10, 20, 36, 50, 60, 70, 78, 84, 90, 95, 100 };

uint8_t sqlIdx = 0;  // 0 = off, threshold = sqlIdx * 2
uint8_t sqlThreshold = 0;
bool sqlMuted = false;
uint8_t sleepIdx = 0;
bool sleepActive = false;
unsigned long sleepEndTime = 0;
uint8_t brightnessIdx = 3;  // 0..7
uint8_t brightVal = 123;
uint8_t dimIdx = 0;        // 0 = off, 1 = 10 s, 2 = 30 s, 3 = 60 s
uint8_t fmStereoMode = 0;  // 0 = auto, 1 = stereo, 2 = mono
uint8_t smeterMode = 0;    // 0 = bars, 1 = S-units
bool keyLocked = false;
unsigned long lastActivity = 0;
bool screenDimmed = false;
uint8_t battPercent = 0;
uint16_t battAdc = 0;

bool menuActive = false;
bool menuEdit = false;
uint8_t menuIdx = 0;
uint8_t menuTop = 0;
unsigned long menuTimer = 0;

// Back (A/B) and double-click handling
bool backValid = false;
typedef struct {
  uint8_t band;
  uint8_t mode;
  uint16_t freq;
  int16_t bfo;
} BackState;
BackState backSt;
bool pendingClick = false;
unsigned long pendingClickMs = 0;
unsigned long lastEncEventMs = 0;
volatile bool encFastSpin = false;

// RDS state
uint8_t rdsView = 0;  // 0 = station name, 1 = radiotext, 2 = clock
bool rdsClockValid = false;
uint16_t rdsClockMinute = 0;
unsigned long rdsClockSet = 0;
unsigned long delayClock = 0;
uint16_t rdsFreq = 0;
bool lowBattWarned = false;

uint8_t currentMode = FM;
uint8_t seekDirection = 1;

bool bfoOn = false;

bool ssbLoaded = false;
bool fmStereo = true;

bool cmdVolume = false;    // if true, the encoder will control the volume.
bool cmdAgcAtt = false;    // if true, the encoder will control the AGC / Attenuation
bool cmdStep = false;      // if true, the encoder will control the step frequency
bool stepBfo = false;      // if true (when cmdStep is active), the encoder controls the BFO step instead of the frequency step
bool cmdBw = false;        // if true, the encoder will control the bandwidth
bool cmdBand = false;      // if true, the encoder will control the band
bool cmdSoftMute = false;  // if true, the encoder will control the Soft Mute attenuation

uint8_t volume = DEFAULT_VOLUME;
bool isMuted = false;

long countRSSI = 0;

int currentBFO = 0;

// Button handlers for push buttons/encoder
SimpleButton btn_Bandwidth(BANDWIDTH_BUTTON);
SimpleButton btn_BandUp(BAND_BUTTON);
SimpleButton btn_BandDn(SOFTMUTE_BUTTON);
SimpleButton btn_VolumeUp(VOLUME_BUTTON);
SimpleButton btn_VolumeDn(VOLUME_DOWN_BUTTON);
SimpleButton btn_Encoder(ENCODER_BUTTON);
SimpleButton btn_AGC(AGC_BUTTON);
SimpleButton btn_Step(STEP_BUTTON);
SimpleButton btn_Mode(MODE_SWITCH);



unsigned long elapsedRSSI = 0;
//TODO long elapsedButton = millis();
unsigned long elapsedBatt = 0;
const unsigned long VOLUME_DISPLAY_TIME = 1500;
unsigned long volumeDisplayStarted = 0;
bool volumeDisplayActive = false;

// Encoder control variables
volatile int encoderCount = 0;

// Saved stations menu state
bool stationMenuActive = false;
uint8_t stationMenuIdx = 0;
uint8_t stationMenuTop = 0;
unsigned long stationMenuTimer = 0;

// Some variables to check the SI4735 status
uint16_t currentFrequency;
uint16_t previousFrequency;
// Deferred tuning: the display follows the encoder immediately, but the
// SI473x is retuned once after the encoder stops moving.
bool tunePending = false;
unsigned long lastTuneStepTime = 0;
// uint8_t currentStep = 1;
uint8_t currentBFOStep = 25;

// Datatype to deal with bandwidth on AM, SSB and FM in numerical order.
// Ordering by bandwidth values.
typedef struct
{
  uint8_t idx;       // SI473X device bandwidth index value
  const char *desc;  // bandwidth description
} Bandwidth;

int8_t bwIdxSSB = 4;
Bandwidth bandwidthSSB[] = {
  { 4, "0.5" },  // 0
  { 5, "1.0" },  // 1
  { 0, "1.2" },  // 2
  { 1, "2.2" },  // 3
  { 2, "3.0" },  // 4  - default
  { 3, "4.0" }   // 5
};               // 3 = 4kHz

int8_t bwIdxAM = 4;
const int maxFilterAM = 6;
Bandwidth bandwidthAM[] = {
  { 4, "1.0" },  // 0
  { 5, "1.8" },  // 1
  { 3, "2.0" },  // 2
  { 6, "2.5" },  // 3
  { 2, "3.0" },  // 4 - default
  { 1, "4.0" },  // 5
  { 0, "6.0" }   // 6
};

int8_t bwIdxFM = 0;
Bandwidth bandwidthFM[] = {
  { 0, "AUT" },  // Automatic - default
  { 1, "110" },  // Force wide (110 kHz) channel filter.
  { 2, " 84" },
  { 3, " 60" },
  { 4, " 40" }
};

// Atenuação and AGC
int8_t agcIdx = 0;
uint8_t disableAgc = 0;
uint8_t agcNdx = 0;
int8_t smIdx = 8;
int8_t avcIdx = 48;

int tabStep[] = { 1,      // 0
                  5,      // 1
                  9,      // 2
                  10,     // 3
                  50,     // 4
                  100 };  // 5

const int lastStep = (sizeof tabStep / sizeof(int)) - 1;
int idxStep = 3;

/*
   Band data structure
*/
typedef struct
{
  uint8_t bandType;         // Band type (FM, MW or SW)
  uint16_t minimumFreq;     // Minimum frequency of the band
  uint16_t maximumFreq;     // Maximum frequency of the band
  uint16_t currentFreq;     // Default frequency or current frequency
  uint16_t currentStepIdx;  // Idex of tabStep:  Defeult frequency step (See tabStep)
  int8_t bandwidthIdx;      // FM bandwidth index or AM bandwidth index
  int8_t bwIdxSSB;          // Separate SSB bandwidth index (0..5)
  uint8_t lastMode;         // Last mode used on this band (0xFF = not set)
  int16_t lastBfo;          // Last BFO value for this band
} Band;

/*
   Band table
   YOU CAN CONFIGURE YOUR OWN BAND PLAN. Be guided by the comments.
   To add a new band, all you have to do is insert a new line in the table below. No extra code will be needed.
   You can remove a band by deleting a line if you do not want a given band.
   Also, you can change the parameters of the band.
   ATTENTION: You have to RESET the eeprom after adding or removing a line of this table.
              Turn your receiver on with the encoder push button pressed at first time to RESET the eeprom content.
*/
Band band[] = {
  { LW_BAND_TYPE, 100, 510, 300, 0, 4 },
  { MW_BAND_TYPE, 520, 1720, 810, 3, 4 },    // AM/MW from 520 to 1720kHz; default 810kHz; default step frequency index is 3 (10kHz); default bandwidth index is 4 (3kHz)
  { MW_BAND_TYPE, 531, 1701, 783, 2, 4 },    // MW for Europe, Africa and Asia
  { SW_BAND_TYPE, 1700, 3500, 1900, 0, 4 },  // 160 meters
  { SW_BAND_TYPE, 3500, 4500, 3700, 0, 5 },  // 80 meters
  { SW_BAND_TYPE, 4500, 5600, 4850, 1, 4 },
  { SW_BAND_TYPE, 5600, 6800, 6000, 1, 4 },
  { SW_BAND_TYPE, 6800, 7300, 7100, 0, 4 },  // 40 meters
  { SW_BAND_TYPE, 7200, 8500, 7200, 1, 4 },  // 41 meters
  { SW_BAND_TYPE, 8500, 10000, 9600, 1, 4 },
  { SW_BAND_TYPE, 10000, 11200, 10100, 0, 4 },  // 30 meters
  { SW_BAND_TYPE, 11200, 12500, 11940, 1, 4 },
  { SW_BAND_TYPE, 13400, 13900, 13600, 1, 4 },
  { SW_BAND_TYPE, 14000, 14500, 14200, 0, 4 },  // 20 meters
  { SW_BAND_TYPE, 15000, 15900, 15300, 1, 4 },
  { SW_BAND_TYPE, 17200, 17900, 17600, 1, 4 },
  { SW_BAND_TYPE, 18000, 18300, 18100, 0, 4 },  // 17 meters
  { SW_BAND_TYPE, 21000, 21400, 21200, 0, 4 },  // 15 mters
  { SW_BAND_TYPE, 21400, 21900, 21500, 1, 4 },  // 13 mters
  { SW_BAND_TYPE, 24890, 26200, 24940, 0, 4 },  // 12 meters
  { SW_BAND_TYPE, 26200, 28000, 27500, 0, 4 },  // CB band (11 meters)
  { SW_BAND_TYPE, 28000, 30000, 28400, 0, 4 },  // 10 meters
  { FM_BAND_TYPE, 6400, 8400, 7000, 3, 0 },     // FM from 64 to 84MHz; default 70MHz; default step frequency index is 3; default bandwidth index AUTO
  { FM_BAND_TYPE, 8400, 10800, 10570, 3, 0 }
};

const int lastBand = (sizeof band / sizeof(Band)) - 1;
int bandIdx = 1;

uint8_t rssi = 0;
uint8_t snr = 0;
uint8_t stereo = 1;

// Devices class declarations
Rotary encoder = Rotary(ENCODER_PIN_A, ENCODER_PIN_B);

class Radio : public SI4735 {
public:
  // Decode RDS group 4A (CT) into local minutes of day, -1 if invalid.
  int16_t rdsLocalMinutes() {
    uint8_t d0 = currentRdsStatus.resp.BLOCKDL;
    uint8_t d1 = currentRdsStatus.resp.BLOCKDH;
    uint8_t c0 = currentRdsStatus.resp.BLOCKCL;
    uint8_t m = ((d0 >> 6) & 3) | ((d1 & 15) << 2);
    uint8_t h = ((d1 >> 4) & 15) | ((c0 & 1) << 4);
    if (h > 23 || m > 59) return -1;
    int16_t t = (d0 & 0x1F) * 30;  // local time offset in minutes
    if (d0 & 0x20) t = -t;
    t += h * 60 + m;
    if (t < 0) t += 1440;
    else if (t >= 1440) t -= 1440;
    return t;
  }
};
Radio si4735;

void setup() {

#ifdef DEBUG
  Serial.begin(115200);
#ifdef DEBUG_BUTTONS_ONLY
  return;
#endif
#endif
  // D2..D7 (encoder + buttons 4..7), D8..D11 (buttons 8..11), A0 (encoder button)
  DDRD &= ~0xFC;
  PORTD |= 0xFC;
  DDRB &= ~0x0F;
  PORTB |= 0x0F;
  DDRC &= ~0x01;
  PORTC |= 0x01;

  oled.begin();
  oled.clear();
  oled.on();
  oled.setFont(FONT6X8);
  touch();

  // Splash - Change orit for your introduction text or remove the splash code.
  // oled.setCursor(40, 0);
  // oled.print(F("SI473X"));
  // oled.setCursor(20, 1);
  // oled.print(F("Arduino Library"));
  // delay(100);
  // oled.setCursor(15, 2);
  // oled.print(F("All in One Radio"));
  // delay(100);
  // oled.setCursor(10, 3);
  // oled.print(F("V1.0.0-By RegexDV"));
  // delay(1000);
  // end Splash

  // If you want to reset the eeprom, keep the VOLUME_UP button pressed during statup
  if (!(PINC & 0x01)) {
    oled.clear();
    EEPROM.write(eeprom_address, 0);
    // Clear saved stations
    clearAllStations();
    eepromValid = false;
    oled.setCursor(0, 0);
    oled.print(F("EEPROM RESETED"));
    delay(2000);
    oled.clear();
  }

  // Encoder interrupt
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A), rotaryEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_B), rotaryEncoder, CHANGE);

  si4735.getDeviceI2CAddress(RESET_PIN);  // Looks for the I2C bus address and set it.  Returns 0 if error

  si4735.setup(RESET_PIN, MW_BAND_TYPE);  //

  delay(500);

  initDefaults();
  // Checking the EEPROM content
  if (EEPROM.read(eeprom_address) == app_id) {
    readAllReceiverInformation();
  } else {
    // Old EEPROM layout: clear saved stations so stale data is not misread
    clearAllStations();
  }
  brightVal = 24 + brightnessIdx * 33;
  oled.setContrast(brightVal);

  // Set up the radio for the current band (see index table variable bandIdx )
  useBand();

  currentFrequency = previousFrequency = si4735.getFrequency();

  applyVolume();
  oled.clear();
  showStatus();
  if (isMuted) {
    volumeDisplayActive = true;
  }
  showBatt();
  checkLowBattery();
  touch();
  stamp(&elapsedBatt);
}


uint8_t brightContrast() {
  return brightVal;
}

__attribute__((noinline)) void rssiPulse() {
  elapsedRSSI = millis();
  countRSSI = 0;
}
__attribute__((noinline)) void touch() {
  lastActivity = millis();
}
__attribute__((noinline)) void stamp(unsigned long *p) {
  *p = millis();
}

void inputActivity() {
  touch();
  if (screenDimmed) {
    screenDimmed = false;
    oled.setContrast(brightContrast());
  }
}

void initDefaults() {
  for (int i = 0; i <= lastBand; i++) {
    band[i].bwIdxSSB = 4;
    band[i].lastMode = 0xFF;
    band[i].lastBfo = 0;
  }
  sqlIdx = 0;
  sqlThreshold = 0;
  sleepIdx = 0;
  sleepActive = false;
  brightnessIdx = 3;
  dimIdx = 0;
  fmStereoMode = 0;
  smeterMode = 0;
  keyLocked = false;
}

#define BANDWIDTH_DELAY 9  // Controls how long the Bandwidth button needs to be longpressed for functionality: \
                             //    -must be uint8_t (i. e. between 0 and 255) \
                             //    -if Zero, longpresses will be ignored (will be same as shortpress) \
                             //    -any other number 'x' specifies the timeout (in ms) between value changes as \
                             //       x * BUTTONTIME_LONGPRESSREPEAT , with the first change happening after BUTTONTIME_LONGPRESS1 \
                             //    -with a setting of 9, this is roughly 450 ms \
                             //     (if you did not change the default settings in "SimpleButton.h")
#define STEP_DELAY 6       // Controls how long the Step button needs to be longpressed for functionality: \
                             //    -must be uint8_t (i. e. between 0 and 255) \
                             //    -if Zero, longpresses will be ignored (will be same as shortpress) \
                             //    -any other number 'x' specifies the timeout (in ms) between value changes as \
                             //       x * BUTTONTIME_LONGPRESSREPEAT , with the first change happening after BUTTONTIME_LONGPRESS1 \
                             //    -with a setting of 6, this is roughly 300 ms \
                             //     (if you did not change the default settings in "SimpleButton.h")

#define BAND_DELAY 2  // Controls how long the BAND+/- buttons need to be longpressed for functionality: \
                      //    -must be uint8_t (i. e. between 0 and 255) \
                      //    -if Zero, longpresses will be ignored (will be same as shortpress) \
                      //    -any other number 'x' specifies the timeout (in ms) between Band changes as \
                      //       x * BUTTONTIME_LONGPRESSREPEAT , with the first change happening after BUTTONTIME_LONGPRESS1 \
                      //    -with a setting of 2, this is roughly not below 100 ms \
                      //      (however, since band switching/scree updating consumes some time, it is OK to leave at 1) \
                      //     (if you did not change the default settings in "SimpleButton.h")

#define VOLUME_DELAY 1  // Controls how long the Vol+/- buttons need to be longpressed for functionality: \
                        //    -must be uint8_t (i. e. between 0 and 255) \
                        //    -if Zero, longpresses will be ignored (will be same as shortpress) \
                        //    -any other number 'x' specifies the timeout (in ms) between value changes as \
                        //       x * BUTTONTIME_LONGPRESSREPEAT , with the first change happening after BUTTONTIME_LONGPRESS1 \
                        //    -with a setting of 1 (the best IMHO), this is roughly 50 ms \
                        //     (if you did not change the default settings in "SimpleButton.h")


#define AGC_DELAY 1  // Controls how long the AGC button needs to be longpressed for functionality: \
                     //    -must be uint8_t (i. e. between 0 and 255) \
                     //    -if Zero, longpresses will be ignored (will be same as shortpress) \
                     //    -any other number 'x' specifies the timeout (in ms) between value changes as \
                     //       x * BUTTONTIME_LONGPRESSREPEAT , with the first change happening after BUTTONTIME_LONGPRESS1 \
                     //    -with a setting of 1, this is roughly 50 ms \
                     //     (if you did not change the default settings in "SimpleButton.h")


// Print information about detected button press events on Serial
// These events can be used to attach specific funtionality to a button
// DEBUG must be defined for the function to have any effect
#if defined(DEBUG)
uint8_t buttonEvent(uint8_t event, uint8_t pin) {
  Serial.print("Ev=");
  Serial.print(event);
  Serial.print(" Pin=");
  Serial.print(pin);
  Serial.print(">>");
  if (BUTTONEVENT_ISLONGPRESS(event)) {
    if (BUTTONEVENT_FIRSTLONGPRESS == event)
      Serial.println("LP started!");
    else if (BUTTONEVENT_LONGPRESS == event)
      Serial.println("LP repeat!");
    else if (BUTTONEVENT_LONGPRESSDONE == event)
      Serial.println("LP Done!");
    else
      Serial.println("LP: UNEXPECTED!!!!");
  } else if (event == BUTTONEVENT_SHORTPRESS)
    Serial.println("Click!");
  else
    Serial.println("UNEXPECTED!!!!");
  return event;
}

#else
#define buttonEvent NULL
#endif

__attribute__((noinline)) bool repeatEvent(uint8_t event, uint8_t &count, uint8_t delay) {
  if (!BUTTONEVENT_ISLONGPRESS(event) || BUTTONEVENT_LONGPRESSDONE == event) return false;
  if (BUTTONEVENT_FIRSTLONGPRESS == event) count = 0;
  if (count) {
    if (++count >= delay) count = 0;
    return false;
  }
  if (delay > 1) count = 1;
  return true;
}

//Handle Longpress of VolumeUp/VolumeDn (shortpress is handled in loop())
uint8_t volumeEvent(uint8_t event, uint8_t pin) {
#ifdef DEBUG
  buttonEvent(event, pin);
#endif
  inputActivity();
  static uint8_t count;
  if (repeatEvent(event, count, VOLUME_DELAY))
    doVolume(VOLUME_BUTTON == pin ? 1 : -1);
  return event;
}

uint8_t modeEvent(uint8_t event, uint8_t pin) {
#ifdef DEBUG
  buttonEvent(event, pin);
#endif
  inputActivity();
  if (event == BUTTONEVENT_SHORTPRESS || event == BUTTONEVENT_FIRSTLONGPRESS)
    return event;
  return 0;
}


uint8_t bandwidthEvent(uint8_t event, uint8_t pin) {
#ifdef DEBUG
  buttonEvent(event, pin);
#endif
  inputActivity();
  static uint8_t direction = 1;
  static uint8_t count;
  static uint8_t *bwFlag;
  static uint8_t bwMax;
  if (BUTTONEVENT_LONGPRESSDONE == event) {
    direction = 1 - direction;
  } else if (BUTTONEVENT_FIRSTLONGPRESS == event) {
    if ((AM == currentMode) || (LW == currentMode)) {
      bwFlag = (unsigned char *)&bwIdxAM;
      bwMax = 6;
    } else if (FM == currentMode) {
      bwFlag = (unsigned char *)&bwIdxFM;
      bwMax = 4;
    } else {
      bwFlag = (unsigned char *)&bwIdxSSB;
      bwMax = 5;
    }
    if (0 == *bwFlag)
      direction = 1;
    else if (*bwFlag == bwMax)
      direction = 0;
  }
  if (repeatEvent(event, count, BANDWIDTH_DELAY)) {
    if (((direction == 0) && (*bwFlag > 0)) || ((1 == direction) && (*bwFlag < bwMax)))
      doBandwidth(direction);
  }
  return event;
}

uint8_t stepEvent(uint8_t event, uint8_t pin) {
#ifdef DEBUG
  buttonEvent(event, pin);
#endif
  inputActivity();
  static uint8_t direction = 1;
  static uint8_t count;
  if (FM != currentMode) {
    if (BUTTONEVENT_LONGPRESSDONE == event) {
      direction = 1 - direction;
    } else if (BUTTONEVENT_FIRSTLONGPRESS == event) {
      if (0 == idxStep)
        direction = 1;
      else if (lastStep == idxStep)
        direction = 0;
    }
    if (repeatEvent(event, count, STEP_DELAY)) {
      if (!bfoStepActive() && (idxStep != (direction ? lastStep : 0)))
        doStep(direction);
    }
  }
  return event;
}

uint8_t agcEvent(uint8_t event, uint8_t pin) {
#ifdef DEBUG
  buttonEvent(event, pin);
#endif
  inputActivity();
  static uint8_t direction = 1;
  static uint8_t count;
  if (FM != currentMode) {
    if (BUTTONEVENT_LONGPRESSDONE == event) {
      direction = 1 - direction;
    } else if (BUTTONEVENT_FIRSTLONGPRESS == event) {
      if (0 == agcIdx)
        direction = 1;
      else if (37 == agcIdx)
        direction = 0;
    }
    if (repeatEvent(event, count, AGC_DELAY)) {
      if ((!direction && agcIdx) || (direction && (agcIdx < 37)))
        doAttenuation(direction);
    }
  }
  return event;
}



//Handle Longpress of BandUp/BandDn (shortpress is handled in loop())
uint8_t bandEvent(uint8_t event, uint8_t pin) {
#ifdef DEBUG
  buttonEvent(event, pin);
#endif
  inputActivity();
  static uint8_t count;
  if (repeatEvent(event, count, BAND_DELAY)) {
    if (BAND_BUTTON == pin) {
      if (bandIdx < lastBand)
        bandUp();
    } else {
      if (bandIdx)
        bandDown();
    }
  }
  return event;
}



// Use Rotary.h and  Rotary.cpp implementation to process encoder via interrupt
void rotaryEncoder() {  // rotary encoder events
  uint8_t encoderStatus = encoder.process();
  if (encoderStatus) {
    // Measure speed between real encoder detents, not between loop() iterations.
    unsigned long now = millis();
    encFastSpin = (now - lastEncEventMs) < TUNE_ACCEL_MS;
    lastEncEventMs = now;
    // Accumulate detents so fast rotation is not lost while loop() is busy.
    if (encoderStatus == DIR_CW) {
      if (encoderCount < 100) encoderCount++;
    } else {
      if (encoderCount > -100) encoderCount--;
    }
  }
}

/*
   Global saved stations (presets) helpers.
   All bands share one preset list. Every slot stores the band index,
   reception mode (AM/LSB/USB/FM), frequency and BFO.
   Packed record (5 bytes):
     +0: band index (bits 0..4) | mode (bits 5..6)
     +1..+2: frequency (big endian)
     +3..+4: BFO (big endian int16)
   An empty slot has no valid band/frequency.
*/
struct StationInfo {
  uint16_t freq;
  int16_t bfo;
  uint8_t band;
  uint8_t mode;
} stInfo;

void clearAllStations() {
  for (int a = stationEepromAddress; a < stationEepromEnd; a++)
    eeprom_update_byte((uint8_t *)a, 0xFF);
}

bool readSavedStation(uint8_t slot) {
  int addr = stationEepromAddress + (uint16_t)slot * STATION_RECORD_SIZE;
  uint8_t meta = eeprom_read_byte((uint8_t *)addr);
  uint8_t b = meta & 0x1F;
  uint16_t f = ((uint16_t)eeprom_read_byte((uint8_t *)(addr + 1)) << 8) | eeprom_read_byte((uint8_t *)(addr + 2));
  if (b > lastBand || f < band[b].minimumFreq || f > band[b].maximumFreq) return false;
  uint8_t m = (meta >> 5) & 3;
  if (band[b].bandType == FM_BAND_TYPE)
    m = FM;
  else if (m < LSB)
    m = AM;
  stInfo.band = b;
  stInfo.freq = f;
  stInfo.mode = m;
  stInfo.bfo = (int16_t)(((uint16_t)eeprom_read_byte((uint8_t *)(addr + 3)) << 8) | eeprom_read_byte((uint8_t *)(addr + 4)));
  return true;
}

void writeSavedStation(uint8_t slot, uint8_t bandIndex, uint16_t freq, uint8_t mode, int16_t bfo) {
  int addr = stationEepromAddress + (uint16_t)slot * STATION_RECORD_SIZE;
  uint8_t rec[5] = {
    (uint8_t)((bandIndex & 0x1F) | ((mode & 3) << 5)),
    (uint8_t)(freq >> 8), (uint8_t)freq,
    (uint8_t)((uint16_t)bfo >> 8), (uint8_t)bfo
  };
  eeprom_update_block(rec, (uint8_t *)addr, sizeof(rec));
}

uint8_t stationCount() {
  uint8_t n = 0;
  while (n < MAX_STATIONS && readSavedStation(n)) n++;
  return n;
}

bool isStationSaved(uint16_t freq) {
  uint8_t count = stationCount();
  for (uint8_t i = 0; i < count; i++) {
    if (readSavedStation(i) && stInfo.freq == freq && band[stInfo.band].bandType == band[bandIdx].bandType)
      return true;
  }
  return false;
}

/*
   EEPROM image: one packed structure keeps save/read code small.
*/
typedef struct {
  uint16_t freq;
  uint8_t step;
  uint8_t bw;
  uint8_t bwSSB;
  uint8_t mode;
  int16_t bfo;
} __attribute__((packed)) BandSave;

typedef struct {
  uint8_t appId;
  uint8_t volume;
  uint8_t bandIdx;
  uint8_t mode;
  int16_t bfo;
  BandSave bands[lastBand + 1];
  uint8_t avc;
  uint8_t agc;
  uint8_t agcNdx;
  uint8_t muted;
  uint8_t sm;
  uint8_t sql;
  uint8_t sleep;
  uint8_t bright;
  uint8_t dim;
  uint8_t fm;
  uint8_t meter;
} __attribute__((packed)) SavedState;
SavedState st;

/*
   writes the conrrent receiver information into the eeprom.
   EEPROM.update avoids writing the same data into the same memory position.
*/
void saveAllReceiverInformation() {
  eepromValid = true;
  band[bandIdx].currentFreq = currentFrequency;
  band[bandIdx].currentStepIdx = idxStep;
  band[bandIdx].lastMode = currentMode;
  band[bandIdx].lastBfo = currentBFO;

  st.appId = app_id;
  st.volume = volume;
  st.bandIdx = bandIdx;
  st.mode = currentMode;
  st.bfo = currentBFO;
  for (uint8_t i = 0; i <= lastBand; i++) {
    st.bands[i].freq = band[i].currentFreq;
    st.bands[i].step = band[i].currentStepIdx;
    st.bands[i].bw = band[i].bandwidthIdx;
    st.bands[i].bwSSB = band[i].bwIdxSSB;
    st.bands[i].mode = band[i].lastMode;
    st.bands[i].bfo = band[i].lastBfo;
  }
  st.avc = avcIdx;
  st.agc = agcIdx;
  st.agcNdx = agcNdx;
  st.muted = isMuted;
  st.sm = smIdx;
  st.sql = sqlIdx;
  st.sleep = sleepIdx;
  st.bright = brightnessIdx;
  st.dim = dimIdx;
  st.fm = fmStereoMode;
  st.meter = smeterMode;
  eeprom_update_block((const uint8_t *)&st, (uint8_t *)eeprom_address, sizeof(st));
}

/**
   reads the last receiver status from eeprom.
*/
void readAllReceiverInformation() {
  eeprom_read_block((void *)&st, (const void *)eeprom_address, sizeof(st));
  eepromValid = true;

  volume = st.volume;
  if (volume > 63) volume = DEFAULT_VOLUME;
  bandIdx = st.bandIdx;
  if (bandIdx > lastBand) bandIdx = 0;
  currentMode = st.mode;
  if (currentMode > AM) currentMode = AM;
  currentBFO = st.bfo;

  for (uint8_t i = 0; i <= lastBand; i++) {
    band[i].currentFreq = st.bands[i].freq;
    band[i].currentStepIdx = st.bands[i].step;
    band[i].bandwidthIdx = st.bands[i].bw;
    band[i].bwIdxSSB = st.bands[i].bwSSB;
    band[i].lastMode = st.bands[i].mode;
    band[i].lastBfo = st.bands[i].bfo;
    if (band[i].currentStepIdx > lastStep) band[i].currentStepIdx = 3;
    if (band[i].bandwidthIdx > 6) band[i].bandwidthIdx = 4;
    if (band[i].bwIdxSSB > 5) band[i].bwIdxSSB = 4;
    if (band[i].lastMode > AM) band[i].lastMode = 0xFF;
    if (band[i].currentFreq < band[i].minimumFreq || band[i].currentFreq > band[i].maximumFreq)
      band[i].currentFreq = band[i].minimumFreq;
  }

  avcIdx = st.avc;
  if (avcIdx < 12 || avcIdx > 90) avcIdx = 48;
  agcIdx = st.agc;
  agcNdx = st.agcNdx;
  isMuted = st.muted == 1;
  smIdx = st.sm;
  sqlIdx = st.sql;
  brightnessIdx = st.bright;
  dimIdx = st.dim;
  fmStereoMode = st.fm;
  smeterMode = st.meter;

  sqlThreshold = sqlIdx * 2;
  sleepIdx = 0;  // do not auto-start sleep timer after power on
  sleepActive = false;

  previousFrequency = currentFrequency = band[bandIdx].currentFreq;
  idxStep = band[bandIdx].currentStepIdx;
  band[bandIdx].lastMode = currentMode;
  band[bandIdx].lastBfo = currentBFO;
}

/*
   To store any change into the EEPROM, it is needed at least STORE_TIME  milliseconds of inactivity.
*/
void resetEepromDelay() {
  stamp(&storeTime);
  previousFrequency = 0;
}

/**
   Converts a number to a char string and places leading zeros.
   It is useful to mitigate memory space used by sprintf or generic similar function

   value  - value to be converted
   strValue - the value will be receive the value converted
   len -  final string size (in bytes)
   dot - the decimal or tousand separator position
   separator -  symbol "." or ","
*/
// Formats a 5-digit value; dot=true inserts '.' before the last two digits (6 chars).
void convertToChar(uint16_t value, char *strValue, bool dot) {
  for (int8_t i = 4; i >= 0; i--) {
    strValue[i] = '0' + value % 10;
    value /= 10;
  }
  uint8_t limit = 4;
  if (dot) {
    strValue[5] = strValue[4];
    strValue[4] = strValue[3];
    strValue[3] = '.';
    strValue[6] = '\0';
    limit = 2;
  } else {
    strValue[5] = '\0';
  }
  for (uint8_t i = 0; i < limit && strValue[i] == '0'; i++)
    strValue[i] = ' ';
}

/**
  Show current frequency
*/
__attribute__((noinline)) char *appendUint(char *p, uint8_t v) {
  if (v >= 10) {
    *p++ = '0' + v / 10;
    v %= 10;
  }
  *p++ = '0' + v;
  return p;
}

/*
   Draws the current band scale: a horizontal line on the second display line
   (page 1, x=26..97) with a 3x7 vertical stick showing the position in the band.
*/
void showBandScale() {
  const Band &b = band[bandIdx];
  uint8_t markerX = SCALE_X0 + SCALE_W / 2;
  uint16_t span = b.maximumFreq - b.minimumFreq;
  if (span) {
    uint16_t f = currentFrequency;
    if (f < b.minimumFreq) f = b.minimumFreq;
    if (f > b.maximumFreq) f = b.maximumFreq;
    // Compute floor((f - min) * 69 / span) using 16-bit arithmetic only.
    uint16_t num = f - b.minimumFreq;
    uint16_t rem = 0;
    uint8_t off = 0;
    for (uint8_t i = 0; i < SCALE_W - 3; i++) {
      rem += num;
      if (rem >= span) {
        rem -= span;
        off++;
      }
    }
    markerX = SCALE_X0 + 1 + off;  // marker stays fully inside the line
  }
  oled.drawScale(SCALE_X0, SCALE_PAGE, SCALE_W, markerX);
}

void showFrequency() {
  char *unit;
  char freqDisplay[10];
  uint8_t freqX;
  uint8_t unitX;
  uint8_t clearW;

  if (band[bandIdx].bandType == FM_BAND_TYPE) {
    convertToChar(currentFrequency, freqDisplay, true);
    unit = (char *)"MHz";
    freqX = 36;   // centre 70 px (6*8 + gap + MHz) in x=26..115
    unitX = 88;   // x=36 + 6*8 + 4
    clearW = 90;  // x=26..115 (freq + unit), keeps stereo "S" at x=122..127
  } else {
    unit = (char *)"kHz";
    convertToChar(currentFrequency, freqDisplay, false);
    freqX = 34;   // centre 62 px (5*8 + gap + kHz) in x=26..103
    unitX = 78;   // x=34 + 5*8 + 4
    clearW = 78;  // x=26..103, keeps AGC/At at x=104..127
  }

  // The main frequency is not inverted in BFO mode; the BFO readout is highlighted instead
  oled.fill(26, 0, clearW);
  oled.setCursor(freqX, 0);
  for (uint8_t i = 0; freqDisplay[i]; i++)
    oled.putBold(freqDisplay[i]);

  oled.setCursor(unitX, 0);
  oled.print(unit);

  showBandScale();
}

/**
    This function is called by the seek function process.
*/
void showFrequencySeek(uint16_t freq) {
  currentFrequency = freq;
  showFrequency();
}

/**
   Checks the stop seeking criterias.
   Used to abort the seek process.
   Returns true if the user press the touch or rotates the encoder during the seek process.
*/
bool checkStopSeeking() {
  // Checks the touch and encoder
  return (bool)encoderCount || !(PINC & 0x01);  // returns true if the user rotates the encoder or press the push button
}

/**
    Shows some basic information on display
*/
void showStatus() {
  showFrequency();
  showBandDesc();
  showStep();
  showBandwidth();
  showAttenuation();
  showSoftMute();
  showRSSI();
}

/**
   Builds the band name for the band at index idx.
   If the band table has more than one entry with the same band type,
   an index is appended to the name (e.g. FM1, FM2, MW1, MW2, SW1...).
*/
const char bandTypeNames[] PROGMEM = "FMMWSWLW";

void getBandName(uint8_t idx, char *name) {
  uint8_t total = 0;
  uint8_t position = 0;
  for (uint8_t i = 0; i <= lastBand; i++) {
    if (band[i].bandType == band[idx].bandType) {
      total++;
      if (i <= idx)
        position++;
    }
  }

  uint8_t bt = band[idx].bandType * 2;
  name[0] = pgm_read_byte(&bandTypeNames[bt]);
  name[1] = pgm_read_byte(&bandTypeNames[bt + 1]);
  uint8_t len = 2;
  if (total > 1) {
    if (position >= 10) {
      name[len++] = '1';
      position -= 10;
    }
    name[len++] = '0' + position;
  }
  name[len] = '\0';
}

/**
   Shows band information
*/
void showBandDesc() {
  char bandName[6];
  getBandName(bandIdx, bandName);

  oled.fill(0, 0, 24);
  oled.setCursor(0, 0);
  oled.invertOutput(cmdBand);
  oled.print(bandName);
  oled.invertOutput(false);
}

/* *******************************
   Shows RSSI status
*/
void showRSSI() {
  oled.fill(42, 3, 38);  // x=42..79
  if (smeterMode == 0) {
    uint8_t bars = (rssi >> 4) + 1;
    if (bars > 5) bars = 5;
    for (uint8_t i = 0; i < 5; i++) {
      if (i < bars) {
        oled.setCursor(44 + i * 7, 3);
        oled.putBold('I');
      } else {
        oled.setCursor(45 + i * 7, 3);
        oled.print('.');
      }
    }
  } else {
    uint8_t s9 = (currentMode == FM) ? 60 : 34;
    char s[7];
    s[0] = 'S';
    uint8_t len;
    if (rssi <= s9) {
      uint8_t su = 1 + (((uint16_t)rssi * ((currentMode == FM) ? 9 : 17)) >> 6);
      if (su > 9) su = 9;
      s[1] = '0' + su;
      len = 2;
    } else {
      uint8_t db = rssi - s9;
      if (db > 99) db = 99;
      s[1] = '9';
      s[2] = '+';
      len = appendUint(&s[3], db) - s;
    }
    s[len] = 0;
    oled.setCursor(74 - len * 6, 3);
    oled.print(s);

    // разделитель '+' между S-метром и SNR
    oled.setCursor(74, 3);
    oled.print('+');
  }

  // SNR
  oled.fill(80, 3, 24);
  oled.setCursor(80, 3);
  oled.print(snr);
  oled.print(F("dB"));

  if (currentMode == FM)
    showAttenuation();
}

void showOverlayText(const char *s) {
  // Clear only the frequency/unit line, keeping the band scale, band, AGC/S,
  // SM and step indicators visible.
  uint8_t clearW = (band[bandIdx].bandType == FM_BAND_TYPE) ? 90 : 78;
  oled.fill(26, 0, clearW);

  uint8_t len = strlen(s);
  uint8_t textW = len * 8;
  oled.invertOutput(false);
  oled.setCursor(26 + (clearW - textW) / 2, 0);
  for (uint8_t i = 0; i < len; i++)
    oled.putBold(s[i]);
  stamp(&volumeDisplayStarted);
  volumeDisplayActive = true;
}

/*
   Shows the volume level on LCD
*/
void showVolume() {
  if (isMuted) {
    showOverlayText("MUTE");
    return;
  }
  char s[8] = "VOL:";
  *appendUint(&s[4], volume) = 0;
  showOverlayText(s);
}

void showMessage(const char *s) {
  showOverlayText(s);
}

/*
   Returns true if the BFO step (instead of the frequency step) is currently
   selected for editing with the STEP button (SSB modes only).
*/
__attribute__((always_inline)) inline bool isSsb() {
  return (uint8_t)(currentMode - LSB) <= (USB - LSB);
}

bool bfoStepActive() {
  return cmdStep && stepBfo && isSsb();
}

/*
   Draws the step indicator "S:value" right-aligned to the screen edge
   on the given line (y). It is inverted when it is the value being edited.
*/
void showStepRight(uint8_t line, uint16_t value, bool highlight) {
  uint8_t digits = (value >= 100) ? 3 : (value >= 10 ? 2 : 1);
  oled.setCursor(128 - (2 + digits) * 6, line);
  oled.invertOutput(highlight);
  oled.print(F("S:"));
  oled.invertOutput(false);
  oled.print(value);
}

void showStep() {
  oled.fill(98, 1, 30);
  if (currentMode == FM)
    return;
  showStepRight(1, tabStep[idxStep], cmdStep && !bfoStepActive());
}

/*
  Calculates and displays battery percentage
*/
uint8_t batteryPercent(uint16_t adc) {
  if (adc <= 500) return 0;
  uint16_t d = adc - 500;
  uint8_t i = d >> 3;
  if (i >= 18) return 100;
  uint8_t a = battPctTab[i], b = battPctTab[i + 1];
  return a + (((uint8_t)d & 7) * (b - a) >> 3);
}

void showBatt() {
  battAdc = analogRead(A1);  //read the A1 pin value
  battPercent = batteryPercent(battAdc);
  uint8_t len = 2 + (battPercent >= 10) + (battPercent >= 100);
  oled.fill(104, 3, 24);
  oled.setCursor(128 - len * 6, 3);
  oled.print(battPercent);
  oled.print('%');  //Display battery percentage
}

/**
   Shows bandwidth on AM,SSB and FM mode
*/
void showBandwidth() {
  char *bw;
  if (isSsb()) {
    bw = (char *)bandwidthSSB[bwIdxSSB].desc;
    showBFO();
  } else if (currentMode == AM) {
    bw = (char *)bandwidthAM[bwIdxAM].desc;
  } else {
    bw = (char *)bandwidthFM[bwIdxFM].desc;
  }
  oled.fill(0, 3, 42);
  oled.setCursor(0, 3);
  oled.invertOutput(cmdBw);
  oled.print(F("BW:"));
  oled.invertOutput(false);
  oled.print(bw);
}

/*
   Shows AGCC and Attenuation
   Displayed in the top-right corner (4-character slot: x=104..127, y=0)
   so it is never overwritten by SM/AVC indicators on the left of line 1.
   In FM mode AGC is not shown; the rightmost 2-character slot (x=116..127)
   holds the inverted "S" stereo indicator, right of the "MHz" unit.
*/
void showAttenuation() {
  if (currentMode == FM) {
    // Clear only the stereo slot right of the "MHz" unit (x=116..127)
    oled.fill(116, 0, 12);
    if (si4735.getCurrentPilot()) {
      // Single "S" with inverted background, right-aligned to the screen edge (x=122..127)
      oled.setCursor(122, 0);
      oled.invertOutput(true);
      oled.print('S');
      oled.invertOutput(false);
    }
  } else {
    // Clear the top-right AGC/At slot: 4 chars (x=104..127)
    oled.fill(104, 0, 24);
    // Right-align: "AGC" and "At0".."At9" use 3 chars (x=110), "At10".."At36" use 4 chars (x=104)
    oled.setCursor((agcIdx != 0 && agcNdx >= 10) ? 104 : 110, 0);
    oled.invertOutput(cmdAgcAtt);
    if (agcIdx == 0) {
      oled.print(F("AGC"));
      oled.invertOutput(false);
    } else {
      oled.print(F("At"));
      oled.invertOutput(false);
      oled.print(agcNdx);
    }
  }
}

/*
   Shows SoftMute indicator permanently on the left of line 1 (x=0..29, y=1).
   It is inverted while the SM value is being edited.
*/
void showSoftMute() {
  oled.fill(0, 1, 24);  // 4 chars: x=0..23, frequency starts at x>=30
  if (currentMode != FM) {
    oled.setCursor(0, 1);
    oled.invertOutput(cmdSoftMute);
    oled.print(F("SM"));
    oled.invertOutput(false);
    oled.print(smIdx);
  }
  if (sqlThreshold > 0) {
    oled.setCursor(currentMode != FM ? 18 : 0, 1);
    oled.print('Q');
  }
}

/*
   Shows the BFO current status.
   Must be called only on SSB mode (LSB or USB)
*/
void showBFO() {
  // Highlight only the "BFO: " label (including the space before the value)
  // while the BFO frequency is being adjusted; the value itself is not inverted.
  oled.setCursor(0, 2);
  oled.invertOutput(bfoOn);
  oled.print(F("BFO:"));
  oled.invertOutput(false);

  oled.fill(24, 2, 56);
  oled.setCursor(24, 2);
  oled.print(currentBFO);
  oled.print(F("Hz "));

  // Sideband indicator between the BFO value and the step indicator
  oled.setCursor(98 - 18, 2);
  oled.print(currentMode == USB ? "USB" : "LSB");

  oled.fill(98, 2, 30);
  showStepRight(2, currentBFOStep, bfoStepActive());
}


// RDS Begin

char *stationName;
char *programInfo;

unsigned long delayStationName = 0;
unsigned long delayProgramInfo = 0;
unsigned long delayMsgTurn = 0;
int progInfoIdx = 0;


/*
   Clean the content of the third line (line 2 - remember the first line is 0)
*/
void cleanBfoRdsInfo() {
  oled.fill(0, 2, 128);
}

/**
  showProgramInfo - Shows the Program Information
*/
void showProgramInfo() {
  if (programInfo == NULL || (millis() - delayProgramInfo) < 500) return;
  cleanBfoRdsInfo();
  oled.setCursor(0, 2);
  for (uint8_t i = 0; i < 20; i++) {
    char c = programInfo[progInfoIdx + i];
    if (!c) break;
    oled.print(c);
  }
  progInfoIdx += 2;
  if (progInfoIdx > 40) progInfoIdx = 0;
  stamp(&delayProgramInfo);
}


void showStationName() {
  if (stationName == NULL || (millis() - delayStationName) < 3000) return;
  cleanBfoRdsInfo();
  oled.setCursor(0, 2);
  oled.print(stationName);
  stamp(&delayStationName);
}

void showRdsClock() {
  if (!rdsClockValid || (millis() - delayClock) < 1000) return;
  stamp(&delayClock);
  while ((millis() - rdsClockSet) >= 60000UL) {
    rdsClockSet += 60000UL;
    if (++rdsClockMinute >= 1440) rdsClockMinute = 0;
  }
  uint8_t h = rdsClockMinute / 60;
  uint8_t mi = rdsClockMinute - h * 60;
  char s[6];
  s[0] = '0' + h / 10;
  s[1] = '0' + h % 10;
  s[2] = ':';
  s[3] = '0' + mi / 10;
  s[4] = '0' + mi % 10;
  s[5] = 0;
  cleanBfoRdsInfo();
  oled.setCursor(0, 2);
  oled.print(F("TIME "));
  oled.print(s);
}

/*
   Checks the station name is available
*/
void checkRDS() {
  if (currentFrequency != rdsFreq) {
    rdsFreq = currentFrequency;
    rdsView = 0;
    progInfoIdx = 0;
    cleanBfoRdsInfo();
  } else {
    si4735.getRdsStatus();
    if (si4735.getRdsReceived()) {
      if (si4735.getRdsSync() && si4735.getNumRdsFifoUsed() > 0) {
        if (si4735.getRdsGroupType() == 4) {
          int16_t m = si4735.rdsLocalMinutes();
          if (m >= 0) {
            rdsClockMinute = m;
            stamp(&rdsClockSet);
            rdsClockValid = true;
          }
        }
        if ((millis() - delayMsgTurn) > 15000) {
          rdsView++;
          if (rdsView > 2 || (rdsView == 2 && !rdsClockValid))
            rdsView = 0;
          progInfoIdx = 0;
          stamp(&delayMsgTurn);
        }
        if (rdsView == 0) {
          stationName = si4735.getRdsStationName();
          showStationName();
        } else if (rdsView == 1) {
          programInfo = si4735.getRdsProgramInformation();
          showProgramInfo();
        } else {
          showRdsClock();
        }
      }
    }
  }
}


/*
   Goes to the next band (see Band table)
*/
void markBack() {
  backValid = true;
  backSt.band = bandIdx;
  backSt.mode = currentMode;
  backSt.freq = currentFrequency;
  backSt.bfo = currentBFO;
}

void bandChange(bool up) {
  applyPendingTune();
  markBack();
  band[bandIdx].currentFreq = currentFrequency;
  band[bandIdx].currentStepIdx = idxStep;
  band[bandIdx].lastMode = currentMode;
  band[bandIdx].lastBfo = currentBFO;
  if (up)
    bandIdx = (bandIdx < lastBand) ? bandIdx + 1 : 0;
  else
    bandIdx = (bandIdx > 0) ? bandIdx - 1 : lastBand;
  useBand();
  saveAllReceiverInformation();
}

void bandUp() {
  bandChange(true);
}

/*
   Goes to the previous band (see Band table)
*/
void bandDown() {
  bandChange(false);
}

/*
   This function loads the contents of the ssb_patch_content array into the CI (Si4735) and starts the radio on
   SSB mode.
*/
void loadSSB() {
  // si4735.setI2CFastModeCustom(700000); // It is working. Faster, but I'm not sure if it is safe.
  si4735.queryLibraryId();  // Is it really necessary here? I will check it.
  si4735.patchPowerUp();
  delay(50);
  si4735.downloadCompressedPatch(ssb_patch_content, size_content, cmd_0x15, cmd_0x15_size);
  si4735.setSSBConfig(bandwidthSSB[bwIdxSSB].idx, 1, 0, 1, 0, 1);
  ssbLoaded = true;
}

/*
   Deferred frequency tuning helpers.
   Each encoder tick updates currentFrequency and the display only.
   The accumulated frequency is applied to the SI473x after TUNE_DELAY ms
   of inactivity, avoiding a tune/mute for every encoder tick.
*/
void applyPendingTune() {
  if (!tunePending) return;
  tunePending = false;
  si4735.setFrequency(currentFrequency);
}

void stepCurrentFrequency(int8_t direction, uint8_t mult) {
  uint16_t step = tabStep[idxStep] * mult;
  if (direction > 0) {
    if (currentFrequency + step > band[bandIdx].maximumFreq)
      currentFrequency = band[bandIdx].minimumFreq;
    else
      currentFrequency += step;
  } else {
    if (currentFrequency < band[bandIdx].minimumFreq + step)
      currentFrequency = band[bandIdx].maximumFreq;
    else
      currentFrequency -= step;
  }
}

void applyFmStereo() {
  if (currentMode != FM) return;
  if (fmStereoMode == 2) {
    si4735.setFmBlendMonoThreshold(127);
    si4735.setFmBlendStereoThreshold(127);
  } else if (fmStereoMode == 1) {
    si4735.setFmBlendMonoThreshold(0);
    si4735.setFmBlendStereoThreshold(0);
  } else {
    si4735.setFmBlendMonoThreshold(20);
    si4735.setFmBlendStereoThreshold(49);
  }
}

/*
   Switch the radio to current band.
   The bandIdx variable points to the current band.
   This function change to the band referenced by bandIdx (see table band).
*/
void useBand() {
  tunePending = false;  // useBand() tunes the SI473x itself
  if (!stationMenuActive) cleanBfoRdsInfo();
  Band &b = band[bandIdx];
  uint16_t stp = tabStep[b.currentStepIdx];
  uint8_t bt = b.bandType;
  si4735.setTuneFrequencyAntennaCapacitor(bt == SW_BAND_TYPE);
  if (bt == FM_BAND_TYPE) {
    currentMode = FM;
    si4735.setFM(b.minimumFreq, b.maximumFreq, b.currentFreq, stp);
    bfoOn = ssbLoaded = false;
    si4735.setRdsConfig(3, 3, 3, 3, 3);
    si4735.setFifoCount(1);
    bwIdxFM = b.bandwidthIdx;
    if (bwIdxFM > 4) bwIdxFM = 0;
    si4735.setFmBandwidth(bandwidthFM[bwIdxFM].idx);
    applyFmStereo();
  } else {
    uint8_t wanted = b.lastMode;
    if (wanted != LSB && wanted != USB) wanted = AM;
    bwIdxSSB = b.bwIdxSSB;
    if (bwIdxSSB > 5) bwIdxSSB = 4;

    if (wanted == AM) {
      currentMode = AM;
      bfoOn = false;
      ssbLoaded = false;
      si4735.setAM(b.minimumFreq, b.maximumFreq, b.currentFreq, stp);
      si4735.setAutomaticGainControl((disableAgc = (agcIdx > 0)), agcNdx);
      si4735.setAmSoftMuteMaxAttenuation(smIdx);
      bwIdxAM = b.bandwidthIdx;
      if (bwIdxAM > maxFilterAM) bwIdxAM = 4;
      si4735.setBandwidth(bandwidthAM[bwIdxAM].idx, 1);
    } else {
      if (!ssbLoaded) loadSSB();
      currentMode = wanted;
      currentBFO = b.lastBfo;
      si4735.setSSB(b.minimumFreq, b.maximumFreq, b.currentFreq, stp, currentMode);
      si4735.setSsbSoftMuteMaxAttenuation(0);  // Disable Soft Mute for SSB
      si4735.setSSBAudioBandwidth(bandwidthSSB[bwIdxSSB].idx);
      si4735.setSSBSidebandCutoffFilter(bwIdxSSB >= 3);
      si4735.setSSBBfo(currentBFO);
    }
    si4735.setAvcAmMaxGain(avcIdx);
  }
  currentFrequency = b.currentFreq;
  idxStep = b.currentStepIdx;
  b.lastMode = currentMode;
  b.lastBfo = currentBFO;
  if (!stationMenuActive) showStatus();
  resetEepromDelay();
}

/**
   Changes the step frequency value based on encoder rotation
*/
void doStep(int8_t v) {
  // When the BFO step is selected with the STEP button, the encoder changes it
  if (bfoStepActive()) {
    currentBFOStep = (currentBFOStep == 25) ? 10 : 25;
    showBFO();
  } else {
    idxStep = (v == 1) ? idxStep + 1 : idxStep - 1;
    if (idxStep > lastStep)
      idxStep = 0;
    else if (idxStep < 0)
      idxStep = lastStep;

    si4735.setFrequencyStep(tabStep[idxStep]);
    band[bandIdx].currentStepIdx = idxStep;
    showStep();
  }
}

/**
   Changes the volume based on encoder rotation
*/
void applyVolume() {
  si4735.setVolume((isMuted || sqlMuted) ? 0 : volume);
}

void doVolume(int8_t v) {
  bool wasMuted = isMuted;
  if (isMuted) isMuted = false;
  if (v > 0) {
    if (volume < 63) volume++;
  } else {
    if (volume > 0) volume--;
  }
  applyVolume();
  if (wasMuted)
    saveAllReceiverInformation();
  showVolume();
}

void toggleMute() {
  isMuted = !isMuted;
  applyVolume();
  saveAllReceiverInformation();
  showVolume();
}

/**
   Switches the AGC/Attenuation based on encoder rotation
*/
void doAttenuation(int8_t v) {
  agcIdx = adjWrap((uint8_t *)&agcIdx, (v == 1) ? 1 : -1, 37);

  disableAgc = (agcIdx > 0);  // if true, disable AGC; esle, AGC is enable

  if (agcIdx > 1)
    agcNdx = agcIdx - 1;
  else
    agcNdx = 0;

  // Sets AGC on/off and gain
  si4735.setAutomaticGainControl(disableAgc, agcNdx);

  showAttenuation();
  //delay(MIN_ELAPSED_TIME); // waits a little more for releasing the button.
}

/**
   SoftMute control
*/
void doSoftMute(int8_t v) {
  if (currentMode != FM) {
    smIdx = adjWrap((uint8_t *)&smIdx, (v == 1) ? 1 : -1, 32);
    si4735.setAmSoftMuteMaxAttenuation(smIdx);

    showSoftMute();
    delay(MIN_ELAPSED_TIME);  // waits a little more for releasing the button.
  }
}

/**
   Switches the bandwidth based on encoder rotation
*/
void doBandwidth(uint8_t v) {
  int8_t d = (v == 1) ? 1 : -1;
  if (isSsb()) {
    bwIdxSSB = adjWrap((uint8_t *)&bwIdxSSB, d, 5);
    band[bandIdx].bwIdxSSB = bwIdxSSB;
    si4735.setSSBAudioBandwidth(bandwidthSSB[bwIdxSSB].idx);
    si4735.setSSBSidebandCutoffFilter(bwIdxSSB >= 3);
  } else if (currentMode == AM) {
    bwIdxAM = adjWrap((uint8_t *)&bwIdxAM, d, maxFilterAM);
    band[bandIdx].bandwidthIdx = bwIdxAM;
    si4735.setBandwidth(bandwidthAM[bwIdxAM].idx, 1);
  } else {
    bwIdxFM = adjWrap((uint8_t *)&bwIdxFM, d, 4);
    band[bandIdx].bandwidthIdx = bwIdxFM;
    si4735.setFmBandwidth(bandwidthFM[bwIdxFM].idx);
  }
  showBandwidth();
}

/*
   Global saved stations menu (scrolling list, 4 visible rows like settings)
*/
uint8_t stationListTotal(uint8_t count) {
  return count + 5 + (count < MAX_STATIONS);
}

const char stationModeNames[] PROGMEM = "   \0LSB\0USB\0AM \0";

void drawStationRow(uint8_t y, uint8_t ordinal, uint8_t count, uint8_t total) {
  oled.fill(0, y, 128);
  oled.setCursor(0, y);
  oled.print(ordinal == stationMenuIdx ? '>' : ' ');

  if (ordinal >= count) {
    const __FlashStringHelper *label = F("SAVE STATION");
    uint8_t base = count + (count < MAX_STATIONS);
    if (ordinal >= base) {
      uint8_t action = ordinal - base;
      label = F("SCAN");
      if (action == 1) label = F("SCAN ALL + SAVE");
      else if (action == 2) label = F("SCAN PRESETS");
      else if (action == 3) label = F("CLEAR ALL");
      else if (action == 4) label = F("EXIT");
    }
    oled.print(label);
    return;
  }

  if (!readSavedStation(ordinal)) return;

  char bandName[6];
  getBandName(stInfo.band, bandName);
  oled.print(bandName);
  oled.setCursor(36, y);

  char freqTxt[8];
  convertToChar(stInfo.freq, freqTxt, band[stInfo.band].bandType == FM_BAND_TYPE);
  oled.print(freqTxt);
  oled.print(' ');
  oled.print((const __FlashStringHelper *)(stationModeNames + stInfo.mode * 4));
}

__attribute__((noinline)) void drawStationMenu() {
  oled.setFont(FONT6X8);
  uint8_t count = stationCount();
  uint8_t total = stationListTotal(count);
  for (uint8_t r = 0; r < STATION_MENU_ROWS; r++) {
    uint8_t item = stationMenuTop + r;
    if (item < total) drawStationRow(r, item, count, total);
    else oled.fill(0, r, 128);
  }
}

void keepStationSelectionVisible() {
  if (stationMenuIdx < stationMenuTop)
    stationMenuTop = stationMenuIdx;
  else if (stationMenuIdx >= stationMenuTop + STATION_MENU_ROWS)
    stationMenuTop = stationMenuIdx - (STATION_MENU_ROWS - 1);
}

void enterStationMenu() {
  applyPendingTune();
  disableCommand(NULL, false, NULL);
  encoderCount = 0;
  uint8_t count = stationCount();
  stationMenuIdx = count < MAX_STATIONS ? count : 0;  // default: NEW STATION
  for (uint8_t i = 0; i < count; i++) {
    if (readSavedStation(i) && stInfo.freq == currentFrequency &&
        band[stInfo.band].bandType == band[bandIdx].bandType) {
      stationMenuIdx = i;  // highlight the preset matching the current frequency
      break;
    }
  }
  stationMenuTop = 0;
  keepStationSelectionVisible();
  stationMenuActive = true;
  stamp(&stationMenuTimer);
  oled.clear();
  drawStationMenu();
}

void storeCurrentStation(uint8_t slot) {
  writeSavedStation(slot, bandIdx, currentFrequency, currentMode, isSsb() ? currentBFO : 0);
  saveAllReceiverInformation();  // Also stores app_id if EEPROM was empty/reset
  stationMenuIdx = slot;
  keepStationSelectionVisible();
  drawStationMenu();
  stamp(&stationMenuTimer);
}

void saveCurrentStation() {
  uint8_t count = stationCount();
  uint8_t base = count + (count < MAX_STATIONS);
  if (stationMenuIdx == base + 3) {
    // CLEAR ALL: long press wipes all saved presets
    clearAllStations();
    stationMenuIdx = 0;
    stationMenuTop = 0;
    drawStationMenu();
    stamp(&stationMenuTimer);
    return;
  }
  if (stationMenuIdx >= count) {
    stamp(&stationMenuTimer);  // NEW STATION / SCAN / SAVE / PRESET / EXIT: long press does nothing
    return;
  }
  storeCurrentStation(stationMenuIdx);  // overwrite selected preset
}

void deleteSelectedStation() {
  uint8_t count = stationCount();
  if (stationMenuIdx >= count) return;  // only saved presets can be deleted
  for (uint8_t i = stationMenuIdx; i + 1 < count; i++) {
    if (readSavedStation(i + 1))
      writeSavedStation(i, stInfo.band, stInfo.freq, stInfo.mode, stInfo.bfo);
  }
  writeSavedStation(count - 1, 0xFF, 0, 0, 0);  // mark the last slot as empty
  drawStationMenu();
  stamp(&stationMenuTimer);
}

void startScan(uint8_t scanMode);

__attribute__((noinline)) bool tuneToPreset(uint8_t idx) {
  if (!readSavedStation(idx)) return false;
  bandIdx = stInfo.band;
  band[bandIdx].currentFreq = stInfo.freq;
  band[bandIdx].lastMode = stInfo.mode;
  band[bandIdx].lastBfo = stInfo.bfo;
  currentBFO = stInfo.bfo;
  useBand();
  return true;
}

void selectStationPreset(uint8_t idx) {
  uint8_t count = stationCount();
  uint8_t base = count + (count < MAX_STATIONS);
  if (idx >= base) {
    uint8_t action = idx - base;
    if (action < 3) {
      closeStationMenu();
      startScan(action);  // SCAN_BAND, SCAN_SAVE, SCAN_PRESET
      return;
    }
    if (action == 3) {
      // CLEAR ALL: short press does nothing, use long press
      stamp(&stationMenuTimer);
      return;
    }
    closeStationMenu();  // EXIT
    return;
  }
  if (idx == count) {
    // NEW STATION: short press appends the current station
    storeCurrentStation(count);
    return;
  }
  saveAllReceiverInformation();  // Preserve the old band state before switching
  markBack();
  encoderCount = 0;
  if (!tuneToPreset(idx)) {
    stamp(&stationMenuTimer);
    return;
  }
  saveAllReceiverInformation();
  stamp(&stationMenuTimer);
  rssiPulse();
  // List contents and selection did not change, so the preset screen remains untouched.
}

void closeStationMenu() {
  stationMenuActive = false;
  encoderCount = 0;
  showHome();
}

/**
   disble command buttons and keep the current status of the last command button pressed
*/
void disableCommand(bool *b, bool value, void (*showFunction)()) {
  static bool anyOn = false;
  if (anyOn) {
    cmdVolume = false;
    cmdAgcAtt = false;
    cmdStep = false;
    cmdBw = false;
    cmdBand = false;
    cmdSoftMute = false;
    stepBfo = false;
    // Restore the permanent SM indicator (left of line 1)
    showSoftMute();
    showStep();
    showAttenuation();
    showBandwidth();
    showBandDesc();

    anyOn = false;
  }
  if (b != NULL)  // rescues the last status of the last command only the parameter is not null
    *b = anyOn = value;
  if (showFunction != NULL)  //  show the desired status only if it is necessary.
    showFunction();

  rssiPulse();
}

// Ends volume adjustment mode and restores the main screen (or keeps MUTE visible).
void exitVolumeAdjustment() {
  if (!cmdVolume) return;
  disableCommand(&cmdVolume, false, NULL);
  if (isMuted) {
    showVolume();
  } else {
    showFrequency();
    volumeDisplayActive = false;
  }
}

uint8_t batteryTenths() {
  // ~adc * 6.4375 mV (calibrated 500..643 -> ~3.22..4.14 V), returned in 0.1 V
  uint16_t v = battAdc > 643 ? 643 : battAdc;
  return (v * 66u) >> 10;
}

void checkLowBattery() {
  if (battPercent <= LOW_BATT_PCT) {
    if (!lowBattWarned) {
      lowBattWarned = true;
      showMessage("LOW BAT");
    }
  } else {
    lowBattWarned = false;
  }
}

/* ---------- Settings menu (long press MODE) ---------- */

const char menuLabels[] PROGMEM = "SQL\0SLEEP\0BRIGHT\0DIM\0AVC\0FM\0METER\0BATT\0LOCK\0EXIT";

// Рисует одну строку меню в строке y (0..3) с курсором в начале
void drawMenuRow(uint8_t item, uint8_t y) {
  oled.fill(0, y, 128);  // очистить строку

  oled.setCursor(0, y);  // ВАЖНО: позиционируем курсор по Y
  oled.invertOutput(menuEdit && item == menuIdx);
  oled.print((!menuEdit && item == menuIdx) ? '>' : ' ');

  const char *p = menuLabels;
  for (uint8_t k = 0; k < item; k++)
    while (pgm_read_byte(p++)) {}

  char c;
  while ((c = pgm_read_byte(p++)))
    oled.print(c);
  oled.print(' ');

  switch (item) {
    case MENU_FM:
      oled.print(fmStereoMode == 0 ? F("AUTO") : (fmStereoMode == 1 ? F("STEREO") : F("MONO")));
      break;
    case MENU_METER:
      oled.print(smeterMode ? F("S-UNIT") : F("BARS"));
      break;
    case MENU_BAT:
      {
        oled.print(battPercent);
        oled.print('%');
        oled.print(' ');
        uint8_t t = batteryTenths();
        oled.print(t / 10);
        oled.print('.');
        oled.print(t % 10);
        oled.print('V');
        break;
      }
    case MENU_LOCK:
      oled.print(keyLocked ? F("ON") : F("OFF"));
      break;
    case MENU_EXIT:
      break;
    default:
      {
        uint16_t v = avcIdx;
        char suf = 0;
        if (item == MENU_SQL) v = sqlThreshold;
        else if (item == MENU_SLEEP) { v = sleepMinutesTab[sleepIdx]; suf = 'm'; }
        else if (item == MENU_BRIGHT) v = brightnessIdx + 1;
        else if (item == MENU_DIM) { v = dimTimeoutTab[dimIdx]; suf = 's'; }
        if (!v) oled.print(F("OFF"));
        else {
          oled.print(v);
          if (suf) oled.print(suf);
        }
      }
  }
  oled.invertOutput(false);
}

void drawMenu() {
  oled.setFont(FONT6X8);
  for (uint8_t r = 0; r < 4; r++) {
    uint8_t item = menuTop + r;
    if (item < MENU_COUNT) drawMenuRow(item, r);
    else oled.fill(0, r, 128);
  }
}

void closeMenu() {
  menuActive = false;
  menuEdit = false;
  encoderCount = 0;
  oled.invertOutput(false);
  showHome();
  saveAllReceiverInformation();
  touch();
}

void openMenu() {
  pendingClick = false;
  applyPendingTune();
  disableCommand(NULL, false, NULL);
  menuActive = true;
  menuEdit = false;
  menuIdx = MENU_SQL;
  menuTop = 0;
  stamp(&menuTimer);
  encoderCount = 0;
  oled.clear();
  drawMenu();
}

__attribute__((noinline)) uint8_t adjWrap(uint8_t *p, int8_t d, uint8_t hi) {
  int8_t v = (int8_t)*p + d;
  if (v < 0) v = hi;
  else if (v > (int8_t)hi) v = 0;
  *p = v;
  return v;
}

__attribute__((noinline)) uint8_t adjClamp(uint8_t *p, int8_t d, uint8_t lo, uint8_t hi, uint8_t stp) {
  int8_t v = (int8_t)*p + d * stp;
  if (v < (int8_t)lo) v = lo;
  else if (v > (int8_t)hi) v = hi;
  *p = v;
  return v;
}

void menuAdjust(int8_t d) {
  switch (menuIdx) {
    case MENU_SQL:
      adjClamp(&sqlIdx, d, 0, 20, 1);
      sqlThreshold = sqlIdx * 2;
      if (sqlThreshold == 0) sqlMuted = false;
      applyVolume();
      break;
    case MENU_SLEEP:
      adjWrap(&sleepIdx, d, 6);
      sleepActive = sleepMinutesTab[sleepIdx] != 0;
      sleepEndTime = millis() + sleepMsTab[sleepIdx];
      break;
    case MENU_BRIGHT:
      adjWrap(&brightnessIdx, d, 7);
      brightVal = 24 + brightnessIdx * 33;
      screenDimmed = false;
      oled.setContrast(brightVal);
      touch();
      break;
    case MENU_DIM:
      adjWrap(&dimIdx, d, 3);
      if (dimIdx == 0 && screenDimmed) {
        screenDimmed = false;
        oled.setContrast(brightVal);
      }
      touch();
      break;
    case MENU_AVC:
      adjClamp((uint8_t *)&avcIdx, d, 12, 90, 2);
      if (currentMode != FM) si4735.setAvcAmMaxGain(avcIdx);
      break;
    case MENU_FM:
      adjWrap(&fmStereoMode, d, 2);
      applyFmStereo();
      break;
    case MENU_METER:
      smeterMode = 1 - smeterMode;
      showRSSI();
      break;
  }
  drawMenu();
}

void menuActivate() {
  switch (menuIdx) {
    case MENU_LOCK:
      keyLocked = true;
      closeMenu();
      showMessage("LOCKED");
      return;
    case MENU_EXIT:
      closeMenu();
      return;
    case MENU_BAT:
      showBatt();
      drawMenu();
      return;
    default:
      menuEdit = true;
      drawMenu();
      return;
  }
}

void menuHandle(uint8_t ev) {
  if (ev == BUTTONEVENT_FIRSTLONGPRESS) {
    closeMenu();
    return;
  }
  if (ev == BUTTONEVENT_SHORTPRESS) {
    if (menuEdit) {
      menuEdit = false;
      drawMenu();
    } else {
      menuActivate();
    }
  }
  if (encoderCount != 0) {
    int8_t d = encoderCount > 0 ? 1 : -1;
    encoderCount = 0;
    if (menuEdit) {
      menuAdjust(d);
    } else {
      int v = (int)menuIdx + d;
      if (v < 0) v = MENU_COUNT - 1;
      else if (v >= MENU_COUNT) v = 0;
      menuIdx = v;
      if (menuIdx < menuTop) menuTop = menuIdx;
      else if (menuIdx >= menuTop + 4) menuTop = menuIdx - 3;
      drawMenu();
    }
    stamp(&menuTimer);
  }
}

/* ---------- Band and preset scanner (blocking, stop by any button) ---------- */

bool anyButtonDown() {
  return !(PINB & 0x0F) || !(PIND & 0xF0) || !(PINC & 0x01);
}

__attribute__((noinline)) uint8_t pollButtons() {
  btn_Bandwidth.checkEvent(buttonEvent);
  btn_BandUp.checkEvent(buttonEvent);
  btn_BandDn.checkEvent(buttonEvent);
  btn_VolumeUp.checkEvent(buttonEvent);
  btn_VolumeDn.checkEvent(buttonEvent);
  uint8_t agcEv = btn_AGC.checkEvent(buttonEvent);
  btn_Step.checkEvent(buttonEvent);
  return agcEv;
}

__attribute__((noinline)) void showHome() {
  oled.clear();
  showStatus();
  showBatt();
  rssiPulse();
}

__attribute__((noinline)) void volumeTimeout() {
  if (volumeDisplayActive && (millis() - volumeDisplayStarted) >= VOLUME_DISPLAY_TIME) {
    if (cmdVolume) disableCommand(NULL, false, NULL);
    if (isMuted) {
      showVolume();  // keep MUTE visible, volumeDisplayActive stays true
    } else {
      showFrequency();  // restore only the frequency/unit area
      volumeDisplayActive = false;
    }
  }
}

void encoderSingleClick() {
  if (isSsb()) {
    applyPendingTune();
    bfoOn = !bfoOn;
    if (bfoOn)
      showBFO();
    showStatus();
    disableCommand(NULL, false, NULL);
  } else if (currentMode == FM || currentMode == AM) {
    startScan(SCAN_BAND);  // программный поиск вместо аппаратного seek
  }
}

void scanFinish() {
  encoderCount = 0;
  tunePending = false;
  applyVolume();
  showHome();
  saveAllReceiverInformation();
  touch();
}

void startScan(uint8_t scanMode) {
  applyPendingTune();
  markBack();
  pendingClick = false;
  if (scanMode == SCAN_SAVE) saveAllReceiverInformation();  // Store app_id before writing presets
  uint16_t start = currentFrequency;
  uint8_t startMode = currentMode;
  int16_t startBfo = currentBFO;
  uint8_t startBand = bandIdx;
  bool found = false, stopped = false, memFull = false;
  uint8_t saved = 0;
  bool scanAgc = scanMode != SCAN_PRESET && currentMode != FM;
  if (scanAgc) si4735.setAutomaticGainControl(0, 0);  // search with AGC enabled

  if (scanMode != SCAN_PRESET) {
    si4735.setVolume(0);  // keep the scanner silent
    uint16_t minF = band[bandIdx].minimumFreq, maxF = band[bandIdx].maximumFreq;
    uint16_t step = (band[bandIdx].bandType == FM_BAND_TYPE) ? 10 : tabStep[idxStep];
    if (!step) step = 1;
    bool ssb = isSsb();
    uint8_t th = sqlThreshold ? sqlThreshold : (ssb ? DEFAULT_SCAN_RSSI_SSB : DEFAULT_SCAN_RSSI);
    oled.clear();
    showStatus();
    oled.fill(0, 2, 128);
    oled.setCursor(0, 2);
    oled.print(F("SEARCH"));
    bool wrapped = false;
    bool first = (scanMode == SCAN_SAVE);
    uint16_t f = first ? minF : start;
    do {
      if (!first) {
        f += step;
        if (f > maxF) {
          if (scanMode == SCAN_SAVE) break;
          f = minF;
          wrapped = true;
        }
      }
      first = false;
      currentFrequency = f;
      si4735.setFrequency(f);
      showFrequency();
      delay(SCAN_DWELL_MS);
      if (anyButtonDown() || encoderCount) {
        stopped = true;
        break;
      }
      si4735.getCurrentReceivedSignalQuality();
      rssi = si4735.getCurrentRSSI();
      snr = si4735.getCurrentSNR();
      if (rssi >= th && snr >= DEFAULT_SCAN_SNR) {
        if (scanMode != SCAN_SAVE) {
          found = true;
          break;
        }
        if (!isStationSaved(f)) {
          uint8_t count = stationCount();
          if (count >= MAX_STATIONS) {
            memFull = true;
            break;
          }
          writeSavedStation(count, bandIdx, f, currentMode, ssb ? currentBFO : 0);
          saved++;
        }
      }
    } while (scanMode == SCAN_SAVE || !(wrapped && f >= start));
  } else {
    uint8_t n = stationCount();
    if (!n) {
      showMessage("NONE");
      return;
    }
    for (uint8_t i = 0; i < n && !stopped; i++) {
      if (!tuneToPreset(i)) continue;
      oled.fill(0, 2, 128);
      oled.setCursor(0, 2);
      oled.print(F("PRESET "));
      oled.print(i + 1);
      oled.print('/');
      oled.print(n);
      uint32_t t0 = millis();
      while ((millis() - t0) < PRESET_SCAN_DWELL_MS) {
        if (anyButtonDown() || encoderCount) {
          stopped = true;
          break;
        }
        delay(20);
      }
    }
  }

  if (!found && !stopped) {
    if (scanMode == SCAN_BAND) {
      currentFrequency = start;
      si4735.setFrequency(start);
    } else {
      bandIdx = startBand;
      band[bandIdx].currentFreq = start;
      band[bandIdx].lastMode = startMode;
      band[bandIdx].lastBfo = startBfo;
      currentBFO = startBfo;
      useBand();
    }
  }
  if (scanAgc) si4735.setAutomaticGainControl(disableAgc, agcNdx);
  if (found) sqlMuted = false;
  scanFinish();
  if (scanMode == SCAN_SAVE) {
    if (memFull) {
      showMessage("FULL");
    } else if (!stopped) {
      if (saved) {
        char msg[10];
        msg[0] = 'S'; msg[1] = 'A'; msg[2] = 'V'; msg[3] = 'E'; msg[4] = 'D'; msg[5] = ' ';
        *appendUint(&msg[6], saved) = 0;
        showMessage(msg);
      } else {
        showMessage("NONE");
      }
    }
  } else if (scanMode == SCAN_BAND) {
    if (found) showMessage("FOUND");
    else if (!stopped) showMessage("NO SIG");
  } else if (!stopped) {
    showMessage("DONE");
  }
}

/* ---------- Sleep timer ---------- */

EMPTY_INTERRUPT(PCINT0_vect)
EMPTY_INTERRUPT(PCINT1_vect)
EMPTY_INTERRUPT(PCINT2_vect)

void enterSleep() {
  sleepActive = false;
  sleepIdx = 0;
  applyPendingTune();
  si4735.setVolume(0);
  si4735.powerDown();
  oled.off();
  delay(100);
  PCMSK0 = 0x0F;  // D8..D11
  PCMSK1 = 0x01;  // A0 (encoder button)
  PCMSK2 = 0xF0;  // D4..D7
  PCIFR |= (1 << PCIF0) | (1 << PCIF1) | (1 << PCIF2);
  PCICR |= (1 << PCIE0) | (1 << PCIE1) | (1 << PCIE2);
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
  sleep_mode();
  sleep_disable();
  PCICR = 0;
  PCMSK0 = PCMSK1 = PCMSK2 = 0;
  // Wake up: reinitialize display and radio
  oled.on();
  screenDimmed = false;
  oled.setContrast(brightContrast());
  ssbLoaded = false;
  bfoOn = false;
  encoderCount = 0;
  si4735.radioPowerUp();
  delay(500);
  useBand();
  previousFrequency = currentFrequency;
  applyVolume();
  showHome();
  touch();
  stamp(&elapsedBatt);
}

/* ---------- Back (A/B) and single encoder click ---------- */

void goBack() {
  if (!backValid) return;
  applyPendingTune();
  band[bandIdx].currentFreq = currentFrequency;
  band[bandIdx].lastMode = currentMode;
  band[bandIdx].lastBfo = currentBFO;
  uint8_t oldBand = bandIdx;
  uint8_t oldMode = currentMode;
  uint16_t oldFreq = currentFrequency;
  int16_t oldBfo = currentBFO;
  bandIdx = backSt.band;
  band[bandIdx].lastMode = backSt.mode;
  band[bandIdx].lastBfo = backSt.bfo;
  band[bandIdx].currentFreq = backSt.freq;
  backSt.band = oldBand;
  backSt.mode = oldMode;
  backSt.freq = oldFreq;
  backSt.bfo = oldBfo;
  oled.clear();
  useBand();
  showMessage("A/B");
  saveAllReceiverInformation();
  rssiPulse();
}

__attribute__((noinline)) bool cmdActive() {
  return cmdVolume || cmdAgcAtt || cmdStep || cmdBw || cmdBand || cmdSoftMute;
}

void loop() {
#if defined(DEBUG) && defined(DEBUG_BUTTONS_ONLY)
  btn_BandUp.checkEvent(buttonEvent);
  btn_BandDn.checkEvent(buttonEvent);
  btn_VolumeUp.checkEvent(buttonEvent);
  btn_VolumeDn.checkEvent(buttonEvent);
  btn_Bandwidth.checkEvent(buttonEvent);
  btn_AGC.checkEvent(buttonEvent);
  btn_Step.checkEvent(buttonEvent);
  btn_Mode.checkEvent(buttonEvent);
  btn_Encoder.checkEvent(buttonEvent);
  return;
#endif
  // Encoder push button event (short/long press)
  uint8_t encoderButtonEvent = btn_Encoder.checkEvent(buttonEvent);
  if (encoderButtonEvent || encoderCount)
    inputActivity();

  // Sleep timer expiry
  if (sleepActive && (millis() >= sleepEndTime)) {
    enterSleep();
    return;
  }

  // Key lock: only long MODE unlocks
  if (keyLocked) {
    uint8_t modeEv = btn_Mode.checkEvent(modeEvent);
    pollButtons();
    encoderCount = 0;
    if (modeEv == BUTTONEVENT_FIRSTLONGPRESS) {
      keyLocked = false;
      showMessage("UNLOCK");
    } else if (encoderButtonEvent == BUTTONEVENT_SHORTPRESS) {
      showMessage("LOCKED");
    }
    volumeTimeout();
    // Если MUTE активен, но индикатор не показан — вернуть его
    if (isMuted && !volumeDisplayActive) {
      showVolume();
    }
    delay(10);
    return;
  }

  // Settings menu
  if (menuActive) {
    uint8_t modeEv = btn_Mode.checkEvent(modeEvent);
    pollButtons();
    if (modeEv == BUTTONEVENT_SHORTPRESS) {
      closeMenu();
      return;
    }
    menuHandle(encoderButtonEvent);
    if (menuActive && (millis() - menuTimer) >= MENU_TIMEOUT)
      closeMenu();
    delay(10);
    return;
  }

  // Saved stations menu
  if (stationMenuActive) {
    // Poll and ignore the other buttons while the menu is open
    uint8_t agcEv = pollButtons();
    btn_Mode.checkEvent(buttonEvent);
    if (agcEv == BUTTONEVENT_FIRSTLONGPRESS)
      deleteSelectedStation();

    if (encoderButtonEvent == BUTTONEVENT_FIRSTLONGPRESS) {
      // Long press overwrites the selected preset (ignored on NEW STATION / CLEAR ALL)
      saveCurrentStation();
    } else if (encoderButtonEvent == BUTTONEVENT_SHORTPRESS) {
      // Short press selects preset, adds NEW STATION or activates CLEAR ALL
      selectStationPreset(stationMenuIdx);
    }

    if (stationMenuActive && encoderCount != 0) {
      // Rotate encoder to move through the scrolling preset list
      uint8_t count = stationCount();
      uint8_t total = stationListTotal(count);
      if (total) {
        if (encoderCount > 0) {
          if (++stationMenuIdx >= total) stationMenuIdx = 0;
        } else {
          if (stationMenuIdx == 0) stationMenuIdx = total - 1;
          else stationMenuIdx--;
        }
        keepStationSelectionVisible();
        drawStationMenu();
      }
      encoderCount = 0;
      stamp(&stationMenuTimer);
    }

    if (stationMenuActive && (millis() - stationMenuTimer) >= STATION_MENU_TIMEOUT) {
      closeStationMenu();
    }
    delay(10);
    return;
  }

  // Long press on the encoder performs the former short-click action (except exiting edit mode)
  if (encoderButtonEvent == BUTTONEVENT_FIRSTLONGPRESS) {
    pendingClick = false;
    if (!cmdActive()) encoderSingleClick();
    delay(10);
    return;
  }

  // Check if the encoder has moved.
  if (encoderCount != 0) {
    noInterrupts();
    int encDelta = encoderCount;
    encoderCount = 0;
    bool encFast = encFastSpin;
    interrupts();
    int8_t encDir = (encDelta > 0) ? 1 : -1;
    uint16_t encTicks = (encDelta > 0) ? encDelta : -encDelta;
    inputActivity();
    if (cmdVolume)
      doVolume(encDir);
    else if (cmdAgcAtt)
      doAttenuation(encDir);
    else if (cmdStep)
      doStep(encDir);
    else if (cmdBw)
      doBandwidth(encDir);
    else if (cmdSoftMute)
      doSoftMute(encDir);
    else if (cmdBand) {
      if (encDir > 0)
        bandUp();
      else
        bandDown();
    } else if (bfoOn) {
      currentBFO = (encDir > 0) ? (currentBFO + currentBFOStep) : (currentBFO - currentBFOStep);
      si4735.setSSBBfo(currentBFO);
      previousFrequency = 0;  // Forces eeprom update
      showBFO();
    } else {
      unsigned long now = millis();
      seekDirection = (encDir > 0) ? 1 : 0;
      uint8_t mult = encFast ? 10 : 1;
      for (uint16_t i = 0; i < encTicks; i++)
        stepCurrentFrequency(encDir, mult);
      showFrequency();
      tunePending = true;
      lastTuneStepTime = now;
    }
    resetEepromDelay();  // if you moved the encoder, something was changed
    rssiPulse();
  }

  // Check button commands
  // check if some button is pressed
  // Shortpress-Events are handled direct, longpress-Events by the specific "event-handler" (the callback function passed to
  // checkEvent
  // If buttonEvent is used as callback, there is no specific functionality attached to longpress, but info is logged on Serial
  // if the flag "DEBUG" is defined (see above)

  if (BUTTONEVENT_SHORTPRESS == btn_Bandwidth.checkEvent(bandwidthEvent)) {
    cmdBw = !cmdBw;
    disableCommand(&cmdBw, cmdBw, showBandwidth);
  }
  if (BUTTONEVENT_SHORTPRESS == btn_BandUp.checkEvent(bandEvent)) {
    cmdBand = !cmdBand;
    disableCommand(&cmdBand, cmdBand, showBandDesc);
  }
  if (BUTTONEVENT_SHORTPRESS == btn_BandDn.checkEvent(bandEvent)) {
    if (currentMode != FM) {
      cmdSoftMute = !cmdSoftMute;
      disableCommand(&cmdSoftMute, cmdSoftMute, showSoftMute);
    }
  }
  if (BUTTONEVENT_SHORTPRESS == btn_VolumeUp.checkEvent(volumeEvent)) {
    if (cmdVolume)
      exitVolumeAdjustment();
    else {
      cmdVolume = true;
      disableCommand(&cmdVolume, cmdVolume, showVolume);
    }
  }
  if (BUTTONEVENT_SHORTPRESS == btn_VolumeDn.checkEvent(volumeEvent)) {
    if (cmdVolume)
      exitVolumeAdjustment();
    toggleMute();
  }
  if (encoderButtonEvent == BUTTONEVENT_SHORTPRESS) {
    if (cmdActive()) {
      pendingClick = false;
      if (cmdVolume)
        exitVolumeAdjustment();
      else
        disableCommand(NULL, false, NULL);
    } else if (bfoOn) {
      pendingClick = false;
      applyPendingTune();
      bfoOn = false;
      showStatus();
    } else if (pendingClick && (millis() - pendingClickMs) < DOUBLE_CLICK_MS) {
      pendingClick = false;
      goBack();
    } else if (backValid) {
      pendingClick = true;
      stamp(&pendingClickMs);
    } else {
      enterStationMenu();
    }
  }
  if (BUTTONEVENT_SHORTPRESS == btn_AGC.checkEvent(agcEvent)) {
    if (currentMode != FM) {
      cmdAgcAtt = !cmdAgcAtt;
      disableCommand(&cmdAgcAtt, cmdAgcAtt, showAttenuation);
    }
  }
  if (BUTTONEVENT_SHORTPRESS == btn_Step.checkEvent(stepEvent)) {
    if (currentMode != FM) {
      // STEP button selects step editing; leave BFO frequency edit mode
      bfoOn = false;
      if (!cmdStep) {
        // Enter step editing: frequency step
        stepBfo = false;
        disableCommand(&cmdStep, true, showStep);
        if (isSsb())
          showBFO();  // redraw BFO line without highlight
      } else if (!stepBfo && isSsb()) {
        // Switch from frequency step to BFO step editing
        disableCommand(&cmdStep, true, NULL);  // reset timeout and redraw unhighlighted
        stepBfo = true;
        showStep();
        showBFO();
      } else {
        // Turn step editing off
        stepBfo = false;
        disableCommand(&cmdStep, false, showStep);
        if (isSsb())
          showBFO();
      }
    }
  }
  uint8_t modeButtonEvent = btn_Mode.checkEvent(modeEvent);
  if (modeButtonEvent == BUTTONEVENT_SHORTPRESS) {
    openMenu();
    return;
  }
  if (modeButtonEvent == BUTTONEVENT_FIRSTLONGPRESS) {
    if (currentMode != FM) {
      if (currentMode == AM) {
        // If you were in AM mode, it is necessary to load SSB patch (every time)
        loadSSB();
        currentMode = LSB;
      } else if (currentMode == LSB) {
        currentMode = USB;
      } else if (currentMode == USB) {
        currentMode = AM;
        ssbLoaded = false;
        bfoOn = false;
      }
      band[bandIdx].currentFreq = currentFrequency;
      band[bandIdx].currentStepIdx = idxStep;
      band[bandIdx].lastMode = currentMode;
      band[bandIdx].lastBfo = currentBFO;
      useBand();
      saveAllReceiverInformation();
    }
  }

  // Apply the accumulated frequency once the encoder has been idle
  if (tunePending && (millis() - lastTuneStepTime) >= TUNE_DELAY)
    applyPendingTune();

  // Show RSSI status only if this condition has changed
  if ((millis() - elapsedRSSI) > MIN_ELAPSED_RSSI_TIME * 9) {
    si4735.getCurrentReceivedSignalQuality();

    uint8_t newRssi = si4735.getCurrentRSSI();
    uint8_t newSnr = si4735.getCurrentSNR();

    if (rssi != newRssi || snr != newSnr) {
      rssi = newRssi;
      snr = newSnr;
      showRSSI();
    }

    // Software squelch with hysteresis
    if (sqlThreshold > 0) {
      bool m = sqlMuted ? (newRssi < sqlThreshold + 3) : (newRssi < sqlThreshold);
      if (m != sqlMuted) {
        sqlMuted = m;
        applyVolume();
      }
    } else if (sqlMuted) {
      sqlMuted = false;
      applyVolume();
    }

    if (countRSSI++ > 3) {
      disableCommand(NULL, false, NULL);  // disable all command buttons
      countRSSI = 0;
    }
    rssiPulse();
  }

  if (currentMode == FM) {
    checkRDS();
  }

  // Show the current frequency only if it has changed
  if (currentFrequency != previousFrequency) {
    if ((millis() - storeTime) > STORE_TIME) {
      saveAllReceiverInformation();
      stamp(&storeTime);
      previousFrequency = currentFrequency;
    }
  }

  // Update battery status once a minute
  if ((millis() - elapsedBatt) > BATT_UPDATE_MS) {
    showBatt();
    checkLowBattery();
    stamp(&elapsedBatt);
  }

  // Automatic display dimming
  if (dimIdx && !screenDimmed && (millis() - lastActivity) >= (unsigned long)dimTimeoutMs[dimIdx]) {
    screenDimmed = true;
    oled.setContrast(DIM_CONTRAST);
  }

  // Delayed single encoder click: opens preset list (double click = A/B back)
  if (pendingClick && (millis() - pendingClickMs) >= DOUBLE_CLICK_MS) {
    pendingClick = false;
    enterStationMenu();
  }

  volumeTimeout();

  delay(10);
}
