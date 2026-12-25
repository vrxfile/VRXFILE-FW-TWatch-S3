/**
 * Alternative firmware for LilyGO T-Watch S3 Plus (VRXFILE-FW-TWatch-S3.ino)
 * Author: Rostislav Varzar
 * Email: vrxfile@mail.ru, vrxfile1987@gmail.com
 * The entire program is contained in a single .ino file.
 *
 * Required libraries (install via Arduino IDE Library Manager):
 * 1. LovyanGFX (by lovyan03)
 * 2. TinyGPSPlus (by Mikal Hart)
 * 3. SensorLib (by Lewis He) - optional, enables Bosch BMA423 hardware pedometer microcode
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <FS.h>
#include <LittleFS.h>
#if __has_include(<FFat.h>)
#define HAS_FFAT_FS 1
#include <FFat.h>
#else
#define HAS_FFAT_FS 0
#endif
#include <esp_partition.h>
#include <time.h>
#include <driver/ledc.h>
#include <driver/gpio.h>
#include <esp_sleep.h>
#include <esp_wifi.h>
#include <esp_bt.h>
#include <esp_idf_version.h>
#include <lwip/etharp.h>
#include <lwip/netif.h>
#include <lwip/tcpip.h>
#include <lwip/ip4_addr.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <BLEHIDDevice.h>
#if ESP_IDF_VERSION_MAJOR >= 5
#include <driver/i2s_std.h>
#include <driver/i2s_pdm.h>
#else
#include <driver/i2s.h>
#endif
#include <LovyanGFX.hpp>
#include <TinyGPS++.h>
#if __has_include(<SensorBMA423.hpp>)
#define HAS_SENSORLIB_BMA423 1
#include <SensorBMA423.hpp>
#else
#define HAS_SENSORLIB_BMA423 0
#endif
#include <math.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

// Firmware, device, and author information
#define FW_NAME             "VRXFILE-FW-TWatch-S3"
#define FW_VERSION_MAJOR    2
#define FW_VERSION_MINOR    0
#define FW_VERSION_PATCH    0
#define DEVICE_NAME         "LILYGO T-Watch S3 Plus"

#define FW_AUTHOR         "Rostislav Varzar"
#define FW_AUTHOR_EMAIL   "vrxfile@mail.ru"
#define FW_SUPPORT_EMAIL  "vrxfile1987@gmail.com"

// WeatherAPI key and NOAA SWPC base URL
#define WEATHER_API_KEY     "fe7c9af56ea44415a60113506262211"
#define NOAA_SWPC_BASE_URL  "https://services.swpc.noaa.gov/products/"

// ============================================================================
// 1. PIN DEFINITIONS (per T-Watch S3 Plus schematics)
// ============================================================================

// System I2C0 bus (AXP2101 PMU, PCF8563 RTC, BMA423, DRV2605L)
#define I2C_SDA_PIN         10
#define I2C_SCL_PIN         11

// Touchscreen I2C1 bus (FT6236 / FT6336U)
#define TOUCH_SDA_PIN       39
#define TOUCH_SCL_PIN       40
#define TOUCH_INT_PIN       16

// ST7789V SPI display pins (240x240)
#define LCD_MOSI_PIN        13
#define LCD_SCLK_PIN        18
#define LCD_DC_PIN          38
#define LCD_CS_PIN          12
#define LCD_BL_PIN          45

// Active mode CPU frequency (80 MHz for reduced power consumption)
#define ACTIVE_CPU_FREQ_MHZ 80

// Wake-up interrupt pins for ESP32-S3 Light Sleep (active LOW with INPUT_PULLUP)
#define BMA423_INT_PIN      14  // BMA423 hardware INT1 line (IO14)
#define WAKE_BUTTON_PIN     0   // User button / BOOT pin (IO0)

// MIA-M10Q GPS module pins (fixed 38400 baud)
#define GPS_RX_PIN          41  // Configured as UART RX
#define GPS_TX_PIN          42  // Configured as UART TX
#define GPS_PPS_PIN         0   // TIMEPULSE / PPS line (shared with IO0 wake button)

// Semtech SX1262 LoRa radio SPI pins (powered via AXP2101 ALDO4)
#define LORA_SCLK_PIN       3
#define LORA_MISO_PIN       4
#define LORA_MOSI_PIN       1
#define LORA_CS_PIN         5
#define LORA_BUSY_PIN       7
#define LORA_RST_PIN        8
#define LORA_DIO1_PIN       9

// IR LED IR12-21C pin (via Q15 MMBT3904 transistor) and LEDC hardware channel
#define IR_SEND_PIN         2
#define IR_LEDC_MODE        LEDC_LOW_SPEED_MODE
#define IR_LEDC_TIMER       LEDC_TIMER_1
#define IR_LEDC_CHANNEL     LEDC_CHANNEL_2
#define IR_LEDC_DUTY_RES    LEDC_TIMER_8_BIT

// PDM microphone (SPM1423HM4H-B) and I2S speaker amplifier (MAX98357A) pins
#define MIC_PDM_CLK_PIN     44
#define MIC_PDM_DATA_PIN    47
#define SPK_I2S_BCK_PIN     48
#define SPK_I2S_WS_PIN      15
#define SPK_I2S_DOUT_PIN    46

// I2C device addresses
#define AXP2101_ADDR        0x34
#define PCF8563_ADDR        0x51
#define FT6336_ADDR         0x38
#define DRV2605_ADDR        0x5A
#define BMA423_ADDR_LOW     0x18
#define BMA423_ADDR_HIGH    0x19

// FT6336U power-saving register definitions (Active / Monitor / Hibernate)
#define FT6336_REG_CTRL             0x86
#define FT6336_REG_TIMEENTERMONITOR 0x87
#define FT6336_REG_PERIODACTIVE     0x88
#define FT6336_REG_PERIODMONITOR    0x89
#define FT6336_REG_G_MODE           0xA4
#define FT6336_REG_PMODE            0xA5
#define FT6336_PMODE_ACTIVE         0x00
#define FT6336_PMODE_MONITOR        0x01
#define FT6336_PMODE_HIBERNATE      0x03

// BMA423 hardware pedometer, 1024-byte FIFO & INT1 interrupt register definitions
#define BMA423_REG_INT_STATUS_0     0x1C
#define BMA423_REG_STEP_COUNTER_0   0x1E
#define BMA423_REG_FIFO_LENGTH_0    0x24
#define BMA423_REG_FIFO_LENGTH_1    0x25
#define BMA423_REG_FIFO_DATA        0x26
#define BMA423_REG_INTERNAL_STATUS  0x2A
#define BMA423_REG_FIFO_CONFIG_0    0x48
#define BMA423_REG_FIFO_CONFIG_1    0x49
#define BMA423_REG_INT1_IO_CTRL     0x53
#define BMA423_REG_INT_LATCH        0x55
#define BMA423_REG_INT_MAP_1        0x56
#define BMA423_REG_PWR_CONF         0x7C
#define BMA423_REG_PWR_CTRL         0x7D
#define BMA423_REG_CMD              0x7E
#define BMA423_SLEEP_FIFO_WAKE_US   4000000ULL // 4.0 s silent Light Sleep timer drain (100 samples = 600 B < 1024 B FIFO)

// Backlight brightness levels (0..255)
#define BRIGHTNESS_FULL     240
#define BRIGHTNESS_HALF     120 // Dimmed by half after 10 seconds
#define BRIGHTNESS_OFF      0   // Turn off after 30 seconds
#define BRIGHTNESS_MIN_PCT  5   // Minimum allowed display brightness (5%)
#define BRIGHTNESS_MIN_PWM  13  // Minimum backlight PWM (~5% of 255), preventing zero active brightness

// Backlight timeouts (in milliseconds)
#define TIMEOUT_DIM_MS      10000UL // 10 seconds to half brightness
#define TIMEOUT_OFF_MS      30000UL // 30 seconds to screen off

// Double/triple tap wake timing parameters
#define DOUBLE_TAP_MIN_MS   60UL
#define DOUBLE_TAP_MAX_MS   450UL

// ============================================================================
// 2. LOVYANGFX DISPLAY CONFIGURATION INSIDE .INO FILE
// ============================================================================

class LGFX_TWatchS3 : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789  _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Light_PWM     _light_instance;

public:
  LGFX_TWatchS3(void) {
    { // SPI bus configuration
      auto cfg = _bus_instance.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;
      cfg.spi_3wire  = true;
      cfg.use_lock   = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = LCD_SCLK_PIN;
      cfg.pin_mosi = LCD_MOSI_PIN;
      cfg.pin_miso = -1;
      cfg.pin_dc   = LCD_DC_PIN;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    { // ST7789 240x240 panel configuration
      auto cfg = _panel_instance.config();
      cfg.pin_cs           = LCD_CS_PIN;
      cfg.pin_rst          = -1;
      cfg.pin_busy         = -1;
      cfg.panel_width      = 240;
      cfg.panel_height     = 240;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 2;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = false;
      cfg.invert           = true;
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;
      _panel_instance.config(cfg);
    }

    { // Backlight PWM configuration (GPIO45 -> Q14 MMBT3904)
      auto cfg = _light_instance.config();
      cfg.pin_bl      = LCD_BL_PIN;
      cfg.invert      = false;
      cfg.freq        = 12000;
      cfg.pwm_channel = 7;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }

    setPanel(&_panel_instance);
  }
};

LGFX_TWatchS3 tft;
LGFX_Sprite canvas(&tft); // Full-screen offscreen buffer (sprite) for flicker-free rendering

// ============================================================================
// 3. DATA STRUCTURES AND APPLICATION STATE
// ============================================================================

// UI screens
enum ScreenState {
  SCREEN_MAIN_MENU = 0,
  SCREEN_CLOCK     = 1,
  SCREEN_GPS       = 2,
  SCREEN_CALC      = 3,
  SCREEN_EARTH     = 4,
  SCREEN_STEPS     = 5,
  SCREEN_IR        = 6,
  SCREEN_CALENDAR  = 7,
  SCREEN_INCLINOMETER = 8,
  SCREEN_WIFI_CONNECT = 9,
  SCREEN_WIFI_LIST    = 10,
  SCREEN_SETTINGS     = 11,
  SCREEN_ASCII        = 12,
  SCREEN_TEMP         = 13,
  SCREEN_PERIODIC     = 14,
  SCREEN_E_ADDITIVES  = 15,
  SCREEN_WIFI_ANALYZER = 16,
  SCREEN_ABOUT_FW     = 17,
  SCREEN_WIFI_INFO    = 18,
  SCREEN_WIFI_JAM     = 19,
  SCREEN_ACCEL        = 20,
  SCREEN_SOUND_SPEC   = 21,
  SCREEN_SOUND_GEN    = 22,
  SCREEN_HOSTS_SCAN   = 23,
  SCREEN_BT_SCAN      = 24,
  SCREEN_SUN_ACTIVITY = 25,
  SCREEN_WEATHER      = 26,
  SCREEN_SYSTEM_INFO  = 27,
  SCREEN_ALARM        = 28,
  SCREEN_STOPWATCH    = 29,
  SCREEN_TIMER        = 30,
  SCREEN_FLASHLIGHT   = 31,
  SCREEN_SOS          = 32,
  SCREEN_MORSE        = 33,
  SCREEN_TETRIS       = 34,
  SCREEN_PAINT        = 35,
  SCREEN_ACCEL_SPEC   = 36,
  SCREEN_BT_KEYBOARD  = 37,
  SCREEN_BT_MOUSE     = 38,
  SCREEN_BT_PRESENTER = 39,
  SCREEN_COLOR_TABLE    = 40,
  SCREEN_RESISTOR_TABLE = 41,
  SCREEN_VOLTAGE_DIVIDER = 42,
  SCREEN_NOTE_CHART      = 43,
  SCREEN_PCB_TRACE       = 44,
  SCREEN_WIFI_SDR        = 45,
  SCREEN_WIFI_CSI        = 46,
  SCREEN_WIFI_AP         = 47,
  SCREEN_NASA_EPIC       = 48,
  SCREEN_GPS_SDR         = 49,
  SCREEN_LORA_SDR        = 50,
  SCREEN_DTMF_TABLE      = 51,
  SCREEN_DTMF_DECODER    = 52,
  SCREEN_MORSE_DECODER   = 53,
  SCREEN_STANDARD_MODEL  = 54,
  SCREEN_CHESS           = 55,
  SCREEN_CHECKERS        = 56,
  SCREEN_PACMAN          = 57,
  SCREEN_ARKANOID        = 58,
  SCREEN_FLAPPY_BIRD     = 59,
  SCREEN_SPACE_INVADERS  = 60,
  SCREEN_TEST_WATCH      = 61,
  SCREEN_WASTELAD        = 62,
  SCREEN_ATOMIC_COMMAND  = 63,
  SCREEN_ZETA_INVADERS   = 64,
  SCREEN_GROGNAK         = 65,
  SCREEN_AUTOMATRON      = 66,
  SCREEN_NUKA_TAPPER     = 67,
  SCREEN_OPENSTREETMAP   = 68,
  SCREEN_TV_OUT          = 69,
  SCREEN_VOICE_RECORDER  = 70
};

// Backlight states
enum BacklightState {
  BL_STATE_FULL = 0,
  BL_STATE_HALF = 1,
  BL_STATE_OFF  = 2
};

// Selectable fields for editing in Clock screen
enum ClockEditField {
  FIELD_HOUR  = 0,
  FIELD_MIN   = 1,
  FIELD_SEC   = 2,
  FIELD_DAY   = 3,
  FIELD_MONTH = 4,
  FIELD_YEAR  = 5,
  FIELD_DOW   = 6,
  FIELD_UTC   = 7
};

// IR transmission protocols
enum IrProtocol {
  IR_PROTO_NEC = 0,
  IR_PROTO_RC5 = 1,
  IR_PROTO_RC6 = 2
};

// Date and time structure
struct DateTimeRTC {
  uint8_t hour;       // 0..23
  uint8_t minute;     // 0..59
  uint8_t second;     // 0..59
  uint8_t day;        // 1..31
  uint8_t month;      // 1..12
  uint16_t year;      // 2000..2099
  uint8_t dayOfWeek;  // 0..6 (0 = Sun, 1 = Mon, ..., 6 = Sat)
};

// Continent label coordinate structure on 3D Earth
struct ContinentLabel {
  const char* name;
  float latDeg;
  float lonDeg;
};

// City coordinate structure on 3D Earth with label offsets
struct CityMarker {
  const char* name;
  float latDeg;
  float lonDeg;
  int8_t labelOffX;
  int8_t labelOffY;
};

// Global state variables
ScreenState currentScreen  = SCREEN_MAIN_MENU;
BacklightState blState     = BL_STATE_FULL;
#define MAIN_MENU_PAGE_COUNT 8
uint8_t mainMenuPage       = 0;                           // Current main menu page (0..7)

DateTimeRTC rtcTime        = {12, 0, 0, 21, 11, 2026, 6}; // Current time read from RTC
DateTimeRTC editTime       = {12, 0, 0, 21, 11, 2026, 6}; // Editing buffer
int8_t utcOffset           = 3;                           // Time zone (default UTC+3)
bool isEditingClock        = false;                       // Edit mode flag
ClockEditField activeField = FIELD_HOUR;                  // Selected field with underline

uint8_t batteryPercent     = 100;                         // Battery charge level (%)
bool batteryCharging       = false;                       // Active battery charging flag (AXP2101)
uint32_t lastRtcReadMs     = 0;                           // RTC polling timer (1 Hz)
uint32_t lastTouchMs       = 0;                           // Timestamp of last screen touch
uint32_t firstWakeTapMs    = 0;                           // Timestamp of first tap in wake sequence
uint32_t lastWakeTapMs     = 0;                           // Timestamp of last tap in wake sequence
uint8_t wakeTapCounter     = 0;                           // Tap counter for wake gesture (2x or 3x)
bool waitingSecondTap      = false;                       // Waiting for repeat tap
bool touchWasPressed       = false;                       // Finger hold flag (debounce)
bool wakeBtnWasPressed     = false;                       // Hardware IO0 button edge/debounce flag
uint32_t wakeBtnLastEdgeMs = 0;                           // Last IO0 button transition timestamp

// State variables for Calendar screen
uint8_t calMonth           = 11;                          // Displayed month (1..12)
uint16_t calYear           = 2026;                        // Displayed year (2000..2099)

// Month and weekday names for Calendar screen
const char* CAL_MONTH_NAMES[12] = {
  "January", "February", "March", "April", "May", "June",
  "July", "August", "September", "October", "November", "December"
};
const char* CAL_WEEKDAYS[7] = {"Mo", "Tu", "We", "Th", "Fr", "Sa", "Su"};

// Objects and variables for GPS operation
HardwareSerial GPSSerial(1);
TinyGPSPlus gps;
TinyGPSCustom gnggaHdop(gps, "GNGGA", 8);                 // HDOP field from $GNGGA sentence
uint32_t currentGpsBaud    = 38400;                       // Fixed GPS UART baud rate (38400)
uint32_t lastGpsByteMs     = 0;                           // Timestamp of last byte received over UART

// Multi-page GPS screen state (0=data, 1=skyplot, 2=SNR, 3=UBX-MON-VER/RF, 4=UBX-NAV-STATUS)
#define GPS_PAGE_COUNT     5
#define GPS_MAX_SATS       24
#define GPS_SAT_STALE_MS   8000UL

struct GpsSatelliteInfo {
  uint8_t prn;          // Satellite PRN / SV ID
  char system;          // 'G'=GPS, 'R'=GLONASS, 'E'=Galileo, 'B'=BeiDou
  int8_t elevation;     // Elevation angle (0..90 deg)
  int16_t azimuth;      // Azimuth angle (0..359 deg clockwise from north)
  uint8_t snr;          // Signal-to-noise ratio C/N0 (0..99 dB-Hz)
  bool usedInFix;       // Used in current navigation fix (from $xxGSA)
  uint32_t lastSeenMs;  // Timestamp of last update
};

uint8_t gpsPage                  = 0;
GpsSatelliteInfo gpsSats[GPS_MAX_SATS];
uint8_t gpsSatCount              = 0;
uint8_t gpsFixPrns[12]           = {0};
uint8_t gpsFixPrnCount           = 0;
char gpsNmeaLine[104]            = {0};
uint8_t gpsNmeaPos               = 0;

// u-blox UBX binary protocol telemetry (UBX-MON-VER 0x0A 0x04, UBX-MON-SPAN 0x0A 0x31, UBX-MON-RF 0x0A 0x38, UBX-NAV-STATUS 0x01 0x03)
#define UBX_SYNC1                0xB5
#define UBX_SYNC2                0x62
#define UBX_CLASS_NAV            0x01
#define UBX_ID_NAV_STATUS        0x03
#define UBX_CLASS_MON            0x0A
#define UBX_ID_MON_VER           0x04
#define UBX_ID_MON_SPAN          0x31
#define UBX_ID_MON_RF            0x38
#define UBX_RX_MAX_PAYLOAD       560

struct UbxMonVerInfo {
  bool valid;
  char swVersion[31];
  char hwVersion[11];
  char protVer[24];
  char modName[24];
  char extSummary[32];
  uint32_t lastRxMs;
};

struct UbxMonRfInfo {
  bool valid;
  uint8_t version;
  uint8_t nBlocks;
  uint8_t blockId;
  uint8_t jammingState; // 0=Unknown, 1=OK, 2=Warning, 3=Critical
  uint8_t antStatus;    // 0=INIT, 1=DONTKNOW, 2=OK, 3=SHORT, 4=OPEN
  uint8_t antPower;     // 0=OFF, 1=ON, 2=DONTKNOW
  uint16_t noisePerMS;
  uint16_t agcCnt;      // 0..8191
  uint8_t jamInd;       // 0..255
  int8_t ofsI;
  uint8_t magI;
  int8_t ofsQ;
  uint8_t magQ;
  uint32_t lastRxMs;
};

struct UbxNavStatusInfo {
  bool valid;
  uint32_t iTOW;        // GPS time of week of the navigation epoch [ms]
  uint8_t gpsFix;       // 0=NoFix, 1=DR, 2=2D, 3=3D, 4=GNSS+DR, 5=TimeOnly
  uint8_t flags;        // bit0=gpsFixOk, bit1=diffSoln, bit2=wknSet, bit3=towSet
  uint8_t fixStat;      // bit0=diffCorr, bit1=carrSolnValid, bits6..7=mapMatching
  uint8_t flags2;       // bits0..1=psmState, bits3..4=spoofDetState, bits6..7=carrSoln
  uint32_t ttff;        // Time to first fix [ms]
  uint32_t msss;        // Milliseconds since startup / reset [ms]
  uint32_t lastRxMs;
};

enum UbxRxState : uint8_t {
  UBX_RX_SYNC1   = 0,
  UBX_RX_SYNC2   = 1,
  UBX_RX_CLASS   = 2,
  UBX_RX_ID      = 3,
  UBX_RX_LEN_L   = 4,
  UBX_RX_LEN_H   = 5,
  UBX_RX_PAYLOAD = 6,
  UBX_RX_CK_A    = 7,
  UBX_RX_CK_B    = 8
};

UbxMonVerInfo gpsMonVer            = {false, "", "", "", "", "", 0};
UbxMonRfInfo gpsMonRf              = {false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
UbxNavStatusInfo gpsNavStatus      = {false, 0, 0, 0, 0, 0, 0, 0, 0};
UbxRxState ubxRxState              = UBX_RX_SYNC1;
uint8_t ubxRxClass                 = 0;
uint8_t ubxRxId                    = 0;
uint16_t ubxRxLen                  = 0;
uint16_t ubxRxIdx                  = 0;
uint8_t ubxRxCkA                   = 0;
uint8_t ubxRxCkB                   = 0;
uint8_t ubxRxPayload[UBX_RX_MAX_PAYLOAD];
uint32_t lastGpsUbxVerPollMs       = 0;
uint32_t lastGpsUbxRfPollMs        = 0;
uint32_t lastGpsUbxNavStatusPollMs = 0;

void resetGpsUbxState();
void sendUbxPoll(uint8_t msgClass, uint8_t msgId);
void parseUbxMonSpanPayload(const uint8_t* payload, uint16_t len);
void pollGpsUbxSystemInfo(bool force);
void pollGpsUbxNavStatus(bool force);
void updateGPS();

// State variables for Calc screen (5-page scientific calculator + base converter)
bool calcSecondPage        = false;                       // Extended function pages flag
uint8_t calcPage           = 0;                           // Page index: 0 = basic, 1 = functions 1, 2 = functions 2, 3 = inv hyperbolics, 4 = base converter
char calcDisplayStr[48]    = "0";                         // Input/result string (up to 12 digits and complex numbers)
double calcStoredVal       = 0.0;                         // Stored first operand
char calcPendingOp         = 0;                           // Pending binary operation ('+', '-', '*', '/', '^', 'r')
bool calcNewInput          = true;                        // Start new number entry flag
bool calcError             = false;                       // Math error flag
int8_t calcInfSign         = 0;                           // 0 = normal number, +1 = +inf, -1 = -inf
uint8_t calcBaseMode       = 10;                          // Active number base on page 5: 2=BIN, 8=OCT, 10=DEC, 16=HEX
char calcBaseStr[48]       = "0";                         // Number string on page 5 (supports fractional radix point)
double calcBaseExactVal    = 0.0;                         // Exact value preserved across lossless base switches
bool calcBaseError         = false;                       // Overflow or parse error flag on page 5

// State variables for Earth / Satellites screen (3D Earth, Kinosputnik & ISS)
float earthLon             = 0.35f;                       // Earth longitude rotation angle (left-right)
float earthLat             = 0.30f;                       // Earth latitude tilt angle (up-down)
int16_t prevTouchX         = -1;                          // Previous touch X coordinate during drag
int16_t prevTouchY         = -1;                          // Previous touch Y coordinate during drag
bool earthDragging         = false;                       // Active drag flag for smooth FPS
bool earthShowSatellite    = false;                       // Show satellite orbits and markers (S button)

// State variables for Step counter screen (BMA423 accelerometer & hardware pedometer)
uint8_t bma423Addr         = 0;                           // Detected BMA423 I2C address (0x18 or 0x19)
bool bma423Ready           = false;                       // BMA423 initialization success flag
bool bma423HwPedometerReady = false;                      // BMA423 internal ASIC hardware step counter active
#define STEP_SAVE_INTERVAL_MS 600000UL                    // Auto-save step count to Flash every 10 minutes
uint32_t stepCount         = 0;                           // Total step count
uint32_t stepCountBase     = 0;                           // Flash-restored base offset added to BMA423 HW counter
uint32_t bma423HwStepZeroOffset = 0;                      // Zero-offset subtracted from raw 0x1E..0x21 after reset
uint32_t bma423LastHwSteps = 0;                           // Last delta step count read from BMA423 0x1E..0x21
uint32_t lastHwStepSyncMs  = 0;                           // 1 Hz hardware step counter read timer
uint32_t lastSavedStepCount = 0;                          // Last step count persisted to Flash
uint32_t lastStepSaveMs    = 0;                           // Step count auto-save timer (10 minutes)
uint32_t lastStepPollMs    = 0;                           // Accelerometer polling timer (50 Hz)
uint32_t lastStepDetectMs  = 0;                           // Timestamp of last detected step
float stepBaselineMag      = 1.0f;                        // Moving average of gravity magnitude (g)
float stepFilteredMag      = 1.0f;                        // Smoothed acceleration vector magnitude (g)
bool stepPeakActive        = false;                       // Step detector hysteresis flag
bool bma423SleepFifoActive = false;                       // True when BMA423 1024-byte FIFO collects 25 Hz XYZ during Light Sleep
uint32_t sleepStepSampleMs = 0;                           // Monotonic synthetic timestamp (40 ms/frame) for Light Sleep FIFO drain
#if HAS_SENSORLIB_BMA423
SensorBMA423 bma423Sensor;
#endif
void saveStepCountToFlash(bool force);
void configureBma423WakeInterrupt();
uint32_t readBma423HardwareSteps();
void syncBma423HardwareSteps();
void resetBma423HardwareSteps();
void bma423EnterSleepStepMode();
uint16_t drainBma423SleepFifoAndCountSteps();
void bma423ExitSleepStepMode();

// State variables for Inclinometer screen (BMA423 bubble level)
float inclFiltGx           = 0.0f;                        // Smoothed X-axis acceleration (g)
float inclFiltGy           = 0.0f;                        // Smoothed Y-axis acceleration (g)
float inclFiltGz           = 1.0f;                        // Smoothed Z-axis acceleration (g)
float inclAngleX           = 0.0f;                        // Tilt angle along X axis (deg)
float inclAngleY           = 0.0f;                        // Tilt angle along Y axis (deg)
uint32_t lastInclDrawMs    = 0;                           // Smooth refresh timer for Inclinometer screen

// Structures and state variables for Wi-Fi connect (scan, password keyboard, LIFO 64 Flash, auto-connect)
#define WIFI_SCAN_MAX        32
#define WIFI_SAVED_MAX       64
#define WIFI_VISIBLE_ROWS    5
#define WIFI_AUTO_CHECK_MS   60000UL
#define WIFI_CONNECT_TIMEOUT 10000UL

enum WifiConnectView {
  WIFI_VIEW_SCANNING   = 0,
  WIFI_VIEW_LIST       = 1,
  WIFI_VIEW_PASSWORD   = 2,
  WIFI_VIEW_CONNECTING = 3,
  WIFI_VIEW_RESULT     = 4
};

struct WifiScanItem {
  char ssid[33];
  int32_t rssi;
  bool isLocked;
};

struct SavedWifiCred {
  char ssid[33];
  char pass[65];
};

Preferences wifiPrefs;
WifiConnectView wifiView      = WIFI_VIEW_LIST;
WifiScanItem wifiScanList[WIFI_SCAN_MAX];
uint8_t wifiScanCount         = 0;
uint8_t wifiScrollOffset      = 0;
char wifiSelectedSsid[33]     = "";
bool wifiSelectedLocked       = false;
char wifiPasswordBuf[65]      = "";
uint8_t wifiKbPage            = 0;                        // Keyboard page 0..3
bool wifiKbShift              = false;                    // Letter case (false = lowercase, true = uppercase)
bool wifiConnectSuccess       = false;                    // Connection result for OK screen
uint32_t wifiConnectStartMs   = 0;                        // Wi-Fi connection timeout timer
uint32_t lastWifiAutoCheckMs  = 0;                        // Background auto-connect check timer (1 min)
bool wifiBgScanning           = false;                    // Asynchronous background scan flag
SavedWifiCred savedWifiList[WIFI_SAVED_MAX];
uint8_t savedWifiCount        = 0;

// 4 keyboard page layouts for Wi-Fi password entry (lower and upper case)
const char WIFI_KB_P0_LO[12] = {'q','w','e','r','a','s','d','f','z','x','c','v'};
const char WIFI_KB_P0_HI[12] = {'Q','W','E','R','A','S','D','F','Z','X','C','V'};
const char WIFI_KB_P1_LO[11] = {'t','y','u','i','g','h','j','k','b','n','m'};
const char WIFI_KB_P1_HI[11] = {'T','Y','U','I','G','H','J','K','B','N','M'};
const char WIFI_KB_P2_LO[10] = {'o','p','[',']','l',';','\'',',','.','/'};
const char WIFI_KB_P2_HI[10] = {'O','P','{','}','L',':','"','<','>','?'};
const char WIFI_KB_P3_LO[12] = {'1','2','3','4','5','6','7','8','9','0','-','='};
const char WIFI_KB_P3_HI[12] = {'!','@','#','$','%','^','&','*','(',')','_','+'};

// State variables for Wi-Fi list screen (view, connect, and delete saved networks)
enum WifiListView {
  WIFILIST_VIEW_LIST       = 0,
  WIFILIST_VIEW_DIALOG     = 1,
  WIFILIST_VIEW_CONNECTING = 2,
  WIFILIST_VIEW_RESULT     = 3
};

WifiListView wifiListView        = WIFILIST_VIEW_LIST;
uint8_t wifiListScrollOffset     = 0;
int8_t wifiListSelectedIdx       = -1;
bool wifiListConnectSuccess      = false;                 // Connection result from Wi-Fi list
uint32_t wifiListConnectStartMs  = 0;                     // Connection timeout timer from Wi-Fi list
char wifiListConnectSsid[33]     = "";                    // SSID of current connection attempt from Wi-Fi list

// State variables for Wi-Fi analyzer screen (channel occupancy 1..11)
#define WIFI_ANALYZER_CHANNELS     11
#define WIFI_ANALYZER_INTERVAL_MS  2500UL
uint8_t wifiAnalyzerLoad[WIFI_ANALYZER_CHANNELS]    = {0};
uint8_t wifiAnalyzerApCount[WIFI_ANALYZER_CHANNELS] = {0};
bool wifiAnalyzerScanning          = false;
bool wifiAnalyzerHasData           = false;
uint32_t lastWifiAnalyzerScanMs    = 0;

// State variables for Wi-Fi jam detect screen (Deauth/Disassoc frames 0..250/s on channels 1..11)
#define WIFI_JAM_CHANNELS          11
#define WIFI_JAM_MAX_PPS           250
#define WIFI_JAM_DWELL_MS          200UL
portMUX_TYPE wifiJamMux            = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t wifiJamCurrPkts  = 0;
uint16_t wifiJamPps[WIFI_JAM_CHANNELS] = {0};
uint8_t wifiJamCurrChan            = 1;
bool wifiJamActive                 = false;
bool wifiJamWasConnected           = false;
uint32_t wifiJamChanStartMs        = 0;

// Structures and state variables for Wi-Fi info screen (14 parameters of current AP)
#define WIFI_INFO_ROW_COUNT        14
#define WIFI_INFO_VISIBLE_ROWS     5

struct WifiInfoRow {
  char label[20];
  char value[40];
};

struct OuiVendorEntry {
  uint8_t b0;
  uint8_t b1;
  uint8_t b2;
  const char* vendor;
};

const OuiVendorEntry WIFI_OUI_TABLE[] = {
  {0x00, 0x0C, 0x42, "MikroTik"},
  {0x48, 0x8F, 0x5A, "MikroTik"},
  {0xD4, 0xCA, 0x6D, "MikroTik"},
  {0xE4, 0x8D, 0x8C, "MikroTik"},
  {0x04, 0x18, 0xD6, "Ubiquiti"},
  {0x24, 0xA4, 0x3C, "Ubiquiti"},
  {0x74, 0x83, 0xC2, "Ubiquiti"},
  {0xF0, 0x9F, 0xC2, "Ubiquiti"},
  {0x14, 0xCC, 0x20, "TP-Link"},
  {0x50, 0xC7, 0xBF, "TP-Link"},
  {0x98, 0xDA, 0xC4, "TP-Link"},
  {0xC0, 0x25, 0xE9, "TP-Link"},
  {0xE8, 0x94, 0xF6, "TP-Link"},
  {0x04, 0xD9, 0xF5, "ASUS"},
  {0x1C, 0x87, 0x2C, "ASUS"},
  {0x2C, 0xFD, 0xA1, "ASUS"},
  {0x38, 0xD5, 0x47, "ASUS"},
  {0xAC, 0x9E, 0x17, "ASUS"},
  {0x18, 0xD6, 0xC7, "TP-Link"},
  {0x00, 0x1B, 0x11, "D-Link"},
  {0x1C, 0x7E, 0xE5, "D-Link"},
  {0xC8, 0xBE, 0x19, "D-Link"},
  {0x00, 0x14, 0xBF, "Cisco/Linksys"},
  {0x00, 0x23, 0x69, "Cisco/Linksys"},
  {0x20, 0xAA, 0x4B, "Cisco/Linksys"},
  {0x58, 0x6D, 0x8F, "Cisco/Linksys"},
  {0x00, 0x24, 0xB2, "Netgear"},
  {0x20, 0x4E, 0x7F, "Netgear"},
  {0xA4, 0x2B, 0x8C, "Netgear"},
  {0xC0, 0x3F, 0x0E, "Netgear"},
  {0x00, 0x1E, 0x10, "Huawei"},
  {0x28, 0x6E, 0xD4, "Huawei"},
  {0x48, 0x46, 0xFB, "Huawei"},
  {0xAC, 0xE2, 0x15, "Huawei"},
  {0x28, 0x6C, 0x07, "Xiaomi"},
  {0x64, 0x09, 0x80, "Xiaomi"},
  {0x78, 0x11, 0xDC, "Xiaomi"},
  {0xF0, 0xB4, 0x29, "Xiaomi"},
  {0x00, 0x1F, 0xF3, "Apple"},
  {0x28, 0xCF, 0xDA, "Apple"},
  {0x3C, 0x07, 0x54, "Apple"},
  {0xA4, 0x5E, 0x60, "Apple"},
  {0x24, 0x6F, 0x28, "Espressif"},
  {0x30, 0xAE, 0xA4, "Espressif"},
  {0x7C, 0xDF, 0xA1, "Espressif"},
  {0xB4, 0xE6, 0x2D, "Espressif"},
  {0x50, 0xFF, 0x20, "Keenetic"},
  {0xE8, 0x37, 0x7A, "Keenetic"},
  {0x00, 0x19, 0xCB, "ZyXEL"},
  {0xB0, 0xB2, 0xDC, "ZyXEL"},
  {0x00, 0x0B, 0x86, "Aruba"},
  {0x24, 0xDE, 0xC6, "Aruba"},
  {0x00, 0x26, 0x86, "Samsung"},
  {0x94, 0x35, 0x0A, "Samsung"},
  {0xB8, 0x27, 0xEB, "Raspberry Pi"},
  {0xDC, 0xA6, 0x32, "Raspberry Pi"}
};
const uint16_t WIFI_OUI_COUNT = (uint16_t)(sizeof(WIFI_OUI_TABLE) / sizeof(WIFI_OUI_TABLE[0]));

WifiInfoRow wifiInfoRows[WIFI_INFO_ROW_COUNT];
uint8_t wifiInfoScrollOffset       = 0;
bool wifiInfoConnected             = false;
bool wifiInfoInternetOk            = false;

// Structures and state variables for Sound spectrometer screen (PDM mic, FFT + Spectroid waterfall)
#define SND_SPEC_SAMPLE_RATE       16000
#define SND_SPEC_FFT_N             256
#define SND_SPEC_BANDS             112
#define SND_SPEC_WATERFALL_H       55

// Spectroid color palette (Inferno/Magma RGB565, 32 levels from black to white-yellow)
const uint16_t SPEC_COLOR_LUT[32] = {
  0x0000, 0x0003, 0x0807, 0x100B, 0x200F, 0x3012, 0x4014, 0x5015,
  0x6015, 0x7014, 0x8013, 0x9012, 0xA010, 0xB04E, 0xB8CC, 0xC94A,
  0xD1C8, 0xDA66, 0xE305, 0xEBC4, 0xF483, 0xFD43, 0xFDE4, 0xFE86,
  0xFF08, 0xFF6B, 0xFFAE, 0xFFD2, 0xFFE6, 0xFFF2, 0xFFFA, 0xFFFF
};

int16_t sndSpecRawSamples[SND_SPEC_FFT_N];
float sndSpecRe[SND_SPEC_FFT_N];
float sndSpecIm[SND_SPEC_FFT_N];
uint8_t sndSpecLevel[SND_SPEC_BANDS]     = {0};
uint8_t sndSpecPeak[SND_SPEC_BANDS]      = {0};
uint8_t sndSpecWaterfall[SND_SPEC_WATERFALL_H][SND_SPEC_BANDS];
uint8_t sndSpecWfHead                    = 0;
float sndSpecPeakFreqHz                  = 0.0f;
float sndSpecPeakDb                      = -90.0f;
bool sndSpecActive                       = false;
uint32_t lastSndSpecDrawMs               = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t sndSpecRxChan          = NULL;
#endif

// Structures and state variables for Sound generator screen (MAX98357A I2S, 6 waveforms)
#define SND_GEN_SAMPLE_RATE        22050
#define SND_GEN_FREQ_MIN           20
#define SND_GEN_FREQ_MAX           12000
#define SND_GEN_CHUNK_SAMPLES      256

enum SoundWaveType {
  SND_WAVE_SINE     = 0,
  SND_WAVE_SQUARE   = 1,
  SND_WAVE_TRIANGLE = 2,
  SND_WAVE_SAWTOOTH = 3,
  SND_WAVE_WHITE    = 4,
  SND_WAVE_PINK     = 5
};

const char* SND_WAVE_LABELS[6]     = { "Sine", "Square", "Tri", "Saw", "White", "Pink" };
const uint16_t SND_FREQ_STEPS[4]   = { 1, 10, 100, 1000 };

volatile uint16_t sndGenFreqHz     = 440;
volatile uint8_t sndGenVolumePct   = 50;
volatile SoundWaveType sndGenWave  = SND_WAVE_SINE;
uint8_t sndGenFreqStepIdx          = 1;     // Default step: 10 Hz (tapping center cycles 1/10/100/1000)
volatile bool sndGenPlaying        = false;
volatile bool sndGenTaskStopReq    = false;
TaskHandle_t sndGenTaskHandle      = NULL;
#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t sndGenTxChan     = NULL;
#endif

// Structures and state variables for Hosts scan screen (Wi-Fi subnet ARP scanner)
#define HOSTS_SCAN_MAX             32
#define HOSTS_VISIBLE_ROWS         5
#define HOSTS_ARP_BATCH_SIZE       6

enum HostsScanView {
  HOSTS_VIEW_NO_WIFI  = 0,
  HOSTS_VIEW_SCANNING = 1,
  HOSTS_VIEW_LIST     = 2,
  HOSTS_VIEW_DETAIL   = 3
};

struct LanHostEntry {
  uint8_t ip[4];
  uint8_t mac[6];
  char ipStr[16];
  char macStr[18];
  char name[24];
  char vendor[18];
  char role[12];
  char openPorts[24];
  int16_t rttMs;
  bool isGateway;
  bool isSelf;
  bool detailsProbed;
};

LanHostEntry lanHosts[HOSTS_SCAN_MAX];
int16_t lanHostCount               = 0;
int16_t hostsScrollOffset          = 0;
int16_t hostsSelectedIdx           = -1;
HostsScanView hostsView            = HOSTS_VIEW_NO_WIFI;
bool hostsScanRunning              = false;
uint8_t hostsScanNetPrefix[3]      = {0, 0, 0};
uint16_t hostsScanNextHost         = 1;
uint16_t hostsScanBatchStart       = 1;
uint8_t hostsScanBatchCount        = 0;
bool hostsScanWaitingArp           = false;
uint32_t hostsScanBatchSentMs      = 0;
char hostsSubnetLabel[24]          = "";

// Structures and state variables for Bluetooth scan screen (BLE 5.0 active scanner)
#define BT_SCAN_MAX                32
#define BT_VISIBLE_ROWS            5
#define BT_SCAN_DURATION_SEC       3
#define BT_SCAN_TIMEOUT_MS         ((BT_SCAN_DURATION_SEC * 1000UL) + 2500UL)

enum BtScanView {
  BT_VIEW_SCANNING = 0,
  BT_VIEW_LIST     = 1,
  BT_VIEW_DETAIL   = 2
};

struct BtDeviceEntry {
  char name[24];
  char macStr[18];
  uint8_t mac[6];
  int8_t rssi;
  int8_t txPower;
  bool hasTxPower;
  uint8_t addrType;
  uint16_t companyId;
  bool hasCompanyId;
  uint16_t appearance;
  char serviceUuid[28];
  char vendor[18];
  char devType[16];
};

BtDeviceEntry btDevices[BT_SCAN_MAX];
int16_t btDeviceCount              = 0;
int16_t btScrollOffset             = 0;
int16_t btSelectedIdx              = -1;
BtScanView btView                  = BT_VIEW_LIST;
bool bleStackInitialized           = false;
bool btScanPending                 = false;
bool btScanRunning                 = false;
volatile bool btScanDoneFlag       = false;
uint32_t btScanStartMs             = 0;
bool btWifiPausedForBle            = false;
bool btWifiSleepForBle             = false;
volatile bool bleHidKbActive       = false;
volatile bool bleHidMouseActive    = false;
bool bleHidKbStartPending          = false;
bool bleHidMouseStartPending       = false;
bool bleHidPresenterMode           = false;
void stopBleHidKeyboard();
void stopBleHidMouse();
void requestBleHidPresenterStart();

// Key definition for Bluetooth HID Keyboard (declared before functions for Arduino IDE auto-prototypes)
struct BtKbKeyDef {
  const char* label;
  const char* shiftLabel;
  uint8_t hidCode;
  uint8_t flags;
};

// Button definition for single-screen Bluetooth HID Presenter (declared before functions for Arduino IDE)
struct BtPresenterBtn {
  int16_t x;
  int16_t y;
  int16_t w;
  int16_t h;
  const char* label;
  const char* sentLabel;
  uint8_t mods;
  uint8_t hidCode;
  uint8_t style;
};

// Named color entry for Color table (SCREEN_COLOR_TABLE: RGB / CMYK + Hex)
struct ColorTableEntry {
  const char* name;
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

// IEC 60062 color band entry for Resistor table (SCREEN_RESISTOR_TABLE: 4-band / 5-band)
struct ResistorColorEntry {
  const char* name;
  uint8_t r;
  uint8_t g;
  uint8_t b;
  int8_t digit;
  const char* multLabel;
  double multValue;
  const char* tolLabel;
};

// Structures and state variables for Weather screen (WeatherAPI: current, 7-day forecast, astronomy, world capitals)
#define WEATHER_FORECAST_MAX       7
#define WEATHER_CITIES_VISIBLE     5
#define WORLD_CAPITALS_COUNT       53

struct WorldCapitalEntry {
  const char* name;
  const char* country;
  const char* query;
};

// List of sovereign world capitals (strictly national capitals)
const WorldCapitalEntry WORLD_CAPITALS[WORLD_CAPITALS_COUNT] = {
  {"Moscow",       "RU", "Moscow"},
  {"Abu Dhabi",    "AE", "Abu%20Dhabi"},
  {"Amsterdam",    "NL", "Amsterdam"},
  {"Ankara",       "TR", "Ankara"},
  {"Astana",       "KZ", "Astana"},
  {"Athens",       "GR", "Athens"},
  {"Baku",         "AZ", "Baku"},
  {"Bangkok",      "TH", "Bangkok"},
  {"Beijing",      "CN", "Beijing"},
  {"Belgrade",     "RS", "Belgrade"},
  {"Berlin",       "DE", "Berlin"},
  {"Bern",         "CH", "Bern"},
  {"Bogota",       "CO", "Bogota"},
  {"Brasilia",     "BR", "Brasilia"},
  {"Brussels",     "BE", "Brussels"},
  {"Bucharest",    "RO", "Bucharest"},
  {"Budapest",     "HU", "Budapest"},
  {"Buenos Aires", "AR", "Buenos%20Aires"},
  {"Cairo",        "EG", "Cairo"},
  {"Canberra",     "AU", "Canberra"},
  {"Copenhagen",   "DK", "Copenhagen"},
  {"Dublin",       "IE", "Dublin"},
  {"Hanoi",        "VN", "Hanoi"},
  {"Helsinki",     "FI", "Helsinki"},
  {"Jakarta",      "ID", "Jakarta"},
  {"Kuala Lumpur", "MY", "Kuala%20Lumpur"},
  {"Kyiv",         "UA", "Kyiv"},
  {"Lima",         "PE", "Lima"},
  {"Lisbon",       "PT", "Lisbon"},
  {"London",       "GB", "London"},
  {"Madrid",       "ES", "Madrid"},
  {"Mexico City",  "MX", "Mexico%20City"},
  {"Minsk",        "BY", "Minsk"},
  {"Nairobi",      "KE", "Nairobi"},
  {"New Delhi",    "IN", "New%20Delhi"},
  {"Oslo",         "NO", "Oslo"},
  {"Ottawa",       "CA", "Ottawa"},
  {"Paris",        "FR", "Paris"},
  {"Prague",       "CZ", "Prague"},
  {"Reykjavik",    "IS", "Reykjavik"},
  {"Riyadh",       "SA", "Riyadh"},
  {"Rome",         "IT", "Rome"},
  {"Seoul",        "KR", "Seoul"},
  {"Singapore",    "SG", "Singapore"},
  {"Stockholm",    "SE", "Stockholm"},
  {"Tashkent",     "UZ", "Tashkent"},
  {"Tbilisi",      "GE", "Tbilisi"},
  {"Tokyo",        "JP", "Tokyo"},
  {"Vienna",       "AT", "Vienna"},
  {"Warsaw",       "PL", "Warsaw"},
  {"Washington",   "US", "Washington"},
  {"Wellington",   "NZ", "Wellington"},
  {"Yerevan",      "AM", "Yerevan"}
};

enum WeatherView {
  WEATHER_VIEW_CURRENT  = 0,
  WEATHER_VIEW_FORECAST = 1,
  WEATHER_VIEW_CITIES   = 2,
  WEATHER_VIEW_LOADING  = 3,
  WEATHER_VIEW_ERROR    = 4
};

struct WeatherForecastDay {
  char date[12];
  float minTempC;
  float maxTempC;
  uint8_t chanceOfRain;
  uint16_t conditionCode;
  char conditionText[24];
};

struct WeatherCurrentData {
  bool valid;
  char city[24];
  char country[18];
  char sourceLabel[10];
  float tempC;
  float feelsLikeC;
  uint8_t humidity;
  float windKph;
  float pressureMb;
  uint16_t conditionCode;
  bool isDay;
  char conditionText[28];
  char sunrise[12];
  char sunset[12];
  char moonPhase[20];
  uint8_t moonIllum;
  char errorMsg[32];
};

WeatherCurrentData weatherData = {
  false, "Moscow", "Russia", "Manual", 0.0f, 0.0f, 0, 0.0f, 1013.0f,
  1000, true, "No data", "--:--", "--:--", "Unknown", 0, ""
};
WeatherForecastDay weatherForecast[WEATHER_FORECAST_MAX];
uint8_t weatherForecastCount       = 0;
WeatherView weatherView            = WEATHER_VIEW_CURRENT;
bool weatherAutoLocate             = true;
uint8_t weatherCityIdx             = 0;
int16_t weatherCityScroll          = 0;
bool weatherFetchPending           = false;

// PSRAM buffer state for WeatherAPI JSON responses (avoids internal DRAM fragmentation)
#define WEATHER_PSRAM_JSON_MAX     32768U
char* weatherPsramJsonBuf          = nullptr;
size_t weatherPsramJsonCap         = 0;
size_t weatherPsramLastBytes       = 0;
bool weatherUsedPsram              = false;

// Structures and state variables for Sun activity screen (NOAA SWPC: storms, Kp, R/S/G, F10.7 30d, Kyoto Dst)
#define SUN_KP_BARS_MAX            16
#define SUN_FORECAST_DAYS          3
#define SUN_FLUX30_MAX             30
#define SUN_DST_BARS_MAX           24

enum SunActivityView {
  SUN_VIEW_CURRENT  = 0,
  SUN_VIEW_FORECAST = 1,
  SUN_VIEW_LOADING  = 2,
  SUN_VIEW_ERROR    = 3,
  SUN_VIEW_FLUX_DST = 4
};

struct SunForecastDay {
  char date[12];
  uint8_t gScale;
  uint8_t rMinorProb;
  uint8_t sProb;
  float maxKp;
};

struct SunActivityData {
  bool valid;
  float kpCurrent;
  uint8_t rScale;
  uint8_t sScale;
  uint8_t gScale;
  char gText[16];
  float windSpeedKms;
  float imfBt;
  float imfBz;
  float f107Flux;
  char stamp[20];
  char errorMsg[32];
  float kpBars[SUN_KP_BARS_MAX];
  uint8_t kpObsCount;
  uint8_t kpBarCount;
  SunForecastDay days[SUN_FORECAST_DAYS];
  float flux30d[SUN_FLUX30_MAX];
  uint8_t flux30dCount;
  float flux30dLatest;
  float flux30dMin;
  float flux30dMax;
  float flux30dAvg;
  int16_t dstBars[SUN_DST_BARS_MAX];
  uint8_t dstCount;
  int16_t dstCurrent;
  int16_t dstMin24h;
  char dstStamp[20];
};

SunActivityData sunData = {
  false, 0.0f, 0, 0, 0, "Quiet", 0.0f, 0.0f, 0.0f, 0.0f, "--", "",
  {0}, 0, 0,
  {{"--", 0, 0, 0, 0.0f}, {"--", 0, 0, 0, 0.0f}, {"--", 0, 0, 0, 0.0f}},
  {0}, 0, 0.0f, 0.0f, 0.0f, 0.0f,
  {0}, 0, 0, 0, "--"
};
SunActivityView sunView            = SUN_VIEW_CURRENT;
bool sunFetchPending               = false;

// PSRAM buffer state for NOAA SWPC Sun activity JSON responses (avoids internal DRAM overflow)
#define SUN_PSRAM_JSON_MAX         65536U
char* sunPsramJsonBuf              = nullptr;
size_t sunPsramJsonCap             = 0;
size_t sunPsramLastBytes           = 0;
bool sunUsedPsram                  = false;

// Structures and state variables for System info screen (23 base rows + 6 GPS UBX rows when GPS is enabled)
#define SYS_INFO_BASE_ROWS         23
#define SYS_INFO_GPS_UBX_ROWS      6
#define SYS_INFO_ROW_COUNT         29
#define SYS_INFO_VISIBLE_ROWS      5

struct SystemInfoRow {
  char label[22];
  char value[36];
  uint16_t color;
};

struct Axp2101PowerInfo {
  uint8_t batPercent;
  uint16_t batVoltageMv;
  uint16_t vbusVoltageMv;
  uint16_t vsysVoltageMv;
  float dieTempC;
  bool batPresent;
  bool vbusGood;
  uint8_t chgDirection;   // 0=Standby, 1=Charging, 2=Discharging
  uint8_t chgState;       // 0=Tri, 1=Pre, 2=CC, 3=CV, 4=Done, 5=Off
  uint8_t dcdcMask;
  uint8_t ldoMask0;
  uint8_t ldoMask1;
  uint8_t reg15Vindpm;    // Reg 0x15: Input voltage limit control (VINDPM)
  uint8_t reg16IinLim;    // Reg 0x16: Input current limit control (IINLIM)
  uint8_t reg62IccChg;    // Reg 0x62: Charge current limit (ICC_CHG_SET)
};

SystemInfoRow sysInfoRows[SYS_INFO_ROW_COUNT];
uint8_t sysInfoScrollOffset        = 0;
uint8_t sysInfoActiveRows          = SYS_INFO_BASE_ROWS;

// Forward declarations for audio and Turn 38 screens (Note chart, PCB trace width, Wi-Fi SDR)
void startCwToneAudio(float freqHz, float gain);
void stopCwToneAudio();
void stopNoteChartTone();
void startWifiSdr();
void stopWifiSdr();
void updateWifiSdr();
volatile bool wifiSdrActive        = false;
void startWifiCsi();
void stopWifiCsi();
void updateWifiCsi();
void wifiCsiStartBaselineCalibration();
void wifiCsiToggleMode();
volatile bool wifiCsiActive        = false;

// Structures and state variables for Alarm (2 alarms), Stopwatch, and Timer screens
#define ALARM_COUNT                2
#define ALARM_SNOOZE_OPT_COUNT     5
const uint8_t ALARM_SNOOZE_OPTIONS[ALARM_SNOOZE_OPT_COUNT] = {5, 10, 15, 20, 30};

enum AlertRingtone : uint8_t {
  RINGTONE_BEEP = 0,
  RINGTONE_BELL = 1
};

enum ActiveAlertType : uint8_t {
  ALERT_NONE  = 0,
  ALERT_ALARM = 1,
  ALERT_TIMER = 2
};

struct AlarmEntry {
  uint8_t hour;
  uint8_t minute;
  bool enabled;
  AlertRingtone ringtone;
  uint8_t snoozeMin;
  bool snoozePending;
  uint32_t snoozeTargetMs;
  int32_t lastTriggeredMin;
};

AlarmEntry alarms[ALARM_COUNT] = {
  {7,  0, false, RINGTONE_BEEP, 5,  false, 0, -1},
  {8, 30, false, RINGTONE_BELL, 10, false, 0, -1}
};
uint8_t selectedAlarmIdx           = 0;    // 0 = Alarm 1, 1 = Alarm 2
uint8_t alarmEditField             = 0;    // 0 = HH, 1 = MM

// Stopwatch state
bool swRunning                     = false;
uint32_t swStartMs                 = 0;
uint32_t swAccumulatedMs           = 0;
uint32_t lastSwDrawMs              = 0;

// Countdown Timer state
uint8_t timerSetH                  = 0;
uint8_t timerSetM                  = 1;
uint8_t timerSetS                  = 0;
uint8_t timerEditField             = 1;    // 0 = HH, 1 = MM, 2 = SS
AlertRingtone timerRingtone        = RINGTONE_BEEP;
bool timerRunning                  = false;
bool timerPaused                   = false;
uint32_t timerRemainingMs          = 60000UL;
uint32_t timerEndMs                = 0;
uint32_t lastTimerDrawMs           = 0;

// Active alarm/timer alert dialog and I2S ringtone task
ActiveAlertType activeAlertType    = ALERT_NONE;
uint8_t activeAlertAlarmIdx        = 0;
AlertRingtone activeAlertRingtone  = RINGTONE_BEEP;
uint32_t alertStartedMs            = 0;
uint32_t lastAlertAnimMs           = 0;
uint32_t lastAlertVibMs            = 0;
TaskHandle_t alertAudioTaskHandle  = NULL;
volatile bool alertAudioStopReq    = false;
volatile bool alertAudioPlaying    = false;
#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t alertTxChan      = NULL;
#endif

// Prototypes for alarm/timer ringtone audio control
void startAlertRingtone(AlertRingtone tone);
void stopAlertRingtone();
void wakeDisplayForAlert(AlertRingtone tone);

// State structures and variables for Flashlight, SOS signal, and Morse code screens
#define FLASHLIGHT_COLOR_COUNT 8
struct FlashlightColorItem {
  const char* name;
  uint16_t rgb565;
  bool darkText;
};
const FlashlightColorItem FLASHLIGHT_COLORS[FLASHLIGHT_COLOR_COUNT] = {
  {"White",  0xFFFF, true},
  {"Red",    0xF800, false},
  {"Green",  0x07E0, true},
  {"Blue",   0x001F, false},
  {"Yellow", 0xFFE0, true},
  {"Orange", 0xFC00, true},
  {"Pink",   0xF9B6, false},
  {"Cyan",   0x07FF, true}
};
bool flashlightOn                 = false;
uint8_t flashlightColorIdx        = 0;     // 0=White .. 7=Cyan
uint8_t flashlightBrightness      = 100;   // 5..100%
bool flashlightSliderDragging     = false;

// Shared CW tone I2S task for SOS signal (max volume 2400 Hz) and Morse code (800 Hz)
volatile bool cwAudioPlaying      = false;
volatile bool cwAudioStopReq      = false;
volatile bool cwToneGateOn        = false;
volatile float cwToneFreqHz       = 800.0f;
volatile float cwToneGain         = 1.0f;
TaskHandle_t cwAudioTaskHandle    = NULL;
#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t cwTxChan        = NULL;
#endif

// SOS signal state (ITU ... --- ... continuous timeline: max volume, max brightness flash, motor buzz)
#define SOS_UNIT_MS               160UL
#define SOS_STEP_COUNT            18
const uint8_t SOS_STEP_ACTIVE[SOS_STEP_COUNT] = {
  1,0,1,0,1,0,  1,0,1,0,1,0,  1,0,1,0,1,0
};
const uint8_t SOS_STEP_UNITS[SOS_STEP_COUNT] = {
  1,1,1,1,1,3,  3,1,3,1,3,3,  1,1,1,1,1,7
};
const int8_t SOS_STEP_SYM[SOS_STEP_COUNT] = {
  0,-1,1,-1,2,-1,  3,-1,4,-1,5,-1,  6,-1,7,-1,8,-1
};
bool sosActive                    = false;
uint8_t sosStepIdx                = 0;
uint32_t sosStepStartMs           = 0;
bool sosFlashOn                   = false;

// Morse code table state (26 EN + 33 RU + 10 Digits + 18 Punctuation = 87 rows)
#define MORSE_VISIBLE_ROWS        7
#define MORSE_EN_COUNT            26
#define MORSE_RU_COUNT            33
#define MORSE_NUM_COUNT           10
#define MORSE_SYM_COUNT           18
#define MORSE_NUM_OFFSET          (MORSE_EN_COUNT + MORSE_RU_COUNT)
#define MORSE_SYM_OFFSET          (MORSE_NUM_OFFSET + MORSE_NUM_COUNT)
#define MORSE_TOTAL_COUNT         87
#define MORSE_UNIT_MS             110UL
struct MorseCodeEntry {
  uint8_t cp1251;
  uint8_t isRu;  // 0 = EN, 1 = RU (CP1251), 2 = Digits (0-9), 3 = Punctuation (SYM)
  const char* code;
};
const MorseCodeEntry MORSE_TABLE[MORSE_TOTAL_COUNT] = {
  // English alphabet (A-Z, 26 entries)
  {0x41, 0, ".-"},    {0x42, 0, "-..."},  {0x43, 0, "-.-."},  {0x44, 0, "-.."},
  {0x45, 0, "."},     {0x46, 0, "..-."},  {0x47, 0, "--."},   {0x48, 0, "...."},
  {0x49, 0, ".."},    {0x4A, 0, ".---"},  {0x4B, 0, "-.-"},   {0x4C, 0, ".-.."},
  {0x4D, 0, "--"},    {0x4E, 0, "-."},    {0x4F, 0, "---"},   {0x50, 0, ".--."},
  {0x51, 0, "--.-"},  {0x52, 0, ".-."},   {0x53, 0, "..."},   {0x54, 0, "-"},
  {0x55, 0, "..-"},   {0x56, 0, "...-"},  {0x57, 0, ".--"},   {0x58, 0, "-..-"},
  {0x59, 0, "-.--"},  {0x5A, 0, "--.."},
  // Russian alphabet (CP1251 0xC0..0xDF + 0xA8 Yo, 33 entries, ITU/GOST telegraph codes)
  {0xC0, 1, ".-"},    {0xC1, 1, "-..."},  {0xC2, 1, ".--"},   {0xC3, 1, "--."},
  {0xC4, 1, "-.."},   {0xC5, 1, "."},     {0xA8, 1, "."},     {0xC6, 1, "...-"},
  {0xC7, 1, "--.."},  {0xC8, 1, ".."},    {0xC9, 1, ".---"},  {0xCA, 1, "-.-"},
  {0xCB, 1, ".-.."},  {0xCC, 1, "--"},    {0xCD, 1, "-."},    {0xCE, 1, "---"},
  {0xCF, 1, ".--."},  {0xD0, 1, ".-."},   {0xD1, 1, "..."},   {0xD2, 1, "-"},
  {0xD3, 1, "..-"},   {0xD4, 1, "..-."},  {0xD5, 1, "...."},  {0xD6, 1, "-.-."},
  {0xD7, 1, "---."},  {0xD8, 1, "----"},  {0xD9, 1, "--.-"},  {0xDA, 1, "--.--"},
  {0xDB, 1, "-.--"},  {0xDC, 1, "-..-"},  {0xDD, 1, "..-.."}, {0xDE, 1, "..--"},
  {0xDF, 1, ".-.-"},
  // Digits (0-9, 10 entries, standard ITU-R M.1677)
  {0x30, 2, "-----"}, {0x31, 2, ".----"}, {0x32, 2, "..---"}, {0x33, 2, "...--"},
  {0x34, 2, "....-"}, {0x35, 2, "....."}, {0x36, 2, "-...."}, {0x37, 2, "--..."},
  {0x38, 2, "---.."}, {0x39, 2, "----."},
  // Punctuation marks (18 entries, standard ITU/international telegraph symbols)
  {0x2E, 3, ".-.-.-"}, {0x2C, 3, "--..--"}, {0x3F, 3, "..--.."}, {0x21, 3, "-.-.--"},
  {0x3A, 3, "---..."}, {0x3B, 3, "-.-.-."}, {0x2D, 3, "-....-"}, {0x2F, 3, "-..-."},
  {0x28, 3, "-.--."},  {0x29, 3, "-.--.-"}, {0x22, 3, ".-..-."}, {0x27, 3, ".----."},
  {0x3D, 3, "-...-"},  {0x2B, 3, ".-.-."},  {0x40, 3, ".--.-."}, {0x26, 3, ".-..."},
  {0x5F, 3, "..--.-"}, {0x24, 3, "...-..-"}
};
uint8_t morseScrollOffset         = 0;
int8_t morsePlayingIdx            = -1;
uint8_t morsePlayElemIdx          = 0;
bool morsePlayToneOn              = false;
uint32_t morsePlayNextMs          = 0;

void startCwToneAudio(float freqHz, float gain);
void stopCwToneAudio();
void setMotorVibrate(bool on);
void startSosSignal();
void stopSosSignal();
void updateSosSignal();
void startMorsePlayback(uint8_t idx);
void stopMorsePlayback();
void updateMorsePlayback();
volatile bool dtmfTablePlaying = false;
void stopDtmfTablePlayback();
void updateDtmfTablePlayback();
void startDtmfDecoder();
void stopDtmfDecoder();
void updateDtmfDecoder();
void startMorseDecoder();
void stopMorseDecoder();
void updateMorseDecoder();

// State structures and variables for Settings screen (persisted to Flash via Preferences)
#define DISPLAY_TIME_OPT_COUNT   8
#define CHARGE_CURRENT_OPT_COUNT 4
#define LORA_FREQ_OPT_COUNT      4
#define CPU_FREQ_OPT_COUNT       3
#define LORA_FREQ_DEFAULT_MHZ    868
#define CPU_FREQ_DEFAULT_MHZ     80
#define SETTINGS_ITEM_COUNT      17
#define SETTINGS_VISIBLE_ROWS    4
#define SOUND_VOL_DEFAULT_PCT    70
#define TOUCH_SENS_MIN_VAL       30
#define TOUCH_SENS_MAX_VAL       80
#define TOUCH_SENS_DEFAULT_VAL   50
#define TOUCH_SENS_MIN_PCT       TOUCH_SENS_MIN_VAL
#define TOUCH_SENS_MAX_PCT       TOUCH_SENS_MAX_VAL
const uint16_t DISPLAY_TIME_OPTIONS[DISPLAY_TIME_OPT_COUNT] = {0, 10, 20, 30, 45, 60, 90, 180};
const uint16_t CHARGE_CURRENT_OPTIONS[CHARGE_CURRENT_OPT_COUNT] = {100, 200, 300, 400};
const uint16_t LORA_FREQ_OPTIONS[LORA_FREQ_OPT_COUNT] = {433, 868, 915, 920};
const uint16_t CPU_FREQ_OPTIONS[CPU_FREQ_OPT_COUNT] = {80, 160, 240};

enum UiLanguage {
  UI_LANG_EN = 0,
  UI_LANG_RU = 1,
  UI_LANG_ZH = 2,
  UI_LANG_AR = 3,
  UI_LANG_FA = 4,
  UI_LANG_HE = 5,
  UI_LANG_FR = 6,
  UI_LANG_DE = 7,
  UI_LANG_IT = 8,
  UI_LANG_ES = 9,
  UI_LANG_PL = 10
};
#define UI_LANG_COUNT        11
#define UI_LANG_VISIBLE_ROWS 5

enum UiStyle {
  UI_STYLE_COLOR     = 0,
  UI_STYLE_RED       = 1,
  UI_STYLE_GREEN     = 2,
  UI_STYLE_BLUE      = 3,
  UI_STYLE_WHITE     = 4,
  UI_STYLE_YELLOW    = 5,
  UI_STYLE_PINK      = 6,
  UI_STYLE_CYAN      = 7,
  UI_STYLE_ORANGE    = 8,
  UI_STYLE_WHITE_INV = 9,
  UI_STYLE_MATRIX    = 10,
  UI_STYLE_METRO     = 11,
  UI_STYLE_GTA_MIAMI = 12,
  UI_STYLE_FALLOUT   = 13,
  UI_STYLE_UMBRELLA  = 14,
  UI_STYLE_NEW_YEAR  = 15
};
#define UI_STYLE_COUNT        16
#define UI_STYLE_VISIBLE_ROWS 5

enum MenuDesign {
  MENU_DESIGN_ICONS  = 0,
  MENU_DESIGN_PIPBOY = 1
};

enum SettingsView {
  SETTINGS_VIEW_LIST           = 0,
  SETTINGS_VIEW_WIFI_AUTO      = 1,
  SETTINGS_VIEW_BRIGHTNESS     = 2,
  SETTINGS_VIEW_LIGHT_TIME     = 3,
  SETTINGS_VIEW_TOUCH_VIB      = 4,
  SETTINGS_VIEW_TOUCH_SENS     = 5,
  SETTINGS_VIEW_CHARGE_CURR    = 6,
  SETTINGS_VIEW_POWER          = 7,
  SETTINGS_VIEW_WAKE_CONDITION = 8,
  SETTINGS_VIEW_LANGUAGE       = 9,
  SETTINGS_VIEW_STYLE          = 10,
  SETTINGS_VIEW_LORA_FREQ      = 11,
  SETTINGS_VIEW_CPU_FREQ       = 12,
  SETTINGS_VIEW_CLOCK          = 13,
  SETTINGS_VIEW_START_APP      = 14,
  SETTINGS_VIEW_SOUND          = 15,
  SETTINGS_VIEW_TOUCH_SWIPE    = 16,
  SETTINGS_VIEW_MENU_DESIGN    = 17
};

Preferences settingsPrefs;
SettingsView settingsView         = SETTINGS_VIEW_LIST;
uint8_t settingsScrollOffset      = 0;                    // Vertical scroll offset for Settings list
bool settingWifiEnabled           = true;                 // Global Wi-Fi radio power enable
bool settingWifiAutoConnect       = true;                 // Allow automatic Wi-Fi reconnection
uint8_t settingDisplayBrightness  = 94;                   // Backlight brightness (5..100%)
uint16_t settingDisplayLightSec   = 60;                   // Backlight auto-off timeout (0 = never off, default 60 s)
bool settingTouchVibration        = true;                 // Enable haptic feedback on screen touch
uint8_t settingTouchSensitivity   = TOUCH_SENS_DEFAULT_VAL; // FT6236/FT6336U reg 0x80 sensitivity (30..80, default 50)
uint8_t settingWakeTapCount       = 2;                    // Screen wake gesture: 2 = double tap, 3 = triple tap
uint16_t settingChargeCurrentMa   = 200;                  // AXP2101 battery charge current (100/200/300/400 mA)
bool settingPowerGps              = true;                 // AXP2101 BLDO1 GPS power rail enable
bool settingPowerLora             = true;                 // AXP2101 ALDO4 LoRa power rail enable
bool settingWakeOnTouch           = true;                 // Light Sleep wake on screen touch (TOUCH_INT_PIN / IO16)
bool settingWakeOnBma423          = true;                 // Light Sleep wake on BMA423 interrupt (IO14)
bool settingWakeOnButton          = true;                 // Light Sleep wake on button press (IO0)
uint8_t settingUiLang             = UI_LANG_EN;           // Interface language (0..10: EN,RU,ZH,AR,FA,HE,FR,DE,IT,ES,PL)
uint8_t settingUiStyle            = UI_STYLE_COLOR;       // Interface color style (0..9)
uint16_t settingLoraFreqMhz       = LORA_FREQ_DEFAULT_MHZ;// LoRa SX1262 band frequency (433/868/915/920 MHz, default 868)
uint16_t settingCpuFreqMhz        = CPU_FREQ_DEFAULT_MHZ; // ESP32-S3 CPU clock frequency (80/160/240 MHz, default 80)
uint8_t settingClockFace          = 0;                    // Active Clock watch face (0..6: 7-seg,Analog,Matrix,Metro,GTA,Fallout,Umbrella; NVS)
uint8_t settingStartApp           = SCREEN_MAIN_MENU;     // Startup application launched on boot (default: Main menu; saved to NVS)
bool settingSoundEnabled          = true;                 // Master sound effects enable (saved to NVS)
uint8_t settingSoundVolume        = SOUND_VOL_DEFAULT_PCT;// Master sound volume 0..100% (saved to NVS)
bool settingTouchSwipe            = false;                // Main menu horizontal swipe left/right navigation (saved to NVS)
uint8_t settingMenuDesign         = MENU_DESIGN_ICONS;    // Main menu design: 0 = Icons, 1 = Pip-Boy (Fallout) (saved to NVS)
uint8_t pipBoyMenuScroll          = 0;                    // Vertical list scroll offset in Pip-Boy main menu (0..4)
bool editWifiEnabled              = true;                 // Temporary Wi-Fi power toggle before OK/Cancel
bool editWifiAutoConnect          = true;                 // Temporary toggle state before OK/Cancel
uint8_t editDisplayBrightness     = 94;                   // Temporary brightness before OK/Cancel (5..100%)
uint8_t editDisplayTimeIdx        = 5;                    // Timeout index in DISPLAY_TIME_OPTIONS (5 -> 60 s)
bool editTouchVibration           = true;                 // Temporary haptic toggle before OK/Cancel
uint8_t editTouchSensitivity      = TOUCH_SENS_DEFAULT_VAL; // Temporary reg 0x80 sensitivity before OK/Cancel
uint8_t editWakeTapCount          = 2;                    // Temporary wake gesture (2 or 3 taps) before OK/Cancel
uint16_t editChargeCurrentMa      = 200;                  // Temporary charge current before OK/Cancel
bool editPowerGps                 = true;                 // Temporary GPS BLDO1 toggle before OK/Cancel
bool editPowerLora                = true;                 // Temporary LoRa ALDO4 toggle before OK/Cancel
bool editWakeOnTouch              = true;                 // Temporary wake-on-touch toggle before OK/Cancel
bool editWakeOnBma423             = true;                 // Temporary wake-on-BMA423 toggle before OK/Cancel
bool editWakeOnButton             = true;                 // Temporary wake-on-button toggle before OK/Cancel
uint8_t editUiLang                = UI_LANG_EN;           // Temporary interface language before OK/Cancel
uint8_t editUiLangScroll          = 0;                    // Scroll offset (0..6) for 11-item Interface language list
uint8_t editUiStyle               = UI_STYLE_COLOR;       // Temporary interface style before OK/Cancel
uint8_t editUiStyleScroll         = 0;                    // Scroll offset (0..5) for 10-item Interface style list
uint16_t editLoraFreqMhz          = LORA_FREQ_DEFAULT_MHZ;// Temporary LoRa frequency before OK/Cancel
uint16_t editCpuFreqMhz           = CPU_FREQ_DEFAULT_MHZ; // Temporary CPU frequency before OK/Cancel
uint8_t editStartAppIdx           = 0;                    // Temporary startup app index before OK/Cancel
uint8_t editStartAppScroll        = 0;                    // Scroll offset for Start application list
bool editSoundEnabled             = true;                 // Temporary sound ON/OFF toggle before OK/Cancel
uint8_t editSoundVolume           = SOUND_VOL_DEFAULT_PCT;// Temporary sound volume (0..100%) before OK/Cancel
bool editTouchSwipe               = false;                // Temporary touch swipe toggle before OK/Cancel
uint8_t editMenuDesign            = MENU_DESIGN_ICONS;    // Temporary menu design mode before OK/Cancel
bool mainMenuSwipeTracking        = false;                // True while tracking a possible horizontal swipe on Main Menu
int16_t mainMenuSwipeStartX       = -1;                   // Swipe start X on Main Menu
int16_t mainMenuSwipeStartY       = -1;                   // Swipe start Y on Main Menu
int16_t mainMenuSwipeLastX        = -1;                   // Swipe last X on Main Menu
int16_t mainMenuSwipeLastY        = -1;                   // Swipe last Y on Main Menu
int16_t mainMenuSwipeOffsetX      = 0;                    // Current horizontal slide offset (-239..+239) during drag/anim
bool mainMenuSwipeDragging        = false;                // True once drag exceeds deadzone and slides pages live
bool mainMenuSwipeAnimActive      = false;                // True while smooth ease-out page swipe animation is running
uint8_t mainMenuSwipeAnimFromPage = 0;                    // Outgoing page during smooth swipe animation
uint8_t mainMenuSwipeAnimToPage   = 0;                    // Target page committed when smooth swipe animation ends
int16_t mainMenuSwipeAnimStartOff = 0;                    // Initial offsetX of smooth swipe animation
int16_t mainMenuSwipeAnimTargetOff = 0;                   // Target offsetX (-240, 0, or +240) of smooth swipe animation
uint32_t mainMenuSwipeAnimStartMs = 0;                    // Timestamp when smooth swipe animation began
uint32_t mainMenuSwipeLastDrawMs  = 0;                    // Throttle live drag/anim redraws (~60 FPS)
#define MAIN_MENU_SWIPE_MIN_DX        34                  // Minimum horizontal travel (px) to flip Main Menu page
#define MAIN_MENU_SWIPE_DRAG_DEADZONE 6                   // Horizontal movement (px) before live page slide begins
#define MAIN_MENU_SWIPE_ANIM_MS       220UL               // Smooth cubic ease-out swipe transition duration (ms)
uint8_t uiStyleLutHi[256];                                // Precomputed big-endian RGB565 high byte LUT for monochrome/theme styles
uint8_t uiStyleLutLo[256];                                // Precomputed big-endian RGB565 low byte LUT for monochrome/theme styles
bool settingsSliderDragging       = false;                // Brightness slider drag flag
bool touchSensSliderDragging      = false;                // Touch sensitivity slider drag flag
bool soundVolSliderDragging       = false;                // Sound volume slider drag flag
bool touchVibActive               = false;                // Active haptic pulse flag
uint32_t touchVibEndMs            = 0;                    // End timestamp of short haptic pulse
bool displaySleeping              = false;                // True while ST7789V display controller is in sleep mode
bool touchInMonitorMode           = false;                // True while FT6336U is in low-power Monitor/Hibernate mode
bool gpsUartActive                = false;                // True while GPSSerial UART is initialized
bool speakerAmpPowered            = false;                // True while AXP2101 DLDO1 (MAX98357A) rail is enabled
#define TOUCH_VIB_DURATION_MS     35UL                    // Touch vibration pulse duration (ms)
void initTouchScreen();
void setTouchActiveMode();
void drawCp1251Glyph5x7(uint8_t code, int16_t x, int16_t y, uint16_t color, uint8_t scale);
const char* selectUiStr(const char* en, const char* ru, const char* zh, const char* ar);
void drawUiText(const char* text, int16_t x, int16_t y, uint16_t fg, uint16_t bg,
                uint8_t scale, uint8_t align, uint8_t valign);
void buildUiStyleLut(uint8_t style);
void applyUiStyleFilterToCanvas();
void setTouchMonitorMode();
void setTouchHibernateMode();
void putDisplayToSleep();
void wakeDisplayFromSleep();
void enterDisplayOffLightSleep();
void applyAxp2101PowerSettings();
void applyAxp2101LightSleepRails();
void setSpeakerAmpPower(bool enable);
void updateSpeakerAmpPower();
enum GameSfxId : uint8_t {
  SFX_NONE           = 0,
  SFX_PAC_DOT        = 1,
  SFX_PAC_POWER      = 2,
  SFX_PAC_GHOST      = 3,
  SFX_PAC_DEATH      = 4,
  SFX_PAC_WIN        = 5,
  SFX_ARK_PADDLE     = 6,
  SFX_ARK_WALL       = 7,
  SFX_ARK_BRICK      = 8,
  SFX_ARK_POWERUP    = 9,
  SFX_ARK_LIFE_LOST  = 10,
  SFX_ARK_WIN        = 11,
  SFX_FLP_FLAP       = 12,
  SFX_FLP_SCORE      = 13,
  SFX_FLP_HIT        = 14,
  SFX_INV_SHOOT      = 15,
  SFX_INV_HIT        = 16,
  SFX_INV_UFO        = 17,
  SFX_INV_MARCH      = 18,
  SFX_INV_PLAYER_HIT = 19,
  SFX_INV_WIN        = 20,
  SFX_TET_MOVE       = 21,
  SFX_TET_ROTATE     = 22,
  SFX_TET_DROP       = 23,
  SFX_TET_LINE       = 24,
  SFX_TET_TETRIS     = 25,
  SFX_TET_GAMEOVER   = 26,
  SFX_CHESS_SELECT   = 27,
  SFX_CHESS_MOVE     = 28,
  SFX_CHESS_CAPTURE  = 29,
  SFX_CHESS_CHECK    = 30,
  SFX_CHESS_CASTLE   = 31,
  SFX_CHESS_PROMO    = 32,
  SFX_CHESS_WIN      = 33,
  SFX_CHESS_LOSE     = 34,
  SFX_CHK_MOVE       = 35,
  SFX_CHK_CAPTURE    = 36,
  SFX_CHK_KING       = 37,
  SFX_CHK_WIN        = 38,
  SFX_CHK_LOSE       = 39,
  SFX_WST_STEP       = 40,
  SFX_WST_ATTACK     = 41,
  SFX_WST_HIT        = 42,
  SFX_WST_LOOT       = 43,
  SFX_WST_LEVELUP    = 44,
  SFX_WST_GAMEOVER   = 45,
  SFX_ATC_FIRE       = 46,
  SFX_ATC_EXPLODE    = 47,
  SFX_ATC_CITY_HIT   = 48,
  SFX_ATC_WAVE       = 49,
  SFX_ATC_GAMEOVER   = 50,
  SFX_ZET_SHOOT      = 51,
  SFX_ZET_HIT        = 52,
  SFX_ZET_UFO        = 53,
  SFX_ZET_PLAYER_HIT = 54,
  SFX_ZET_WAVE       = 55,
  SFX_ZET_GAMEOVER   = 56,
  SFX_GRG_STEP       = 57,
  SFX_GRG_ATTACK     = 58,
  SFX_GRG_HIT        = 59,
  SFX_GRG_LOOT       = 60,
  SFX_GRG_LEVELUP    = 61,
  SFX_GRG_GAMEOVER   = 62,
  SFX_AUT_SHOOT      = 63,
  SFX_AUT_HIT        = 64,
  SFX_AUT_RESCUE     = 65,
  SFX_AUT_PLAYER_HIT = 66,
  SFX_AUT_WAVE       = 67,
  SFX_AUT_GAMEOVER   = 68,
  SFX_NUK_POUR       = 69,
  SFX_NUK_SERVE      = 70,
  SFX_NUK_CATCH      = 71,
  SFX_NUK_TIP        = 72,
  SFX_NUK_MISS       = 73,
  SFX_NUK_WAVE       = 74,
  SFX_NUK_GAMEOVER   = 75,
  SFX_COUNT          = 76
};
volatile bool gameSfxPlaying = false;
void playGameSfx(GameSfxId id);
void stopGameSfx();
void resetGpsUbxState();
void applyGpsUartState();
void syncBma423HardwareSteps();
void resetBma423HardwareSteps();
void updateStepCounter();
void initIrLedc(uint8_t freqKhz);
void syncCalendarToRtcToday();
void applyWifiPowerState();
void reinitDRV2605LAfterSleep();
void stopWifiJamDetect();
void stopHostsScan();

// Tetris game state (10x20 standard well, 7 tetrominoes, score/lines/level, pause, game over)
#define TETRIS_COLS 10
#define TETRIS_ROWS 20
const uint16_t TETRIS_SHAPES[7][4] = {
  {0x0F00, 0x2222, 0x00F0, 0x4444}, // I
  {0x6600, 0x6600, 0x6600, 0x6600}, // O
  {0x4E00, 0x4640, 0x0E40, 0x4C40}, // T
  {0x6C00, 0x4620, 0x06C0, 0x8C40}, // S
  {0xC600, 0x2640, 0x0C60, 0x4C80}, // Z
  {0x8E00, 0x6440, 0x0E20, 0x44C0}, // J
  {0x2E00, 0x4460, 0x0E80, 0xC440}  // L
};
const uint16_t TETRIS_COLORS[7] = {
  0x07FF, // I: Cyan
  0xFFE0, // O: Yellow
  0xF81F, // T: Magenta
  0x07E0, // S: Green
  0xF800, // Z: Red
  0x001F, // J: Blue
  0xFD20  // L: Orange
};
uint8_t tetrisBoard[TETRIS_ROWS][TETRIS_COLS];
uint8_t tetrisCurType  = 0;
uint8_t tetrisCurRot   = 0;
int8_t  tetrisCurX     = 3;
int8_t  tetrisCurY     = 0;
uint8_t tetrisNextType = 1;
uint32_t tetrisScore   = 0;
uint16_t tetrisLines   = 0;
uint8_t  tetrisLevel   = 1;
bool tetrisPaused      = false;
bool tetrisGameOver    = false;
uint32_t lastTetrisDropMs = 0;
void tetrisResetGame();
void updateTetrisGame();

// Paint program state (120x86 4-bit indexed canvas rendered 2x2 to 240x172 at y=28..199, saved in Flash)
#define PAINT_CANVAS_Y     28
#define PAINT_CANVAS_H     172
#define PAINT_BUF_W        120
#define PAINT_BUF_H        86
#define PAINT_BUF_PIXELS   (PAINT_BUF_W * PAINT_BUF_H)
#define PAINT_BUF_BYTES    (PAINT_BUF_PIXELS / 2)
#define PAINT_CHUNK_BYTES  (PAINT_BUF_BYTES / 2)
#define PAINT_COLOR_COUNT  10
#define PAINT_BG_COUNT     6
#define PAINT_SIZE_COUNT   4
#define PAINT_BRUSH_COUNT  4

const uint16_t PAINT_COLORS[PAINT_COLOR_COUNT] = {
  0xFFFF, // 1: White
  0xF800, // 2: Red
  0xFD20, // 3: Orange
  0xFFE0, // 4: Yellow
  0x07E0, // 5: Green
  0x07FF, // 6: Cyan
  0x001F, // 7: Blue
  0xF81F, // 8: Magenta
  0xFC18, // 9: Pink
  0x0000  // 10: Black
};
const uint16_t PAINT_BG_COLORS[PAINT_BG_COUNT] = {
  0x0000, // 0: Black
  0x0842, // 1: Navy
  0xFFFF, // 2: White
  0x2124, // 3: Slate
  0x0261, // 4: Forest
  0xFF5A  // 5: Cream
};
const uint8_t PAINT_SIZES[PAINT_SIZE_COUNT] = {1, 2, 4, 6};
const char* const PAINT_BRUSH_NAMES[PAINT_BRUSH_COUNT] = {"RND", "SQR", "SPR", "DSH"};

Preferences paintPrefs;
uint8_t* paintCanvas      = nullptr; // Allocated in PSRAM (5,160 B) while Paint is active
uint8_t paintColorIdx     = 5; // Default Cyan
uint8_t paintBgIdx        = 0; // Default Black
uint8_t paintSizeIdx      = 1; // Default 2 logical px (4 screen px)
uint8_t paintBrushIdx     = 0; // Default Round solid brush
bool paintDrawing         = false;
int16_t paintLastX        = -1;
int16_t paintLastY        = -1;
uint32_t paintStrokeStep  = 0;
uint32_t paintSaveBannerMs = 0;

void paintClearCanvas();
void paintFreePsramBuffers();
void savePaintToFlash();
void loadPaintFromFlash();
void paintDrawSegment(int16_t sx0, int16_t sy0, int16_t sx1, int16_t sy1);

// Constants and state variables for Accel. spectrometer screen (BMA423 vibration FFT + Spectroid waterfall)
#define ACC_SPEC_SAMPLE_RATE       200
#define ACC_SPEC_FFT_N             128
#define ACC_SPEC_BANDS             112
#define ACC_SPEC_WATERFALL_H       55
#define ACC_SPEC_SAMPLE_PERIOD_US  5000UL
#define ACC_SPEC_DRAW_INTERVAL_MS  80UL

float accelSpecRing[ACC_SPEC_FFT_N];
uint16_t accelSpecRingPos          = 0;
uint16_t accelSpecSampleCount      = 0;
float accelSpecRe[ACC_SPEC_FFT_N];
float accelSpecIm[ACC_SPEC_FFT_N];
uint8_t accelSpecLevel[ACC_SPEC_BANDS]    = {0};
uint8_t accelSpecPeak[ACC_SPEC_BANDS]     = {0};
uint8_t accelSpecWaterfall[ACC_SPEC_WATERFALL_H][ACC_SPEC_BANDS];
uint8_t accelSpecWfHead            = 0;
uint8_t accelSpecAxis              = 0; // 0=MAG, 1=X, 2=Y, 3=Z
const char* const ACC_SPEC_AXIS_LABELS[4] = {"MAG", "X", "Y", "Z"};
bool accelSpecActive               = false;
float accelSpecPeakFreqHz          = 0.0f;
float accelSpecPeakG               = 0.0f;
float accelSpecPeakDb              = -80.0f;
uint32_t lastAccelSpecSampleUs     = 0;
uint32_t lastAccelSpecDrawMs       = 0;

void startAccelSpectrometer();
void stopAccelSpectrometer();
void sampleAccelSpectrometerOnce();
void updateAccelSpectrometer();
void drawAccelSpectrometerScreen();

// GPS and NTP clock synchronization parameters (in Clock edit mode)
const char* NTP_SERVER_PRIMARY    = "pool.ntp.org";
const char* NTP_SERVER_SECONDARY  = "time.nist.gov";
char clockSyncStatusMsg[24]       = "";
uint32_t clockSyncStatusMs        = 0;

// Constants and state variables for ASCII table screen (ASCII 0..127 + CP1251 128..255)
#define ASCII_VISIBLE_ROWS 8
#define ASCII_TOTAL_CODES  256
uint8_t asciiScrollOffset         = 0;
const char* ASCII_CTRL_NAMES[32] = {
  "NUL", "SOH", "STX", "ETX", "EOT", "ENQ", "ACK", "BEL",
  "BS",  "TAB", "LF",  "VT",  "FF",  "CR",  "SO",  "SI",
  "DLE", "DC1", "DC2", "DC3", "DC4", "NAK", "SYN", "ETB",
  "CAN", "EM",  "SUB", "ESC", "FS",  "GS",  "RS",  "US"
};

// 5x7 bitmap font (column-major, bit0 = top row) for CP1251 characters (0x80..0xFF)
const uint8_t CP1251_GLYPHS_5X7[128][5] = {
  {0x01,0x41,0x3F,0x45,0x7D}, {0x7E,0x02,0x03,0x02,0x02}, {0x00,0x40,0x30,0x10,0x00}, {0x7C,0x04,0x05,0x04,0x00}, // 0x80..0x83
  {0x30,0x00,0x30,0x00,0x00}, {0x20,0x00,0x20,0x00,0x20}, {0x02,0x02,0x7F,0x02,0x02}, {0x12,0x12,0x7F,0x12,0x12}, // 0x84..0x87
  {0x3E,0x55,0x55,0x55,0x22}, {0x29,0x04,0x3A,0x01,0x38}, {0x7E,0x01,0x7F,0x4A,0x3C}, {0x08,0x14,0x22,0x41,0x00}, // 0x88..0x8B
  {0x7F,0x04,0x7F,0x44,0x38}, {0x7E,0x08,0x15,0x22,0x40}, {0x72,0x0F,0x12,0x7A,0x02}, {0x3F,0x20,0x60,0x20,0x3F}, // 0x8C..0x8F
  {0x02,0x3F,0x4A,0x78,0x00}, {0x00,0x06,0x01,0x00,0x00}, {0x00,0x04,0x03,0x00,0x00}, {0x06,0x01,0x06,0x01,0x00}, // 0x90..0x93
  {0x04,0x03,0x04,0x03,0x00}, {0x00,0x08,0x1C,0x08,0x00}, {0x00,0x08,0x08,0x08,0x00}, {0x08,0x08,0x08,0x08,0x08}, // 0x94..0x97
  {0x00,0x00,0x00,0x00,0x00}, {0x19,0x07,0x09,0x04,0x18}, {0x78,0x04,0x7C,0x54,0x38}, {0x00,0x41,0x22,0x14,0x08}, // 0x98..0x9B
  {0x7C,0x08,0x7C,0x48,0x30}, {0x7C,0x10,0x29,0x44,0x00}, {0x72,0x0F,0x0A,0x70,0x00}, {0x3C,0x20,0x60,0x20,0x3C}, // 0x9C..0x9F
  {0x00,0x00,0x00,0x00,0x00}, {0x0C,0x51,0x52,0x31,0x0C}, {0x0C,0x51,0x52,0x31,0x0C}, {0x30,0x40,0x41,0x3F,0x01}, // 0xA0..0xA3
  {0x22,0x1C,0x14,0x1C,0x22}, {0x7E,0x02,0x02,0x02,0x03}, {0x00,0x00,0x77,0x00,0x00}, {0x0A,0x55,0x55,0x55,0x28}, // 0xA4..0xA7
  {0x7E,0x4B,0x4A,0x4B,0x42}, {0x3E,0x41,0x5D,0x55,0x22}, {0x3E,0x49,0x49,0x49,0x22}, {0x04,0x0A,0x04,0x0A,0x00}, // 0xA8..0xAB
  {0x04,0x04,0x04,0x04,0x1C}, {0x00,0x00,0x00,0x00,0x00}, {0x3E,0x41,0x5D,0x55,0x2A}, {0x00,0x01,0x7C,0x01,0x00}, // 0xAC..0xAF
  {0x02,0x05,0x05,0x02,0x00}, {0x24,0x24,0x3F,0x24,0x24}, {0x00,0x41,0x7F,0x41,0x00}, {0x00,0x44,0x7D,0x40,0x00}, // 0xB0..0xB3
  {0x7C,0x04,0x04,0x06,0x00}, {0x7C,0x20,0x20,0x3C,0x00}, {0x06,0x09,0x7F,0x09,0x7F}, {0x00,0x00,0x08,0x00,0x00}, // 0xB4..0xB7
  {0x38,0x55,0x54,0x55,0x18}, {0x7F,0x06,0x7F,0x0B,0x0B}, {0x38,0x54,0x54,0x54,0x00}, {0x0A,0x04,0x0A,0x04,0x00}, // 0xB8..0xBB
  {0x20,0x40,0x44,0x3D,0x00}, {0x26,0x49,0x49,0x49,0x32}, {0x48,0x54,0x54,0x54,0x20}, {0x00,0x01,0x7C,0x01,0x00}, // 0xBC..0xBF
  {0x7E,0x09,0x09,0x09,0x7E}, {0x7F,0x49,0x49,0x49,0x31}, {0x7F,0x49,0x49,0x49,0x36}, {0x7F,0x01,0x01,0x01,0x01}, // 0xC0..0xC3
  {0x60,0x3F,0x21,0x3F,0x60}, {0x7F,0x49,0x49,0x49,0x41}, {0x63,0x14,0x7F,0x14,0x63}, {0x22,0x41,0x49,0x49,0x36}, // 0xC4..0xC7
  {0x7F,0x10,0x08,0x04,0x7F}, {0x7C,0x21,0x11,0x09,0x7C}, {0x7F,0x08,0x14,0x22,0x41}, {0x40,0x3E,0x01,0x01,0x7F}, // 0xC8..0xCB
  {0x7F,0x02,0x04,0x02,0x7F}, {0x7F,0x08,0x08,0x08,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x01,0x01,0x01,0x7F}, // 0xCC..0xCF
  {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x41,0x41,0x22}, {0x01,0x01,0x7F,0x01,0x01}, {0x27,0x48,0x48,0x48,0x3F}, // 0xD0..0xD3
  {0x1C,0x22,0x7F,0x22,0x1C}, {0x63,0x14,0x08,0x14,0x63}, {0x3F,0x20,0x20,0x3F,0x60}, {0x07,0x08,0x08,0x08,0x7F}, // 0xD4..0xD7
  {0x7F,0x40,0x7F,0x40,0x7F}, {0x3F,0x20,0x3F,0x20,0x7F}, {0x01,0x7F,0x48,0x48,0x30}, {0x7F,0x48,0x78,0x00,0x7F}, // 0xD8..0xDB
  {0x7F,0x48,0x48,0x48,0x30}, {0x22,0x41,0x49,0x49,0x3E}, {0x7F,0x08,0x3E,0x41,0x3E}, {0x46,0x29,0x19,0x09,0x7F}, // 0xDC..0xDF
  {0x20,0x54,0x54,0x54,0x78}, {0x3C,0x4A,0x49,0x49,0x31}, {0x7C,0x54,0x54,0x54,0x28}, {0x7C,0x04,0x04,0x04,0x04}, // 0xE0..0xE3
  {0x60,0x3C,0x24,0x3C,0x60}, {0x38,0x54,0x54,0x54,0x18}, {0x44,0x28,0x7C,0x28,0x44}, {0x44,0x44,0x54,0x54,0x28}, // 0xE4..0xE7
  {0x7C,0x20,0x10,0x08,0x7C}, {0x7C,0x21,0x10,0x09,0x7C}, {0x7C,0x10,0x28,0x44,0x00}, {0x40,0x38,0x04,0x04,0x7C}, // 0xE8..0xEB
  {0x7C,0x08,0x10,0x08,0x7C}, {0x7C,0x10,0x10,0x10,0x7C}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x04,0x04,0x04,0x7C}, // 0xEC..0xEF
  {0x7C,0x14,0x14,0x14,0x08}, {0x38,0x44,0x44,0x44,0x00}, {0x04,0x04,0x7C,0x04,0x04}, {0x0C,0x50,0x50,0x30,0x1C}, // 0xF0..0xF3
  {0x18,0x24,0x7E,0x24,0x18}, {0x44,0x28,0x10,0x28,0x44}, {0x3C,0x20,0x20,0x3C,0x60}, {0x0C,0x10,0x10,0x10,0x7C}, // 0xF4..0xF7
  {0x7C,0x40,0x7C,0x40,0x7C}, {0x3C,0x20,0x3C,0x20,0x7C}, {0x04,0x7C,0x50,0x50,0x20}, {0x7C,0x50,0x70,0x00,0x7C}, // 0xF8..0xFB
  {0x7C,0x50,0x50,0x50,0x20}, {0x44,0x44,0x54,0x54,0x38}, {0x7C,0x10,0x38,0x44,0x38}, {0x48,0x34,0x14,0x14,0x7C}  // 0xFC..0xFF
};

// Constants and state variables for Temp. sensor screen (ESP32 + BMA423 + AXP2101, 1 Hz)
#define TEMP_HISTORY_MAX 60
enum TempDisplayUnit {
  TEMP_UNIT_C = 0,
  TEMP_UNIT_K = 1,
  TEMP_UNIT_F = 2
};

float tempHistoryC[TEMP_HISTORY_MAX];
float bmaTempHistoryC[TEMP_HISTORY_MAX];
bool bmaTempHistoryValid[TEMP_HISTORY_MAX];
float axpTempHistoryC[TEMP_HISTORY_MAX];
bool axpTempHistoryValid[TEMP_HISTORY_MAX];
uint8_t tempHistoryCount          = 0;
float currentTempC                = 0.0f;
float currentBmaTempC             = 0.0f;
bool bmaTempValid                 = false;
float currentAxpTempC             = 0.0f;
bool axpTempValid                 = false;
TempDisplayUnit tempGraphUnit     = TEMP_UNIT_C;

// Constants and state variables for Accel. sensor screen (BMA423, X/Y/Z in m/s^2)
#define ACCEL_HISTORY_MAX 60
#define GRAVITY_MPS2      9.80665f
float accelHistoryX[ACCEL_HISTORY_MAX];
float accelHistoryY[ACCEL_HISTORY_MAX];
float accelHistoryZ[ACCEL_HISTORY_MAX];
uint8_t accelHistoryCount         = 0;
float currentAccelX               = 0.0f;
float currentAccelY               = 0.0f;
float currentAccelZ               = GRAVITY_MPS2;
uint32_t lastAccelSampleMs        = 0;
uint32_t lastAccelDrawMs          = 0;

// Constants, structures, and data for Periodic table screen (118 elements, 4 pages)
#define PERIODIC_PAGE_COUNT    4
#define PERIODIC_ELEMENT_COUNT 118

enum PeriodicView {
  PERIODIC_VIEW_TABLE  = 0,
  PERIODIC_VIEW_DIALOG = 1
};

struct PeriodicElement {
  uint8_t atomicNumber;
  const char* symbol;
  const char* name;
  const char* mass;
  const char* density;
  const char* meltC;
  const char* boilC;
  uint8_t period;   // 1..7 (8 = lanthanides 57-71, 9 = actinides 89-103)
  uint8_t group;    // 1..18 for periods 1..7, 1..15 for f-block
  uint8_t category; // 0..9 element category
};

const char* const PERIODIC_CATEGORIES[10] = {
  "Nonmetal", "Noble gas", "Alkali metal", "Alkaline earth", "Metalloid",
  "Halogen", "Transition metal", "Post-transition", "Lanthanide", "Actinide"
};

const char* const PERIODIC_PAGE_TITLES[PERIODIC_PAGE_COUNT] = {
  "Groups 1-6",
  "Groups 7-12",
  "Groups 13-18",
  "Lanthanides & Actinides"
};

const PeriodicElement PERIODIC_ELEMENTS[PERIODIC_ELEMENT_COUNT] = {
  {1,   "H",  "Hydrogen",      "1.008",  "0.00009", "-259.2", "-252.9", 1,  1, 0},
  {2,   "He", "Helium",        "4.0026", "0.00018", "-272.2", "-268.9", 1, 18, 1},
  {3,   "Li", "Lithium",       "6.94",   "0.534",   "180.5",  "1342",   2,  1, 2},
  {4,   "Be", "Beryllium",     "9.0122", "1.85",    "1287",   "2470",   2,  2, 3},
  {5,   "B",  "Boron",         "10.81",  "2.34",    "2076",   "3927",   2, 13, 4},
  {6,   "C",  "Carbon",        "12.011", "2.267",   "3550",   "4027",   2, 14, 0},
  {7,   "N",  "Nitrogen",      "14.007", "0.00125", "-210.0", "-195.8", 2, 15, 0},
  {8,   "O",  "Oxygen",        "15.999", "0.00143", "-218.8", "-183.0", 2, 16, 0},
  {9,   "F",  "Fluorine",      "18.998", "0.00170", "-219.7", "-188.1", 2, 17, 5},
  {10,  "Ne", "Neon",          "20.180", "0.00090", "-248.6", "-246.1", 2, 18, 1},
  {11,  "Na", "Sodium",        "22.990", "0.968",   "97.8",   "883",    3,  1, 2},
  {12,  "Mg", "Magnesium",     "24.305", "1.738",   "650",    "1091",   3,  2, 3},
  {13,  "Al", "Aluminium",     "26.982", "2.70",    "660.3",  "2470",   3, 13, 7},
  {14,  "Si", "Silicon",       "28.085", "2.329",   "1414",   "3265",   3, 14, 4},
  {15,  "P",  "Phosphorus",    "30.974", "1.823",   "44.2",   "280.5",  3, 15, 0},
  {16,  "S",  "Sulfur",        "32.06",  "2.07",    "115.2",  "444.6",  3, 16, 0},
  {17,  "Cl", "Chlorine",      "35.45",  "0.00321", "-101.5", "-34.0",  3, 17, 5},
  {18,  "Ar", "Argon",         "39.948", "0.00178", "-189.4", "-185.9", 3, 18, 1},
  {19,  "K",  "Potassium",     "39.098", "0.862",   "63.5",   "759",    4,  1, 2},
  {20,  "Ca", "Calcium",       "40.078", "1.55",    "842",    "1484",   4,  2, 3},
  {21,  "Sc", "Scandium",      "44.956", "2.985",   "1541",   "2836",   4,  3, 6},
  {22,  "Ti", "Titanium",      "47.867", "4.506",   "1668",   "3287",   4,  4, 6},
  {23,  "V",  "Vanadium",      "50.942", "6.11",    "1910",   "3407",   4,  5, 6},
  {24,  "Cr", "Chromium",      "51.996", "7.19",    "1907",   "2671",   4,  6, 6},
  {25,  "Mn", "Manganese",     "54.938", "7.21",    "1246",   "2061",   4,  7, 6},
  {26,  "Fe", "Iron",          "55.845", "7.874",   "1538",   "2862",   4,  8, 6},
  {27,  "Co", "Cobalt",        "58.933", "8.90",    "1495",   "2927",   4,  9, 6},
  {28,  "Ni", "Nickel",        "58.693", "8.908",   "1455",   "2913",   4, 10, 6},
  {29,  "Cu", "Copper",        "63.546", "8.96",    "1084.6", "2562",   4, 11, 6},
  {30,  "Zn", "Zinc",          "65.38",  "7.14",    "419.5",  "907",    4, 12, 6},
  {31,  "Ga", "Gallium",       "69.723", "5.91",    "29.8",   "2400",   4, 13, 7},
  {32,  "Ge", "Germanium",     "72.630", "5.323",   "938.3",  "2833",   4, 14, 4},
  {33,  "As", "Arsenic",       "74.922", "5.727",   "817",    "614",    4, 15, 4},
  {34,  "Se", "Selenium",      "78.971", "4.81",    "221",    "685",    4, 16, 0},
  {35,  "Br", "Bromine",       "79.904", "3.103",   "-7.2",   "58.8",   4, 17, 5},
  {36,  "Kr", "Krypton",       "83.798", "0.00375", "-157.4", "-153.2", 4, 18, 1},
  {37,  "Rb", "Rubidium",      "85.468", "1.532",   "39.3",   "688",    5,  1, 2},
  {38,  "Sr", "Strontium",     "87.62",  "2.64",    "777",    "1382",   5,  2, 3},
  {39,  "Y",  "Yttrium",       "88.906", "4.472",   "1526",   "3336",   5,  3, 6},
  {40,  "Zr", "Zirconium",     "91.224", "6.52",    "1855",   "4409",   5,  4, 6},
  {41,  "Nb", "Niobium",       "92.906", "8.57",    "2477",   "4744",   5,  5, 6},
  {42,  "Mo", "Molybdenum",    "95.95",  "10.28",   "2623",   "4639",   5,  6, 6},
  {43,  "Tc", "Technetium",    "[98]",   "11.5",    "2157",   "4265",   5,  7, 6},
  {44,  "Ru", "Ruthenium",     "101.07", "12.45",   "2334",   "4150",   5,  8, 6},
  {45,  "Rh", "Rhodium",       "102.91", "12.41",   "1964",   "3695",   5,  9, 6},
  {46,  "Pd", "Palladium",     "106.42", "12.02",   "1554.9", "2963",   5, 10, 6},
  {47,  "Ag", "Silver",        "107.87", "10.49",   "961.8",  "2162",   5, 11, 6},
  {48,  "Cd", "Cadmium",       "112.41", "8.65",    "321.1",  "767",    5, 12, 6},
  {49,  "In", "Indium",        "114.82", "7.31",    "156.6",  "2072",   5, 13, 7},
  {50,  "Sn", "Tin",           "118.71", "7.287",   "231.9",  "2602",   5, 14, 7},
  {51,  "Sb", "Antimony",      "121.76", "6.697",   "630.6",  "1587",   5, 15, 4},
  {52,  "Te", "Tellurium",     "127.60", "6.24",    "449.5",  "988",    5, 16, 4},
  {53,  "I",  "Iodine",        "126.90", "4.933",   "113.7",  "184.3",  5, 17, 5},
  {54,  "Xe", "Xenon",         "131.29", "0.00589", "-111.8", "-108.1", 5, 18, 1},
  {55,  "Cs", "Cesium",        "132.91", "1.93",    "28.5",   "671",    6,  1, 2},
  {56,  "Ba", "Barium",        "137.33", "3.51",    "727",    "1897",   6,  2, 3},
  {57,  "La", "Lanthanum",     "138.91", "6.162",   "920",    "3464",   8,  1, 8},
  {58,  "Ce", "Cerium",        "140.12", "6.770",   "795",    "3443",   8,  2, 8},
  {59,  "Pr", "Praseodymium",  "140.91", "6.77",    "935",    "3520",   8,  3, 8},
  {60,  "Nd", "Neodymium",     "144.24", "7.01",    "1024",   "3074",   8,  4, 8},
  {61,  "Pm", "Promethium",    "[145]",  "7.26",    "1042",   "3000",   8,  5, 8},
  {62,  "Sm", "Samarium",      "150.36", "7.52",    "1072",   "1794",   8,  6, 8},
  {63,  "Eu", "Europium",      "151.96", "5.244",   "826",    "1529",   8,  7, 8},
  {64,  "Gd", "Gadolinium",    "157.25", "7.90",    "1312",   "3273",   8,  8, 8},
  {65,  "Tb", "Terbium",       "158.93", "8.23",    "1356",   "3230",   8,  9, 8},
  {66,  "Dy", "Dysprosium",    "162.50", "8.540",   "1407",   "2567",   8, 10, 8},
  {67,  "Ho", "Holmium",       "164.93", "8.79",    "1461",   "2720",   8, 11, 8},
  {68,  "Er", "Erbium",        "167.26", "9.066",   "1529",   "2868",   8, 12, 8},
  {69,  "Tm", "Thulium",       "168.93", "9.32",    "1545",   "1950",   8, 13, 8},
  {70,  "Yb", "Ytterbium",     "173.05", "6.90",    "824",    "1196",   8, 14, 8},
  {71,  "Lu", "Lutetium",      "174.97", "9.841",   "1652",   "3402",   8, 15, 8},
  {72,  "Hf", "Hafnium",       "178.49", "13.31",   "2233",   "4603",   6,  4, 6},
  {73,  "Ta", "Tantalum",      "180.95", "16.69",   "3017",   "5458",   6,  5, 6},
  {74,  "W",  "Tungsten",      "183.84", "19.25",   "3422",   "5555",   6,  6, 6},
  {75,  "Re", "Rhenium",       "186.21", "21.02",   "3186",   "5596",   6,  7, 6},
  {76,  "Os", "Osmium",        "190.23", "22.59",   "3033",   "5012",   6,  8, 6},
  {77,  "Ir", "Iridium",       "192.22", "22.56",   "2466",   "4428",   6,  9, 6},
  {78,  "Pt", "Platinum",      "195.08", "21.45",   "1768.3", "3825",   6, 10, 6},
  {79,  "Au", "Gold",          "196.97", "19.30",   "1064.2", "2970",   6, 11, 6},
  {80,  "Hg", "Mercury",       "200.59", "13.534",  "-38.8",  "356.7",  6, 12, 6},
  {81,  "Tl", "Thallium",      "204.38", "11.85",   "304",    "1473",   6, 13, 7},
  {82,  "Pb", "Lead",          "207.2",  "11.34",   "327.5",  "1749",   6, 14, 7},
  {83,  "Bi", "Bismuth",       "208.98", "9.78",    "271.4",  "1564",   6, 15, 7},
  {84,  "Po", "Polonium",      "[209]",  "9.196",   "254",    "962",    6, 16, 7},
  {85,  "At", "Astatine",      "[210]",  "6.35",    "302",    "337",    6, 17, 5},
  {86,  "Rn", "Radon",         "[222]",  "0.00973", "-71",    "-61.7",  6, 18, 1},
  {87,  "Fr", "Francium",      "[223]",  "1.87",    "27",     "677",    7,  1, 2},
  {88,  "Ra", "Radium",        "[226]",  "5.5",     "700",    "1737",   7,  2, 3},
  {89,  "Ac", "Actinium",      "[227]",  "10.07",   "1050",   "3200",   9,  1, 9},
  {90,  "Th", "Thorium",       "232.04", "11.72",   "1750",   "4788",   9,  2, 9},
  {91,  "Pa", "Protactinium",  "231.04", "15.37",   "1568",   "4027",   9,  3, 9},
  {92,  "U",  "Uranium",       "238.03", "19.1",    "1132.2", "4131",   9,  4, 9},
  {93,  "Np", "Neptunium",     "[237]",  "20.45",   "644",    "3902",   9,  5, 9},
  {94,  "Pu", "Plutonium",     "[244]",  "19.816",  "639.4",  "3228",   9,  6, 9},
  {95,  "Am", "Americium",     "[243]",  "12.0",    "1176",   "2607",   9,  7, 9},
  {96,  "Cm", "Curium",        "[247]",  "13.51",   "1340",   "3110",   9,  8, 9},
  {97,  "Bk", "Berkelium",     "[247]",  "14.78",   "986",    "2627",   9,  9, 9},
  {98,  "Cf", "Californium",   "[251]",  "15.1",    "900",    "1470",   9, 10, 9},
  {99,  "Es", "Einsteinium",   "[252]",  "8.84",    "860",    "996",    9, 11, 9},
  {100, "Fm", "Fermium",       "[257]",  "9.7",     "1527",   "N/A",    9, 12, 9},
  {101, "Md", "Mendelevium",   "[258]",  "10.3",    "827",    "N/A",    9, 13, 9},
  {102, "No", "Nobelium",      "[259]",  "9.9",     "827",    "N/A",    9, 14, 9},
  {103, "Lr", "Lawrencium",    "[266]",  "14.4",    "1627",   "N/A",    9, 15, 9},
  {104, "Rf", "Rutherfordium", "[267]",  "17.0",    "2100",   "5500",   7,  4, 6},
  {105, "Db", "Dubnium",       "[268]",  "21.6",    "N/A",    "N/A",    7,  5, 6},
  {106, "Sg", "Seaborgium",    "[269]",  "23.0",    "N/A",    "N/A",    7,  6, 6},
  {107, "Bh", "Bohrium",       "[270]",  "26.0",    "N/A",    "N/A",    7,  7, 6},
  {108, "Hs", "Hassium",       "[277]",  "27.0",    "N/A",    "N/A",    7,  8, 6},
  {109, "Mt", "Meitnerium",    "[278]",  "27.0",    "N/A",    "N/A",    7,  9, 6},
  {110, "Ds", "Darmstadtium",  "[281]",  "26.0",    "N/A",    "N/A",    7, 10, 6},
  {111, "Rg", "Roentgenium",   "[282]",  "22.0",    "N/A",    "N/A",    7, 11, 6},
  {112, "Cn", "Copernicium",   "[285]",  "14.0",    "10",     "67",     7, 12, 6},
  {113, "Nh", "Nihonium",      "[286]",  "16.0",    "430",    "1130",   7, 13, 7},
  {114, "Fl", "Flerovium",     "[289]",  "11.4",    "-73",    "107",    7, 14, 7},
  {115, "Mc", "Moscovium",     "[290]",  "13.5",    "400",    "1100",   7, 15, 7},
  {116, "Lv", "Livermorium",   "[293]",  "12.9",    "436",    "812",    7, 16, 7},
  {117, "Ts", "Tennessine",    "[294]",  "7.2",     "450",    "610",    7, 17, 5},
  {118, "Og", "Oganesson",     "[294]",  "7.2",     "52",     "177",    7, 18, 1}
};

uint8_t periodicPage              = 0;
PeriodicView periodicView         = PERIODIC_VIEW_TABLE;
int16_t periodicSelectedIdx       = -1;

// Constants, structures, and data for Food e-additives screen (100 food additives)
#define EADD_VISIBLE_ROWS 5
#define EADD_COUNT        100

enum EAddView {
  EADD_VIEW_LIST   = 0,
  EADD_VIEW_DIALOG = 1
};

struct FoodEAdditive {
  const char* code;
  const char* shortName;
  const char* fullName;
  const char* category;
  uint8_t hazardLevel; // 0=Safe, 1=Low, 2=Moderate, 3=High
  const char* hazardNote;
};

const char* const EADD_HAZARD_LABELS[4] = {
  "Safe",
  "Low hazard",
  "Moderate hazard",
  "High hazard"
};

const FoodEAdditive FOOD_E_ADDITIVES[EADD_COUNT] = {
  {"E100",  "Curcumin",       "Curcumin (Turmeric extract)",     "Color (Natural)",         0, "Generally recognized as safe"},
  {"E101",  "Riboflavin",     "Riboflavin (Vitamin B2)",         "Color (Natural)",         0, "Safe essential vitamin"},
  {"E102",  "Tartrazine",     "Tartrazine (FD&C Yellow 5)",      "Color (Synthetic azo)",   3, "Allergies, child hyperactivity"},
  {"E104",  "Quinoline Yel.", "Quinoline Yellow WS",             "Color (Synthetic)",       2, "May trigger hyperactivity"},
  {"E110",  "Sunset Yellow",  "Sunset Yellow FCF",               "Color (Synthetic azo)",   3, "Allergies, child hyperactivity"},
  {"E120",  "Cochineal",      "Carminic acid / Carmine",         "Color (Natural)",         1, "Rare allergic reactions"},
  {"E122",  "Carmoisine",     "Azorubine / Carmoisine",          "Color (Synthetic azo)",   3, "Allergies, restricted in US"},
  {"E124",  "Ponceau 4R",     "Ponceau 4R (Cochineal Red A)",    "Color (Synthetic azo)",   3, "Allergies, hyperactivity risk"},
  {"E127",  "Erythrosine",    "Erythrosine (FD&C Red 3)",        "Color (Synthetic)",       3, "Thyroid sensitivity concern"},
  {"E129",  "Allura Red AC",  "Allura Red AC (FD&C Red 40)",     "Color (Synthetic azo)",   2, "May affect activity in children"},
  {"E131",  "Patent Blue V",  "Patent Blue V",                   "Color (Synthetic)",       2, "Allergic reaction risk"},
  {"E132",  "Indigo Carmine", "Indigotine (Indigo Carmine)",     "Color (Synthetic)",       1, "Low risk, rare allergies"},
  {"E133",  "Brilliant Blue", "Brilliant Blue FCF",              "Color (Synthetic)",       1, "Low toxicity, rare sensitivity"},
  {"E140",  "Chlorophylls",   "Chlorophylls & Chlorophyllins",   "Color (Natural)",         0, "Safe plant pigment"},
  {"E141",  "Cu-Chlorophyll", "Copper complexes of chlorophyll", "Color (Natural)",         0, "Generally safe"},
  {"E150a", "Plain Caramel",  "Plain Caramel (Class I)",         "Color",                   0, "Generally safe"},
  {"E150c", "Ammonia Caram.", "Ammonia Caramel (Class III)",     "Color",                   2, "Limit high daily intake"},
  {"E150d", "Sulfite Caram.", "Sulfite Ammonia Caramel (IV)",    "Color",                   2, "Contains trace 4-MEI"},
  {"E151",  "Brilliant Black","Brilliant Black BN",              "Color (Synthetic azo)",   2, "Avoid in aspirin allergy"},
  {"E153",  "Veg. Carbon",    "Vegetable Carbon (Charcoal)",     "Color (Natural)",         0, "Generally safe"},
  {"E160a", "Beta-Carotene",  "Carotenes (Provitamin A)",        "Color (Natural)",         0, "Safe natural pigment"},
  {"E160b", "Annatto",        "Annatto, Bixin, Norbixin",        "Color (Natural)",         1, "Rare allergy sensitivity"},
  {"E160c", "Paprika Extr.",  "Paprika extract / Capsanthin",    "Color (Natural)",         0, "Safe natural pigment"},
  {"E160d", "Lycopene",       "Lycopene (Tomato carotenoid)",    "Color (Natural)",         0, "Safe natural antioxidant"},
  {"E162",  "Beetroot Red",   "Beetroot Red (Betanin)",          "Color (Natural)",         0, "Safe natural pigment"},
  {"E163",  "Anthocyanins",   "Anthocyanins (Berry pigments)",   "Color (Natural)",         0, "Safe natural pigment"},
  {"E170",  "Calcium Carb.",  "Calcium Carbonate (Chalk)",       "Color / Anti-caking",     0, "Safe mineral salt"},
  {"E171",  "Titanium Diox.", "Titanium Dioxide (TiO2)",         "Color (Mineral)",         3, "Banned as food additive in EU"},
  {"E172",  "Iron Oxides",    "Iron Oxides and Hydroxides",      "Color (Mineral)",         0, "Generally safe mineral"},
  {"E200",  "Sorbic Acid",    "Sorbic Acid",                     "Preservative",            0, "Low toxicity, widely safe"},
  {"E202",  "Potass. Sorb.",  "Potassium Sorbate",               "Preservative",            0, "Generally safe preservative"},
  {"E210",  "Benzoic Acid",   "Benzoic Acid",                    "Preservative",            2, "Asthma / allergy sensitivity"},
  {"E211",  "Sodium Benz.",   "Sodium Benzoate",                 "Preservative",            2, "Avoid mixing with Vit C"},
  {"E220",  "Sulphur Diox.",  "Sulphur Dioxide (SO2)",           "Preservative / Antioxid.",2, "Triggers asthma, destroys B1"},
  {"E223",  "Sod. Metabis.",  "Sodium Metabisulphite",           "Preservative / Antioxid.",2, "Sulphite allergen risk"},
  {"E234",  "Nisin",          "Nisin (Peptide preservative)",    "Preservative",            0, "Safe natural peptide"},
  {"E235",  "Natamycin",      "Natamycin (Pimaricin)",           "Preservative",            1, "Surface antifungal on cheese"},
  {"E249",  "Potass. Nitrite","Potassium Nitrite",               "Preservative",            3, "Nitrosamine formation risk"},
  {"E250",  "Sodium Nitrite", "Sodium Nitrite",                  "Preservative",            3, "Nitrosamine risk in cured meat"},
  {"E251",  "Sodium Nitrate", "Sodium Nitrate",                  "Preservative",            2, "Converts to nitrite in body"},
  {"E252",  "Potass. Nitrate","Potassium Nitrate (Saltpetre)",   "Preservative",            2, "Limit processed meat intake"},
  {"E260",  "Acetic Acid",    "Acetic Acid (Vinegar)",           "Preservative / Acid",     0, "Safe natural organic acid"},
  {"E262",  "Sod. Acetates",  "Sodium Acetate / Diacetate",      "Preservative / Acid",     0, "Generally safe"},
  {"E270",  "Lactic Acid",    "Lactic Acid",                     "Preservative / Acid",     0, "Safe natural organic acid"},
  {"E280",  "Propionic Acid", "Propionic Acid",                  "Preservative",            1, "Low risk, bread preservative"},
  {"E282",  "Calc. Propion.", "Calcium Propionate",              "Preservative",            1, "Low risk, rare migraine link"},
  {"E290",  "Carbon Dioxide", "Carbon Dioxide (CO2)",            "Propellant / Acid",       0, "Safe carbonation gas"},
  {"E296",  "Malic Acid",     "Malic Acid (Apple acid)",         "Acidity regulator",       0, "Safe natural fruit acid"},
  {"E300",  "Ascorbic Acid",  "Ascorbic Acid (Vitamin C)",       "Antioxidant",             0, "Safe essential vitamin"},
  {"E301",  "Sod. Ascorbate", "Sodium Ascorbate",                "Antioxidant",             0, "Safe Vitamin C salt"},
  {"E306",  "Tocopherols",    "Tocopherol-rich extract (Vit E)", "Antioxidant",             0, "Safe natural Vitamin E"},
  {"E310",  "Propyl Gallate", "Propyl Gallate",                  "Antioxidant",             2, "Allergy / stomach irritation"},
  {"E319",  "TBHQ",           "Tert-Butylhydroquinone",          "Antioxidant",             2, "Limit high doses in oils"},
  {"E320",  "BHA",            "Butylated Hydroxyanisole",        "Antioxidant",             3, "Possible carcinogen concern"},
  {"E321",  "BHT",            "Butylated Hydroxytoluene",        "Antioxidant",             2, "Limit intake, allergy risk"},
  {"E322",  "Lecithins",      "Lecithins (Soy / Sunflower)",     "Emulsifier / Antioxid.",  0, "Safe (check soy allergen)"},
  {"E325",  "Sodium Lactate", "Sodium Lactate",                  "Antioxidant / Humect.",   0, "Generally safe"},
  {"E330",  "Citric Acid",    "Citric Acid",                     "Acidity regulator",       0, "Safe natural citrus acid"},
  {"E331",  "Sod. Citrates",  "Sodium Citrates",                 "Acidity regulator",       0, "Generally safe"},
  {"E334",  "Tartaric Acid",  "L(+)-Tartaric Acid",              "Acidity regulator",       0, "Safe natural grape acid"},
  {"E338",  "Phosphor. Acid", "Phosphoric Acid",                 "Acidity regulator",       2, "Excess affects calcium balance"},
  {"E339",  "Sod. Phosphat.", "Sodium Phosphates",               "Stabilizer / Acid reg.",  1, "Limit excess phosphate intake"},
  {"E341",  "Calc. Phosph.",  "Calcium Phosphates",              "Stabilizer / Raising",    0, "Generally safe mineral"},
  {"E385",  "CaNa2 EDTA",     "Calcium Disodium EDTA",           "Antioxidant / Sequestr.", 1, "Low risk within ADI limit"},
  {"E400",  "Alginic Acid",   "Alginic Acid (Seaweed)",          "Thickener / Stabilizer",  0, "Safe natural seaweed fiber"},
  {"E401",  "Sod. Alginate",  "Sodium Alginate",                 "Thickener / Stabilizer",  0, "Safe natural thickener"},
  {"E406",  "Agar",           "Agar-Agar (Algae extract)",       "Thickener / Gelling",     0, "Safe natural gelling agent"},
  {"E407",  "Carrageenan",    "Carrageenan (Red seaweed)",       "Thickener / Stabilizer",  1, "May irritate sensitive gut"},
  {"E410",  "Locust Bean G.", "Locust Bean Gum (Carob)",         "Thickener / Stabilizer",  0, "Safe natural plant gum"},
  {"E412",  "Guar Gum",       "Guar Gum (Cluster bean)",         "Thickener / Stabilizer",  0, "Safe dietary fiber"},
  {"E414",  "Gum Arabic",     "Acacia Gum (Gum Arabic)",         "Thickener / Stabilizer",  0, "Safe natural plant resin"},
  {"E415",  "Xanthan Gum",    "Xanthan Gum",                     "Thickener / Stabilizer",  0, "Safe fermented thickener"},
  {"E420",  "Sorbitol",       "Sorbitol (Sugar alcohol)",        "Sweetener / Humectant",   1, "Laxative in large amounts"},
  {"E421",  "Mannitol",       "Mannitol (Sugar alcohol)",        "Sweetener / Anti-caking", 1, "Laxative in large amounts"},
  {"E422",  "Glycerol",       "Glycerol (Glycerin)",             "Humectant / Solvent",     0, "Generally safe"},
  {"E440",  "Pectins",        "Pectins (Fruit fiber)",           "Thickener / Gelling",     0, "Safe natural fruit fiber"},
  {"E450",  "Diphosphates",   "Diphosphates (Pyrophosphates)",   "Emulsifier / Raising",    1, "Monitor total phosphate intake"},
  {"E460",  "Cellulose",      "Microcrystalline Cellulose",      "Thickener / Anti-caking", 0, "Safe insoluble plant fiber"},
  {"E466",  "CMC Gum",        "Carboxymethyl Cellulose",         "Thickener / Stabilizer",  1, "Mild gut flora sensitivity"},
  {"E471",  "Mono/Diglyc.",   "Mono- and Diglycerides of FA",    "Emulsifier",              0, "Generally safe fat derivatives"},
  {"E476",  "PGPR",           "Polyglycerol Polyricinoleate",    "Emulsifier",              1, "Low risk within ADI limit"},
  {"E500",  "Sod. Carbon.",   "Sodium Carbonates (Baking soda)", "Acidity reg. / Raising",  0, "Safe baking soda / soda ash"},
  {"E503",  "Amm. Carbon.",   "Ammonium Carbonates",             "Raising agent",           0, "Safe baking leavening agent"},
  {"E509",  "Calc. Chloride", "Calcium Chloride",                "Firming agent",           0, "Safe mineral salt"},
  {"E551",  "Silicon Diox.",  "Silicon Dioxide (Silica)",        "Anti-caking agent",       0, "Inert mineral, generally safe"},
  {"E620",  "Glutamic Acid",  "L-Glutamic Acid",                 "Flavour enhancer",        1, "Natural amino acid (umami)"},
  {"E621",  "MSG",            "Monosodium Glutamate",            "Flavour enhancer",        1, "Safe; mild sensitivity in some"},
  {"E627",  "Disod. Guanyl.", "Disodium Guanylate",              "Flavour enhancer",        1, "Avoid in gout / uric acid"},
  {"E631",  "Disod. Inosin.", "Disodium Inosinate",              "Flavour enhancer",        1, "Avoid in gout / uric acid"},
  {"E635",  "Ribonucleotid.", "Disodium 5-Ribonucleotides",      "Flavour enhancer",        1, "Avoid in gout / uric acid"},
  {"E901",  "Beeswax",        "Beeswax (White and Yellow)",      "Glazing agent",           0, "Safe natural wax"},
  {"E903",  "Carnauba Wax",   "Carnauba Wax (Palm wax)",         "Glazing agent",           0, "Safe plant wax"},
  {"E904",  "Shellac",        "Shellac (Natural resin)",         "Glazing agent",           0, "Generally safe coating"},
  {"E950",  "Acesulfame K",   "Acesulfame Potassium",            "Sweetener (Artificial)",  2, "Use within daily ADI limit"},
  {"E951",  "Aspartame",      "Aspartame",                       "Sweetener (Artificial)",  2, "Unsafe for PKU (phenylalanine)"},
  {"E952",  "Cyclamates",     "Cyclamic acid & Cyclamates",      "Sweetener (Artificial)",  3, "Banned in US, restricted in EU"},
  {"E954",  "Saccharin",      "Saccharin and its salts",         "Sweetener (Artificial)",  2, "Limit intake, bitter aftertaste"},
  {"E955",  "Sucralose",      "Sucralose (Splenda)",             "Sweetener (Artificial)",  1, "Low risk; avoid high heat"},
  {"E960",  "Stevia (Stev.)", "Steviol Glycosides (Stevia)",     "Sweetener (Natural)",     0, "Safe plant sweetener"},
  {"E967",  "Xylitol",        "Xylitol (Birch sugar alcohol)",   "Sweetener (Polyol)",      0, "Safe; laxative in high doses"}
};

uint8_t eAddScrollOffset          = 0;
EAddView eAddView                 = EADD_VIEW_LIST;
int16_t eAddSelectedIdx           = -1;

// State variables for IR screen (infrared transmitter and settings)
char irHexStr[12]          = "0";                         // Entered hex code (up to 8 characters)
uint32_t irSentNoticeMs    = 0;                           // Timestamp of last transmit for "SENT" status display
uint32_t irTestNoticeMs    = 0;                           // Timestamp of last IR LED test ("TEST")
bool irSettingsPage        = false;                       // false = page 1 (keypad), true = page 2 (settings)
IrProtocol irProtocol      = IR_PROTO_NEC;                // Selected protocol (NEC, RC-5, RC-6)
uint8_t irCarrierKhz       = 38;                          // Selected carrier frequency (33, 36, 38 kHz)
bool irToggleBit           = false;                       // Alternating toggle bit for RC-5 and RC-6 protocols
bool irLedcInitialized     = false;                       // One-time LEDC IR transmitter initialization flag
uint8_t irLedcFreqKhz      = 0;                           // Currently configured LEDC IR timer frequency (kHz)

// Kinosputnik satellite TLE parameters:
// 1 77777U          26318.89050926  .00000000  00000-0  10123-4 0    19
// 2 77777  97.7685 211.6388 0011583 240.5778 345.8400 14.93589937    01
const double TLE_EPOCH_JD   = 2461040.5 + 318.89050926;   // Epoch Julian Date: 2026 day 318.89050926
const double TLE_INC_DEG    = 97.7685;                    // Orbital inclination (deg)
const double TLE_RAAN_DEG   = 211.6388;                   // Right ascension of ascending node (deg)
const double TLE_ECC        = 0.0011583;                  // Eccentricity
const double TLE_ARG_P_DEG  = 240.5778;                   // Argument of perigee (deg)
const double TLE_M0_DEG     = 345.8400;                   // Mean anomaly at epoch (deg)
const double TLE_N0_REV_DAY = 14.93589937;                // Mean motion (rev/day)

// International Space Station (ISS, NORAD 25544) TLE parameters:
// 1 25544U 98067A   26325.84919917  .00010277  00000-0  19075-3 0  9998
// 2 25544  51.6320 239.8703 0007384  51.4158 308.7491 15.49540305596195
const double ISS_TLE_EPOCH_JD   = 2461040.5 + 325.84919917; // Epoch Julian Date: 2026 day 325.84919917
const double ISS_TLE_NDOT2      = 0.00010277;               // First derivative of mean motion divided by 2 (rev/day^2)
const double ISS_TLE_INC_DEG    = 51.6320;                  // ISS orbital inclination (deg)
const double ISS_TLE_RAAN_DEG   = 239.8703;                 // ISS right ascension of ascending node (deg)
const double ISS_TLE_ECC        = 0.0007384;                // ISS orbital eccentricity
const double ISS_TLE_ARG_P_DEG  = 51.4158;                  // ISS argument of perigee (deg)
const double ISS_TLE_M0_DEG     = 308.7491;                 // ISS mean anomaly at epoch (deg)
const double ISS_TLE_N0_REV_DAY = 15.49540305;              // ISS mean motion (rev/day)

// Coordinates of major continent labels (latitude and longitude in degrees)
const ContinentLabel EARTH_LABELS[7] = {
  {"N.America",  45.0f, -100.0f},
  {"S.America", -15.0f,  -60.0f},
  {"Europe",     51.0f,   16.0f},
  {"Africa",      6.0f,   20.0f},
  {"Asia",       48.0f,   90.0f},
  {"Australia", -25.0f,  134.0f},
  {"Antarctica",-80.0f,    0.0f}
};

// Coordinates of 7 cities displayed on 3D Earth
const CityMarker EARTH_CITIES[7] = {
  {"Moscow",      55.76f,   37.62f,  6, -7},
  {"Minsk",       53.90f,   27.56f, -6,  8},
  {"Vladivostok", 43.12f,  131.89f,  0,  8},
  {"Vorkuta",     67.50f,   64.05f,  0, -7},
  {"Washington",  38.91f,  -77.04f,  0,  8},
  {"Paris",       48.86f,    2.35f,  0,  8},
  {"London",      51.51f,   -0.13f, -4, -7}
};

// Detailed Earth continent bitmap (72 latitude bands from +90 to -90 deg, 64 longitude columns from -180 to +180 deg)
// Bit 63 = -180 deg, Bit 32 = 0 deg (Greenwich), Bit 0 = +180 deg
const uint64_t EARTH_CONTINENTS[72] = {
  0x0000000000000000ULL, // +90.0 .. +87.5
  0x0000000000000000ULL, // +87.5 .. +85.0
  0x0000007800000000ULL, // +85.0 .. +82.5 (Northern Greenland)
  0x000001FC00000000ULL, // +82.5 .. +80.0 (Greenland, Ellesmere)
  0x000007FE03000000ULL, // +80.0 .. +77.5 (Greenland, Svalbard)
  0x00009FFE03003C00ULL, // +77.5 .. +75.0 (Canadian Arctic islands, Greenland, Taymyr)
  0x001FFFFC0103FFC0ULL, // +75.0 .. +72.5 (Canada, Greenland, Northern Siberia)
  0x01FFFFF801CFFFFEULL, // +72.5 .. +70.0 (Alaska, Canada, Greenland, Scandinavia, Siberia)
  0x0FFFFDF003FFFFFFULL, // +70.0 .. +67.5 (Alaska, Canada, Scandinavia, Russia)
  0x1FFFF9E01FFFFFFFULL, // +67.5 .. +65.0 (Alaska, Canada, Iceland, Russia)
  0x1FFFF8C01FFFFFFEULL, // +65.0 .. +62.5 (Alaska, Canada, Scandinavia, Siberia)
  0x0FFFF0400FFFFFFCULL, // +62.5 .. +60.0 (Canada, Scandinavia, Russia)
  0x07FFF8000FFFFFF8ULL, // +60.0 .. +57.5 (Canada, Britain, Europe, Russia)
  0x03FFF8001FFFFFF4ULL, // +57.5 .. +55.0 (Canada, Britain, Europe, Russia, Kamchatka)
  0x03FFF0003FFFFFF4ULL, // +55.0 .. +52.5 (Canada, Europe, Russia, Kamchatka)
  0x03FFE0007FFFFFF0ULL, // +52.5 .. +50.0 (Canada/USA, Europe, Kazakhstan, Russia)
  0x03FFE000FFFFFFC0ULL, // +50.0 .. +47.5 (USA, Europe, Kazakhstan, Mongolia, Primorye)
  0x03FFC000FFFFFFC0ULL, // +47.5 .. +45.0 (USA, Europe, Ukraine, Kazakhstan, China)
  0x01FFC001FFFFFFC0ULL, // +45.0 .. +42.5 (USA, France, Italy, Balkans, Asia, Japan)
  0x01FF8001EFFFFFC0ULL, // +42.5 .. +40.0 (USA, Spain, Italy, Turkey, China, Japan)
  0x01FF8001C7FFFF80ULL, // +40.0 .. +37.5 (USA, Spain, Greece, Turkey, China, Korea, Japan)
  0x00FF000183FFFF80ULL, // +37.5 .. +35.0 (USA, N. Africa, Syria, Iran, China, Japan)
  0x00FF0003EFFFFF00ULL, // +35.0 .. +32.5 (USA, Morocco, Algeria, Middle East, Tibet, China)
  0x007E0003FFFFFF00ULL, // +32.5 .. +30.0 (Mexico/Texas, N. Africa, Egypt, India, China)
  0x007C0007FFFFFF00ULL, // +30.0 .. +27.5 (Mexico, Florida, Sahara, Arabia, India, China)
  0x003C0007FFFFFF00ULL, // +27.5 .. +25.0 (Mexico, Sahara, Arabia, Pakistan, India, China)
  0x003C0007FF7FFE00ULL, // +25.0 .. +22.5 (Mexico, Cuba, Sahara, Arabia, India, S. China)
  0x001E0007FF3FFC00ULL, // +22.5 .. +20.0 (Mexico, Sahara, Arabia, India, Myanmar, Vietnam)
  0x001E0007FE1FF400ULL, // +20.0 .. +17.5 (Central America, Sahel, Yemen, India, Indochina)
  0x000F0007FC0FF400ULL, // +17.5 .. +15.0 (Central America, W. Africa, Sudan, India, Thailand, Philippines)
  0x00070007FC07E400ULL, // +15.0 .. +12.5 (Central America, W. and E. Africa, India, Philippines)
  0x0007C003FE076400ULL, // +12.5 .. +10.0 (Venezuela, Guinea, Ethiopia, S. India, Vietnam, Philippines)
  0x000FE001FF032200ULL, // +10.0 .. +7.5  (Colombia, Venezuela, Nigeria, Somalia, Sri Lanka)
  0x000FF800FE013000ULL, // +7.5  .. +5.0  (Colombia, Guiana, Cameroon, Kenya, Malaysia, Borneo)
  0x000FFC007E003800ULL, // +5.0  .. +2.5  (Ecuador, Brazil, Congo, Kenya, Sumatra, Borneo)
  0x000FFE007E003800ULL, // +2.5  .. 0.0   (Ecuador, Amazonia, Congo, Tanzania, Sumatra, Borneo)
  0x000FFF007E001C80ULL, // 0.0   .. -2.5  (Peru, Brazil, Congo, Tanzania, Sumatra, Sulawesi)
  0x0007FF807E001EC0ULL, // -2.5  .. -5.0  (Peru, Brazil, Congo, Tanzania, Java, New Guinea)
  0x0007FF807E000EC0ULL, // -5.0  .. -7.5  (Peru, Brazil, Angola, Tanzania, Java, New Guinea)
  0x0003FF807E0007C0ULL, // -7.5  .. -10.0 (Peru, Brazil, Angola, Mozambique, New Guinea)
  0x0003FF007E0000E0ULL, // -10.0 .. -12.5 (Bolivia, Brazil, Angola, Mozambique, N. Australia)
  0x0003FF007F0003E0ULL, // -12.5 .. -15.0 (Bolivia, Brazil, Zambia, Madagascar, N. Australia)
  0x0003FE007F0007F0ULL, // -15.0 .. -17.5 (Bolivia, Brazil, Namibia, Madagascar, Australia)
  0x0003FC007F000FF0ULL, // -17.5 .. -20.0 (Chile, Paraguay, Brazil, Namibia, Madagascar, Australia)
  0x0001F8007F001FF8ULL, // -20.0 .. -22.5 (Chile, Paraguay, Brazil, Botswana, Madagascar, Australia)
  0x0001F0007E001FF8ULL, // -22.5 .. -25.0 (Chile, Argentina, S. Brazil, South Africa, Madagascar, Australia)
  0x0001F0003C001FF8ULL, // -25.0 .. -27.5 (Chile, Argentina, Uruguay, South Africa, Australia)
  0x0001E0003C001FF8ULL, // -27.5 .. -30.0 (Chile, Argentina, Uruguay, South Africa, Australia)
  0x0001E00038001FF0ULL, // -30.0 .. -32.5 (Chile, Argentina, South Africa, S. Australia)
  0x0001C00018000EE0ULL, // -32.5 .. -35.0 (Argentina, Cape of Good Hope, S. Australia)
  0x00018000000006C3ULL, // -35.0 .. -37.5 (Argentina, Victoria, New Zealand)
  0x0001800000000043ULL, // -37.5 .. -40.0 (Argentina, New Zealand)
  0x0001800000000046ULL, // -40.0 .. -42.5 (Patagonia, Tasmania, New Zealand)
  0x0001000000000006ULL, // -42.5 .. -45.0 (Patagonia, S. New Zealand)
  0x0001000000000004ULL, // -45.0 .. -47.5 (Patagonia, S. New Zealand)
  0x0001000000000000ULL, // -47.5 .. -50.0 (S. Patagonia)
  0x0001000000000000ULL, // -50.0 .. -52.5 (Tierra del Fuego)
  0x0000800000000000ULL, // -52.5 .. -55.0 (Cape Horn)
  0x0000000000000000ULL, // -55.0 .. -57.5 (Drake Passage)
  0x0000000000000000ULL, // -57.5 .. -60.0 (Southern Ocean)
  0x0000000000000000ULL, // -60.0 .. -62.5 (Southern Ocean)
  0x0000040000000000ULL, // -62.5 .. -65.0 (Antarctic Peninsula)
  0x00000C0000FFFFE0ULL, // -65.0 .. -67.5 (Antarctic coast)
  0x00003C00FFFFFFF0ULL, // -67.5 .. -70.0 (Antarctica)
  0x0001FF1FFFFFFFF8ULL, // -70.0 .. -72.5 (Antarctica)
  0x003FFFFFFFFFFFFCULL, // -72.5 .. -75.0 (Antarctica)
  0x1FFFFFFFFFFFFFFEULL, // -75.0 .. -77.5 (Antarctica)
  0x7FFFFFFFFFFFFFFFULL, // -77.5 .. -80.0 (Antarctica)
  0xFFFFFFFFFFFFFFFFULL, // -80.0 .. -82.5 (Antarctica)
  0xFFFFFFFFFFFFFFFFULL, // -82.5 .. -85.0 (Antarctica)
  0xFFFFFFFFFFFFFFFFULL, // -85.0 .. -87.5 (Antarctica)
  0xFFFFFFFFFFFFFFFFULL  // -87.5 .. -90.0 (South Pole)
};

// Weekday names
const char* DOW_NAMES[7] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};

// 9 item labels for main menu page 1 (Wi-Fi -> Calendar, LoRaWAN -> Inclinometer)
const char* MENU_LABELS[9] = {
  "Calendar", "Calc", "Clock",
  "GPS", "IR remote control", "Step counter",
  "Inclinometer", "Earth / Satellites", "Settings"
};

// 9 item labels for main menu page 2
const char* MENU_LABELS_PAGE2[9] = {
  "Wi-Fi connect", "Wi-Fi list", "Wi-Fi analyzer",
  "Wi-Fi info", "Wi-Fi jam detect", "Hosts scan",
  "Bluetooth scan", "Sound spectrometer", "Sound generator"
};

// 9 item labels for main menu page 3
const char* MENU_LABELS_PAGE3[9] = {
  "ASCII table", "Periodic table", "Food e-additives",
  "Temp. sensor", "Accel. sensor", "Sun activity",
  "Weather", "System info", "About firmware"
};

// 9 item labels for main menu page 4
const char* MENU_LABELS_PAGE4[9] = {
  "Alarm", "Stopwatch", "Timer",
  "Flashlight", "SOS signal", "Morse code",
  "Test watch", "Paint", "Accel. spectrometer"
};

// 9 item labels for main menu page 5 (Bluetooth HID, reference tables, calculators, Wi-Fi SDR)
const char* MENU_LABELS_PAGE5[9] = {
  "Bluetooth keyboard", "Bluetooth mouse", "Bluetooth presenter",
  "Color table", "Resistor table", "Voltage divider",
  "Note chart", "PCB trace width", "Wi-Fi SDR"
};

// 9 item labels for main menu page 6 (Wi-Fi CSI, Wi-Fi AP, NASA EPIC photo, GPS SDR, Lora SDR, DTMF table, DTMF decoder, Morze decoder, Standard Model)
const char* MENU_LABELS_PAGE6[9] = {
  "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC photo",
  "GPS SDR", "Lora SDR", "DTMF table",
  "DTMF decoder", "Morze decoder", "Standard Model"
};

// 9 item labels for main menu page 7 (Chess, Checkers, Pac-Man, Arkanoid, Flappy Bird, Space Invaders, Tetris, Wastelad, Atomic Command)
const char* MENU_LABELS_PAGE7[9] = {
  "Chess", "Checkers", "Pac-Man",
  "Arkanoid", "Flappy Bird", "Space Invaders",
  "Tetris", "Wastelad", "Atomic Command"
};

// 9 item labels for main menu page 8 (Zeta Invaders, Grognak & the Ruby Ruins, Automatron, Nuka Tapper, OpenStreetMap, TV Out, Voice recorder)
const char* MENU_LABELS_PAGE8[9] = {
  "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron",
  "Nuka Tapper", "OpenStreetMap", "TV Out",
  "Voice recorder", "", ""
};

// Russian CP1251 main menu labels (pure-ASCII hex escapes rendered via CP1251_GLYPHS_5X7)
const char* MENU_LABELS_RU[9] = {
  "\xCA\xE0\xEB\xE5\xED\xE4\xE0\xF0\xFC", "\xCA\xE0\xEB\xFC\xEA.", "\xD7\xE0\xF1\xFB",
  "GPS", "\xC8\xCA \xEF\xF3\xEB\xFC\xF2", "\xD8\xE0\xE3\xEE\xEC\xE5\xF0",
  "\xD3\xEA\xEB\xEE\xED\xEE\xEC\xE5\xF0", "\xC7\xE5\xEC\xEB\xFF / \xD1\xEF\xF3\xF2\xED.", "\xCD\xE0\xF1\xF2\xF0\xEE\xE9\xEA\xE8"
};
const char* MENU_LABELS_PAGE2_RU[9] = {
  "Wi-Fi \xEF\xEE\xE4\xEA\xEB.", "Wi-Fi \xF1\xEF\xE8\xF1\xEE\xEA", "Wi-Fi \xE0\xED\xE0\xEB\xE8\xE7",
  "Wi-Fi \xE8\xED\xF4\xEE", "Wi-Fi \xEF\xEE\xEC\xE5\xF5\xE8", "\xD1\xEA\xE0\xED \xF5\xEE\xF1\xF2\xEE\xE2",
  "BT \xF1\xEA\xE0\xED", "\xC7\xE2\xF3\xEA \xF1\xEF\xE5\xEA\xF2\xF0", "\xC7\xE2\xF3\xEA \xE3\xE5\xED\xE5\xF0."
};
const char* MENU_LABELS_PAGE3_RU[9] = {
  "\xD2\xE0\xE1\xEB. ASCII", "\xCC\xE5\xED\xE4\xE5\xEB\xE5\xE5\xE2", "\xC5-\xE4\xEE\xE1\xE0\xE2\xEA\xE8",
  "\xC4\xE0\xF2\xF7\xE8\xEA \xF2\xE5\xEC\xEF.", "\xC0\xEA\xF1\xE5\xEB\xE5\xF0\xEE\xEC.", "\xD1\xEE\xEB\xED\xF6\xE5 \xE0\xEA\xF2.",
  "\xCF\xEE\xE3\xEE\xE4\xE0", "\xD1\xE8\xF1\xF2\xE5\xEC\xE0", "\xCE \xEF\xF0\xEE\xF8\xE8\xE2\xEA\xE5"
};
const char* MENU_LABELS_PAGE4_RU[9] = {
  "\xC1\xF3\xE4\xE8\xEB\xFC\xED\xE8\xEA", "\xD1\xE5\xEA\xF3\xED\xE4\xEE\xEC\xE5\xF0", "\xD2\xE0\xE9\xEC\xE5\xF0",
  "\xD4\xEE\xED\xE0\xF0\xE8\xEA", "\xD1\xE8\xE3\xED\xE0\xEB SOS", "\xC0\xE7\xE1\xF3\xEA\xE0 \xCC\xEE\xF0\xE7\xE5",
  "\xD2\xE5\xF1\xF2 \xF7\xE0\xF1\xEE\xE2", "\xD0\xE8\xF1\xEE\xE2\xE0\xED\xE8\xE5", "\xD1\xEF\xE5\xEA\xF2\xF0 \xE0\xEA\xF1."
};
const char* MENU_LABELS_PAGE5_RU[9] = {
  "BT \xEA\xEB\xE0\xE2.", "BT \xEC\xFB\xF8\xFC", "BT \xEF\xF0\xE5\xE7\xE5\xED\xF2.",
  "\xD2\xE0\xE1\xEB. \xF6\xE2\xE5\xF2\xEE\xE2", "\xD0\xE5\xE7\xE8\xF1\xF2\xEE\xF0\xFB", "\xC4\xE5\xEB\xE8\xF2\xE5\xEB\xFC U",
  "\xD2\xE0\xE1\xEB. \xED\xEE\xF2", "\xD8\xE8\xF0\xE8\xED\xE0 \xE4\xEE\xF0.", "Wi-Fi SDR"
};
const char* MENU_LABELS_PAGE6_RU[9] = {
  "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC \xF4\xEE\xF2\xEE",
  "GPS SDR", "Lora SDR", "DTMF \xF2\xE0\xE1\xEB.",
  "DTMF \xE4\xE5\xEA\xEE\xE4.", "\xCC\xEE\xF0\xE7\xE5 \xE4\xE5\xEA.", "\xD1\xF2\xE0\xED\xE4. \xEC\xEE\xE4\xE5\xEB\xFC"
};
const char* MENU_LABELS_PAGE7_RU[9] = {
  "\xD8\xE0\xF5\xEC\xE0\xF2\xFB", "\xD8\xE0\xF8\xEA\xE8", "\xCF\xE0\xEA\xEC\xE0\xED",
  "\xC0\xF0\xEA\xE0\xED\xEE\xE8\xE4", "Flappy Bird", "Space Invaders",
  "\xD2\xE5\xF2\xF0\xE8\xF1", "Wastelad", "Atomic Command"
};
const char* MENU_LABELS_PAGE8_RU[9] = {
  "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron",
  "Nuka Tapper", "OpenStreetMap", "TV Out",
  "Voice recorder", "", ""
};

// Pure-ASCII UTF-8 bitmap glyphs (16px Unifont subset for ZH, AR, FA, HE)
struct UiUtf8Glyph16 {
  uint16_t cp;
  uint8_t width;
  uint16_t rows[16];
};
const uint16_t UI_UTF8_GLYPH_COUNT = 320;
const UiUtf8Glyph16 UI_UTF8_GLYPHS_16[UI_UTF8_GLYPH_COUNT] PROGMEM = {
  {0x05D0, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x4200,0x4200,0x2200,0x1200,0x2C00,0x4800,0x4400,0x4200,0x4200,0x0000,0x0000}},
  {0x05D1, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7C00,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x7F00,0x0000,0x0000}},
  {0x05D2, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x3000,0x0800,0x0800,0x0800,0x0400,0x0C00,0x1400,0x2200,0x4200,0x0000,0x0000}},
  {0x05D3, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x0000,0x0000}},
  {0x05D4, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x0200,0x0200,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x0000,0x0000}},
  {0x05D5, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x3800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0000,0x0000}},
  {0x05D6, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x3000,0x0C00,0x0A00,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0000,0x0000}},
  {0x05D7, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x0000,0x0000}},
  {0x05D8, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x4600,0x4A00,0x4200,0x4200,0x4200,0x4200,0x4200,0x4200,0x7E00,0x0000,0x0000}},
  {0x05D9, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x3800,0x0800,0x0800,0x0800,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0x05DA, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200}},
  {0x05DB, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x7C00,0x0000,0x0000}},
  {0x05DC, 8, {0x0000,0x0000,0x0000,0x2000,0x2000,0x3E00,0x0200,0x0200,0x0200,0x0200,0x0400,0x0400,0x0800,0x3000,0x0000,0x0000}},
  {0x05DD, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0xFE00,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x3E00,0x0000,0x0000}},
  {0x05DE, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x4E00,0x3100,0x2100,0x4100,0x4100,0x4100,0x4100,0x4100,0x4700,0x0000,0x0000}},
  {0x05DF, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x3800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800}},
  {0x05E0, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x1C00,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x3C00,0x0000,0x0000}},
  {0x05E1, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x4200,0x4200,0x4200,0x4200,0x4200,0x4200,0x4400,0x7800,0x0000,0x0000}},
  {0x05E2, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x1200,0x1200,0x1200,0x1200,0x1200,0x1200,0x1200,0x1200,0xFE00,0x0000,0x0000}},
  {0x05E4, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x4200,0x4200,0x4200,0x7200,0x0200,0x0200,0x0200,0x7E00,0x0000,0x0000}},
  {0x05E6, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x4200,0x4200,0x2400,0x1800,0x0800,0x0400,0x0200,0x0200,0x7E00,0x0000,0x0000}},
  {0x05E7, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x2200,0x2200,0x2400,0x2400,0x2800,0x2000,0x2000,0x2000,0x2000,0x2000}},
  {0x05E8, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x0000,0x0000}},
  {0x05E9, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x4900,0x4900,0x4900,0x4900,0x4900,0x4900,0x4900,0x4900,0x7F00,0x0000,0x0000}},
  {0x05EA, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x3E00,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x2200,0x6200,0x0000,0x0000}},
  {0x06F1, 8, {0x0000,0x0000,0x0000,0x2000,0x2000,0x1000,0x1000,0x0800,0x0800,0x0400,0x0400,0x0400,0x0000,0x0000,0x0000,0x0000}},
  {0x06F2, 8, {0x0000,0x0000,0x0000,0x2200,0x2400,0x1800,0x1000,0x0800,0x0800,0x0400,0x0400,0x0400,0x0000,0x0000,0x0000,0x0000}},
  {0x06F3, 8, {0x0000,0x0000,0x0000,0x4900,0x5200,0x3C00,0x2000,0x1000,0x1000,0x0800,0x0800,0x0800,0x0000,0x0000,0x0000,0x0000}},
  {0x4E09, 15, {0x0000,0x0000,0x7FFC,0x0000,0x0000,0x0000,0x0000,0x3FF8,0x0000,0x0000,0x0000,0x0000,0x0000,0xFFFE,0x0000,0x0000}},
  {0x4E2D, 15, {0x0100,0x0100,0x0100,0x0100,0x3FF8,0x2108,0x2108,0x2108,0x2108,0x2108,0x3FF8,0x2108,0x0100,0x0100,0x0100,0x0100}},
  {0x4E3B, 15, {0x0200,0x0100,0x0000,0x7FFC,0x0100,0x0100,0x0100,0x0100,0x3FF8,0x0100,0x0100,0x0100,0x0100,0x0100,0xFFFE,0x0000}},
  {0x4E8E, 15, {0x0000,0x3FF8,0x0100,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0100,0x0100,0x0100,0x0100,0x0100,0x0100,0x0500,0x0200}},
  {0x4EAE, 15, {0x0200,0x0100,0x7FFC,0x0000,0x0FE0,0x0820,0x0FE0,0x0000,0x7FFE,0x4002,0x87C4,0x0440,0x0440,0x0842,0x3042,0xC03E}},
  {0x4EEA, 15, {0x0880,0x0848,0x0A48,0x1208,0x1208,0x3110,0x3110,0x5110,0x90A0,0x10A0,0x1040,0x1040,0x10A0,0x1110,0x1208,0x1406}},
  {0x4EF6, 15, {0x0820,0x0820,0x0920,0x1120,0x11FC,0x3220,0x3220,0x5420,0x9020,0x17FE,0x1020,0x1020,0x1020,0x1020,0x1020,0x1020}},
  {0x4F20, 15, {0x0840,0x0840,0x0840,0x13F8,0x1040,0x3080,0x37FE,0x5080,0x9100,0x13F8,0x1008,0x1110,0x10A0,0x1040,0x1020,0x1020}},
  {0x4F2F, 15, {0x0840,0x0840,0x0880,0x13FC,0x1204,0x3204,0x3204,0x5204,0x93FC,0x1204,0x1204,0x1204,0x1204,0x1204,0x13FC,0x1204}},
  {0x4F53, 15, {0x0840,0x0840,0x0840,0x1040,0x17FC,0x3040,0x30E0,0x50E0,0x9150,0x1150,0x1248,0x15F4,0x1842,0x1040,0x1040,0x1040}},
  {0x4F9B, 15, {0x0910,0x0910,0x0910,0x1110,0x13FC,0x3110,0x3110,0x5110,0x9110,0x17FE,0x1000,0x1110,0x1108,0x1208,0x1404,0x1804}},
  {0x4FC4, 15, {0x1028,0x11A4,0x1724,0x2120,0x2120,0x6FFE,0x6120,0xA124,0x21A4,0x2328,0x2D28,0x2110,0x2112,0x212A,0x2546,0x2282}},
  {0x4FE1, 15, {0x0840,0x0820,0x0BFE,0x1000,0x1000,0x31FC,0x3000,0x5000,0x91FC,0x1000,0x1000,0x11FC,0x1104,0x1104,0x11FC,0x1104}},
  {0x5012, 15, {0x1004,0x1004,0x1FC4,0x2214,0x2214,0x6494,0x67D4,0xA114,0x2114,0x27D4,0x2114,0x2114,0x21C4,0x2E04,0x2414,0x2008}},
  {0x503E, 15, {0x1000,0x10FE,0x1410,0x2420,0x247C,0x6444,0x6754,0xA454,0x2454,0x2454,0x2554,0x2654,0x2420,0x2028,0x2044,0x2082}},
  {0x5143, 15, {0x0000,0x3FF8,0x0000,0x0000,0x0000,0xFFFE,0x0440,0x0440,0x0440,0x0440,0x0840,0x0842,0x1042,0x2042,0x403E,0x8000}},
  {0x5145, 15, {0x0200,0x0100,0xFFFE,0x0400,0x0400,0x0820,0x1010,0x3FF8,0x0448,0x0440,0x0440,0x0440,0x0844,0x0844,0x1044,0x603C}},
  {0x5149, 15, {0x0100,0x2108,0x1108,0x0910,0x0920,0x0100,0xFFFE,0x0440,0x0440,0x0440,0x0440,0x0842,0x0842,0x1042,0x203E,0xC000}},
  {0x5170, 15, {0x1010,0x0810,0x0420,0x0440,0x0000,0x7FFC,0x0000,0x0000,0x0000,0x3FF8,0x0000,0x0000,0x0000,0x0000,0xFFFE,0x0000}},
  {0x5173, 15, {0x1010,0x0810,0x0820,0x0000,0x3FF8,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0280,0x0280,0x0440,0x0820,0x3018,0xC006}},
  {0x51C6, 15, {0x0140,0x4120,0x2120,0x23FE,0x0220,0x1620,0x1BFC,0x1220,0x2220,0x23FC,0xE220,0x2220,0x2220,0x23FE,0x2200,0x0200}},
  {0x51FB, 15, {0x0100,0x0100,0x0100,0x3FF8,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0100,0x2108,0x2108,0x2108,0x2108,0x3FF8,0x0008}},
  {0x5206, 15, {0x0040,0x0440,0x0420,0x0820,0x1010,0x2008,0x4004,0x9FE2,0x0420,0x0420,0x0420,0x0820,0x0820,0x1020,0x2140,0x4080}},
  {0x5217, 15, {0x0004,0x7F84,0x0804,0x0824,0x1F24,0x1124,0x2124,0x2124,0x5224,0x8A24,0x0424,0x0424,0x0804,0x1004,0x2014,0x4008}},
  {0x5229, 15, {0x0104,0x0784,0x7C04,0x0424,0x0424,0x0424,0xFFA4,0x0C24,0x1624,0x1524,0x24A4,0x2424,0x4404,0x8404,0x0414,0x0408}},
  {0x52A0, 15, {0x1000,0x1000,0x1000,0x107C,0xFE44,0x1244,0x1244,0x1244,0x1244,0x1244,0x1244,0x1244,0x2244,0x227C,0x4A44,0x8400}},
  {0x52A8, 15, {0x0040,0x0040,0x7C40,0x0040,0x01FC,0x0044,0xFE44,0x2044,0x2044,0x2084,0x4884,0x4484,0xFD04,0x4504,0x0228,0x0410}},
  {0x52BF, 15, {0x0840,0x0840,0x7DF8,0x0848,0x0C48,0x19C8,0x684A,0x08AA,0x2886,0x1302,0x0200,0x7FF8,0x0408,0x0808,0x1050,0x6020}},
  {0x536B, 15, {0x0000,0x7FF8,0x0208,0x0208,0x0208,0x0208,0x0208,0x0208,0x0228,0x0210,0x0200,0x0200,0x0200,0x0200,0xFFFE,0x0000}},
  {0x5386, 15, {0x0000,0x3FFE,0x2000,0x2080,0x2080,0x2080,0x2FFC,0x2084,0x2084,0x2104,0x2104,0x2204,0x2204,0x4404,0x4828,0x9010}},
  {0x538B, 15, {0x0000,0x3FFE,0x2000,0x2080,0x2080,0x2080,0x2080,0x2FFC,0x2080,0x2080,0x2090,0x2088,0x2088,0x4080,0x5FFE,0x8000}},
  {0x53CC, 15, {0x0000,0x0000,0xFDFC,0x0484,0x4484,0x4484,0x2888,0x2888,0x1050,0x1050,0x2820,0x2820,0x4450,0x4488,0x8104,0x0202}},
  {0x53CD, 15, {0x0010,0x00F8,0x3F00,0x2000,0x2000,0x3FF8,0x2408,0x2410,0x2210,0x2220,0x2140,0x2080,0x4140,0x4220,0x8C18,0x3006}},
  {0x53D1, 15, {0x0100,0x1110,0x1108,0x2200,0x3FFC,0x0200,0x0400,0x07F8,0x0A08,0x0908,0x1110,0x10A0,0x2040,0x40A0,0x0318,0x1C06}},
  {0x53D6, 15, {0x0000,0xFF80,0x22FC,0x2244,0x3E44,0x2244,0x2244,0x3E44,0x2228,0x2228,0x27A8,0xFA10,0x4210,0x0228,0x0244,0x0282}},
  {0x53F7, 15, {0x0000,0x1FF0,0x1010,0x1010,0x1010,0x1FF0,0x0000,0xFFFE,0x0800,0x1000,0x1FF0,0x0010,0x0010,0x0010,0x00A0,0x0040}},
  {0x542F, 15, {0x0100,0x0080,0x1FFC,0x1004,0x1004,0x1004,0x1FFC,0x1000,0x1000,0x1000,0x17FC,0x2404,0x2404,0x4404,0x87FC,0x0404}},
  {0x5468, 15, {0x0000,0x3FF8,0x2108,0x2108,0x2FE8,0x2108,0x2108,0x3FF8,0x2008,0x27C8,0x2448,0x2448,0x27C8,0x4008,0x4028,0x8010}},
  {0x54C1, 15, {0x0000,0x1FF0,0x1010,0x1010,0x1010,0x1010,0x1FF0,0x0000,0x0000,0x7C7C,0x4444,0x4444,0x4444,0x4444,0x7C7C,0x4444}},
  {0x5524, 15, {0x0100,0x0100,0xF1F0,0x9210,0x9420,0x9BF8,0x9248,0x9248,0x9248,0x9248,0xF7FE,0x90A0,0x00A0,0x0110,0x0208,0x0C06}},
  {0x5668, 15, {0x0000,0x3E7C,0x2244,0x2244,0x3E7C,0x0120,0x0110,0xFFFE,0x0280,0x0C60,0x3018,0xC006,0x3E7C,0x2244,0x2244,0x3E7C}},
  {0x5728, 15, {0x0200,0x0200,0x0400,0xFFFE,0x0800,0x0840,0x1040,0x3040,0x57FC,0x9040,0x1040,0x1040,0x1040,0x1040,0x1FFE,0x1000}},
  {0x5730, 15, {0x1020,0x1020,0x1020,0x1120,0x112C,0xFD34,0x1164,0x13A4,0x1124,0x1134,0x1128,0x1D22,0xE122,0x4102,0x00FE,0x0000}},
  {0x5757, 15, {0x1040,0x1040,0x1040,0x13FC,0x1044,0xFC44,0x1044,0x1044,0x13FE,0x1040,0x10A0,0x1CA0,0xE110,0x4208,0x0404,0x0802}},
  {0x57FA, 15, {0x0820,0x0820,0x7FFC,0x0820,0x0FE0,0x0820,0x0FE0,0x0820,0xFFFE,0x0820,0x1110,0x2108,0xCFE6,0x0100,0x0100,0x3FF8}},
  {0x5916, 15, {0x1040,0x1040,0x1040,0x1040,0x3E40,0x2260,0x4250,0x4248,0xA444,0x1444,0x0840,0x0840,0x1040,0x2040,0x4040,0x8040}},
  {0x5927, 15, {0x0100,0x0100,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0100,0x0280,0x0280,0x0440,0x0440,0x0820,0x1010,0x2008,0xC006}},
  {0x5929, 15, {0x0000,0x3FF8,0x0100,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0280,0x0280,0x0440,0x0440,0x0820,0x1010,0x2008,0xC006}},
  {0x592A, 15, {0x0100,0x0100,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0100,0x0280,0x0280,0x0440,0x0440,0x0A20,0x1110,0x2108,0xC006}},
  {0x5B9A, 15, {0x0200,0x0100,0x7FFE,0x4002,0x8004,0x0000,0x3FF8,0x0100,0x0100,0x1100,0x11F8,0x1100,0x1100,0x2900,0x47FE,0x8000}},
  {0x5BBD, 15, {0x0200,0x0100,0x7FFE,0x4002,0x8444,0x3FF8,0x0440,0x0000,0x1FF0,0x1010,0x1110,0x1110,0x1290,0x0482,0x1882,0xE07E}},
  {0x5C11, 15, {0x0100,0x0100,0x0100,0x0920,0x0910,0x1108,0x1104,0x2114,0x4110,0x0120,0x0040,0x0080,0x0100,0x0200,0x0C00,0x7000}},
  {0x5C4F, 15, {0x0000,0x3FF8,0x2008,0x2008,0x3FF8,0x2410,0x2220,0x2FF8,0x2220,0x2220,0x3FFC,0x2220,0x4220,0x4420,0x8420,0x0820}},
  {0x5DF2, 15, {0x0000,0x3FF0,0x0010,0x0010,0x0010,0x2010,0x2010,0x3FF0,0x2000,0x2000,0x2000,0x2004,0x2004,0x2004,0x1FFC,0x0000}},
  {0x5E0C, 15, {0x1818,0x0660,0x0180,0x0660,0x3A18,0x0200,0xFFFE,0x0480,0x0880,0x1FF8,0x2888,0x4888,0x88A8,0x0890,0x0080,0x0080}},
  {0x5E38, 15, {0x0100,0x1110,0x0920,0x7FFE,0x4002,0x8FE4,0x0820,0x0820,0x0FE0,0x0100,0x1FF0,0x1110,0x1110,0x1150,0x1120,0x0100}},
  {0x5E55, 15, {0x0440,0x7FFC,0x0440,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x0400,0xFFFE,0x1110,0x3FF8,0xD116,0x1150,0x1120,0x0100}},
  {0x5E72, 15, {0x0000,0x3FF8,0x0100,0x0100,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0100,0x0100,0x0100,0x0100,0x0100,0x0100,0x0100}},
  {0x5EA6, 15, {0x0100,0x0080,0x3FFE,0x2220,0x2220,0x3FFC,0x2220,0x2220,0x23E0,0x2000,0x2FF0,0x2410,0x4220,0x41C0,0x8630,0x380E}},
  {0x5F00, 15, {0x0000,0x7FFC,0x0820,0x0820,0x0820,0x0820,0x0820,0xFFFE,0x0820,0x0820,0x0820,0x0820,0x1020,0x1020,0x2020,0x4020}},
  {0x5F69, 15, {0x0100,0x0784,0x7804,0x0888,0x4490,0x2522,0x2002,0x0404,0x7F88,0x0C10,0x1622,0x1502,0x2484,0x4408,0x8410,0x0460}},
  {0x5FB7, 15, {0x1040,0x1040,0x2FFE,0x4040,0x97FC,0x14A4,0x24A4,0x67FC,0xA000,0x2FFE,0x2040,0x2024,0x2522,0x250A,0x2908,0x20F8}},
  {0x606F, 15, {0x0100,0x0200,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x1010,0x0100,0x0884,0x4892,0x4812,0x87F0,0x0000}},
  {0x610F, 15, {0x0100,0x3FF8,0x0820,0x0440,0xFFFE,0x0000,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x0200,0x5104,0x5112,0x9012,0x0FF0}},
  {0x611F, 15, {0x0028,0x0024,0x3FFE,0x2020,0x2FA4,0x2024,0x2FA8,0x2898,0x2892,0x4FAA,0x4046,0x8082,0x0100,0x4884,0x4812,0x87F2}},
  {0x624B, 15, {0x0010,0x00F8,0x3F00,0x0100,0x0100,0x3FF8,0x0100,0x0100,0x0100,0xFFFE,0x0100,0x0100,0x0100,0x0100,0x0500,0x0200}},
  {0x626B, 15, {0x1000,0x1000,0x13FC,0x1004,0xFC04,0x1004,0x1004,0x15FC,0x1804,0x3004,0xD004,0x1004,0x1004,0x13FC,0x5004,0x2000}},
  {0x6270, 15, {0x1040,0x1050,0x1048,0x1048,0xFC40,0x11FE,0x1050,0x1450,0x1850,0x3050,0xD090,0x1090,0x1092,0x1112,0x510E,0x2200}},
  {0x62C9, 15, {0x1040,0x1020,0x1020,0x1000,0xFBFE,0x1000,0x1404,0x1904,0x3104,0xD088,0x1088,0x1088,0x1090,0x1010,0x57FE,0x2000}},
  {0x62E9, 15, {0x2000,0x27F8,0x2208,0x2110,0xF0A0,0x2040,0x21B0,0x264E,0x3040,0xE3F8,0x2040,0x2040,0x27FC,0x2040,0xA040,0x4040}},
  {0x6309, 15, {0x1040,0x1020,0x1020,0x13FE,0xFA02,0x1444,0x1040,0x1BFE,0x3088,0xD088,0x1108,0x10D0,0x1020,0x1050,0x5088,0x2304}},
  {0x632F, 15, {0x1000,0x13FC,0x1200,0x1200,0xFEF8,0x1200,0x1200,0x17FC,0x1AA0,0x32A4,0xD2A8,0x1290,0x1290,0x1488,0x54A4,0x28C2}},
  {0x63A5, 15, {0x1080,0x1040,0x13FC,0x1000,0xFD08,0x1090,0x17FE,0x1040,0x1840,0x37FE,0xD088,0x1108,0x1090,0x1060,0x5198,0x2604}},
  {0x63A7, 15, {0x1040,0x1020,0x1020,0x13FE,0xFA02,0x1494,0x1108,0x1A04,0x3000,0xD1FC,0x1020,0x1020,0x1020,0x1020,0x57FE,0x2000}},
  {0x63CF, 15, {0x1088,0x1088,0x13FE,0x1088,0xFC88,0x1000,0x11FC,0x1524,0x1924,0x3124,0xD1FC,0x1124,0x1124,0x1124,0x51FC,0x2104}},
  {0x6469, 15, {0x0080,0x3FFE,0x2410,0x3F7C,0x2638,0x2D54,0x3412,0x2038,0x27C0,0x2040,0x27F8,0x2040,0x2FFE,0x4040,0x4140,0x8080}},
  {0x654F, 15, {0x4020,0x4020,0x7F20,0x803E,0x7E44,0x4244,0x5244,0x4AA4,0xFFA8,0x4228,0x9210,0x8A10,0xFF28,0x0248,0x1484,0x0902}},
  {0x6551, 15, {0x1040,0x1440,0x1240,0x1080,0xFEFE,0x1108,0x1088,0x9288,0x5488,0x1050,0x3850,0x5420,0x9250,0x1088,0x5104,0x2202}},
  {0x6587, 15, {0x0200,0x0100,0x0100,0xFFFE,0x1010,0x1010,0x0820,0x0820,0x0440,0x0280,0x0100,0x0280,0x0440,0x0820,0x3018,0xC006}},
  {0x65AF, 15, {0x2200,0x2204,0x7F78,0x2240,0x2240,0x3E40,0x227E,0x2248,0x3E48,0x2248,0x2248,0xFF48,0x0448,0x2288,0x4188,0x8108}},
  {0x65B9, 15, {0x0200,0x0100,0x0100,0xFFFE,0x0400,0x0400,0x0400,0x07F0,0x0410,0x0410,0x0410,0x0810,0x0810,0x1010,0x20A0,0x4040}},
  {0x65E0, 15, {0x0000,0x3FF0,0x0200,0x0200,0x0200,0x0200,0x7FFC,0x0480,0x0480,0x0480,0x0880,0x0880,0x1084,0x2084,0x407C,0x8000}},
  {0x65E5, 15, {0x0000,0x1FF0,0x1010,0x1010,0x1010,0x1010,0x1010,0x1FF0,0x1010,0x1010,0x1010,0x1010,0x1010,0x1010,0x1FF0,0x1010}},
  {0x65F6, 15, {0x0008,0x0008,0x7C08,0x4408,0x45FE,0x4408,0x4408,0x7C08,0x4488,0x4448,0x4448,0x4408,0x7C08,0x4408,0x0028,0x0010}},
  {0x661F, 15, {0x0000,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x0100,0x1100,0x1FF8,0x2100,0x4100,0x1FF0,0x0100,0x0100,0x7FFC,0x0000}},
  {0x671F, 15, {0x2200,0x227C,0x7F44,0x2244,0x2244,0x3E7C,0x2244,0x2244,0x3E44,0x227C,0x2244,0xFF44,0x0484,0x2284,0x4114,0x8208}},
  {0x673A, 15, {0x1000,0x11F0,0x1110,0x1110,0xFD10,0x1110,0x3110,0x3910,0x5510,0x5510,0x9110,0x1112,0x1112,0x1212,0x120E,0x1400}},
  {0x6761, 15, {0x0400,0x0400,0x0FF0,0x1820,0x6440,0x0380,0x1D70,0xE10E,0x0100,0x7FFC,0x0100,0x0920,0x1110,0x2108,0x4504,0x0200}},
  {0x6765, 15, {0x0100,0x0100,0x0100,0x7FFC,0x0100,0x1110,0x0910,0x0920,0xFFFE,0x0380,0x0540,0x0920,0x3118,0xC106,0x0100,0x0100}},
  {0x677F, 15, {0x1008,0x101C,0x11E0,0x1100,0xFD00,0x11FC,0x3144,0x3944,0x5544,0x5528,0x9128,0x1110,0x1110,0x1228,0x1244,0x1482}},
  {0x6790, 15, {0x1008,0x101C,0x11E0,0x1100,0xFD00,0x1100,0x31FE,0x3910,0x5510,0x5110,0x9110,0x1110,0x1110,0x1210,0x1210,0x1410}},
  {0x6807, 15, {0x1000,0x11FC,0x1000,0x1000,0xFC00,0x13FE,0x3020,0x3820,0x5528,0x5524,0x9224,0x1222,0x1422,0x1020,0x10A0,0x1040}},
  {0x6821, 15, {0x1040,0x1020,0x1020,0x11FE,0xFC00,0x1088,0x3104,0x3A02,0x5488,0x5088,0x9050,0x1050,0x1020,0x1050,0x1088,0x1306}},
  {0x683C, 15, {0x1080,0x1080,0x10F8,0x1108,0xFB10,0x14A0,0x3040,0x38A0,0x5518,0x5206,0x95F8,0x1108,0x1108,0x1108,0x11F8,0x1108}},
  {0x6A21, 15, {0x1110,0x1110,0x17FC,0x1110,0xFC00,0x13F8,0x3208,0x3BF8,0x5608,0x53F8,0x9040,0x17FC,0x10A0,0x1110,0x1208,0x1406}},
  {0x6A59, 15, {0x1020,0x17A4,0x10A8,0x1292,0xF914,0x1208,0x35F4,0x3802,0x57F8,0x5208,0x9208,0x13F8,0x1208,0x1110,0x1FFE,0x1000}},
  {0x6B62, 15, {0x0100,0x0100,0x0100,0x0100,0x1100,0x1100,0x11F8,0x1100,0x1100,0x1100,0x1100,0x1100,0x1100,0x1100,0xFFFE,0x0000}},
  {0x6B65, 15, {0x0100,0x0100,0x11F8,0x1100,0x1100,0x1100,0xFFFE,0x0100,0x0100,0x1108,0x1110,0x2120,0x40C0,0x0300,0x1C00,0xE000}},
  {0x6C14, 15, {0x1000,0x1000,0x3FFC,0x2000,0x4FF0,0x8000,0x3FF0,0x0010,0x0010,0x0010,0x0010,0x0010,0x000A,0x000A,0x0006,0x0002}},
  {0x6C42, 15, {0x0120,0x0110,0x0100,0x7FFC,0x0100,0x2108,0x1110,0x09A0,0x0340,0x0520,0x0910,0x1108,0x6106,0x0100,0x0500,0x0200}},
  {0x6CD5, 15, {0x0040,0x2040,0x1040,0x1040,0x87FC,0x4040,0x4040,0x1040,0x1FFE,0x2040,0xE080,0x2100,0x2210,0x2408,0x2FFC,0x0404}},
  {0x6CE2, 15, {0x0020,0x2020,0x1020,0x13FE,0x8222,0x4224,0x4A20,0x0BFC,0x1284,0x1288,0xE248,0x2250,0x2220,0x2450,0x2488,0x0906}},
  {0x6D3B, 15, {0x0010,0x2078,0x13C0,0x1040,0x8040,0x47FE,0x4040,0x1040,0x1040,0x23F8,0xE208,0x2208,0x2208,0x2208,0x23F8,0x0208}},
  {0x6D41, 15, {0x0080,0x2040,0x17FE,0x1080,0x8110,0x4208,0x47FC,0x1004,0x1000,0x2248,0xE248,0x2248,0x2248,0x224A,0x244A,0x0846}},
  {0x6D88, 15, {0x0040,0x2248,0x1148,0x1150,0x8040,0x43F8,0x4A08,0x0A08,0x13F8,0x1208,0xE208,0x23F8,0x2208,0x2208,0x2228,0x0210}},
  {0x6DFB, 15, {0x0000,0x23FC,0x1040,0x1040,0x87FE,0x40A0,0x4110,0x1208,0x1446,0x2040,0xE048,0x2264,0x2252,0x2452,0x2140,0x0080}},
  {0x6E29, 15, {0x0000,0x23F8,0x1208,0x1208,0x83F8,0x4208,0x4208,0x13F8,0x1000,0x27FC,0xE4A4,0x24A4,0x24A4,0x24A4,0x2FFE,0x0000}},
  {0x6E90, 15, {0x0000,0x27FE,0x1420,0x1440,0x85FC,0x4504,0x45FC,0x1504,0x15FC,0x2524,0xE420,0x24A8,0x2924,0x2A22,0x30A0,0x0040}},
  {0x6F14, 15, {0x0080,0x2040,0x17FC,0x1404,0x8000,0x43F8,0x4040,0x13F8,0x1248,0x23F8,0xE248,0x23F8,0x2000,0x2110,0x2208,0x0404}},
  {0x7075, 15, {0x0000,0x3FF8,0x0008,0x0008,0x1FF8,0x0008,0x0008,0x3FF8,0x0100,0x1110,0x1110,0x22A0,0x0440,0x0820,0x3018,0xC006}},
  {0x7259, 15, {0x0000,0x3FFC,0x0040,0x0040,0x1040,0x1040,0x2040,0x3FFE,0x0140,0x0240,0x0440,0x0840,0x1040,0x6040,0x0140,0x0080}},
  {0x73AF, 15, {0x0000,0x0000,0xFDFE,0x1010,0x1010,0x1020,0x1020,0x7C68,0x10A4,0x1122,0x1222,0x1020,0x1C20,0xE020,0x4020,0x0020}},
  {0x73ED, 15, {0x0080,0x0080,0xF8BE,0x2288,0x2288,0x2288,0x2288,0xFABE,0x2288,0x2488,0x2088,0x3908,0xE108,0x423E,0x0400,0x0800}},
  {0x7403, 15, {0x0028,0x0024,0xFC24,0x1020,0x13FE,0x1020,0x1120,0x7CB2,0x10B4,0x1068,0x10A8,0x1124,0x1E22,0xE020,0x40A0,0x0040}},
  {0x751F, 15, {0x0100,0x1100,0x1100,0x1100,0x3FFC,0x2100,0x4100,0x8100,0x0100,0x3FF8,0x0100,0x0100,0x0100,0x0100,0xFFFE,0x0000}},
  {0x7535, 15, {0x0100,0x0100,0x0100,0x3FF8,0x2108,0x2108,0x2108,0x3FF8,0x2108,0x2108,0x2108,0x3FF8,0x210A,0x0102,0x0102,0x00FE}},
  {0x753B, 15, {0x0000,0xFFFE,0x0000,0x0000,0x4FE4,0x4924,0x4924,0x4FE4,0x4924,0x4924,0x4924,0x4FE4,0x4004,0x4004,0x7FFC,0x0004}},
  {0x754C, 15, {0x0000,0x1FF0,0x1110,0x1110,0x1FF0,0x1110,0x1110,0x1FF0,0x0280,0x0C60,0x3458,0xC446,0x0440,0x0840,0x0840,0x1040}},
  {0x767D, 15, {0x0100,0x0200,0x0400,0x3FF8,0x2008,0x2008,0x2008,0x2008,0x3FF8,0x2008,0x2008,0x2008,0x2008,0x2008,0x3FF8,0x2008}},
  {0x76D8, 15, {0x0200,0x0400,0x1FF0,0x1110,0x1090,0xFFFE,0x1010,0x1210,0x2150,0x4020,0x3FF8,0x2448,0x2448,0x2448,0xFFFE,0x0000}},
  {0x7801, 15, {0x0000,0x01F8,0xFC08,0x1008,0x1088,0x2088,0x3C88,0x64FE,0x6402,0xA402,0x2402,0x25FA,0x3C02,0x2402,0x2014,0x0008}},
  {0x786E, 15, {0x0040,0x0040,0xFC7C,0x1084,0x1108,0x22FE,0x3C92,0x6492,0x64FE,0xA492,0x2492,0x24FE,0x3C92,0x2512,0x210A,0x0204}},
  {0x793A, 15, {0x0000,0x3FF8,0x0000,0x0000,0x0000,0x0000,0xFFFE,0x0100,0x0100,0x1110,0x1108,0x2104,0x4102,0x8102,0x0500,0x0200}},
  {0x79D2, 15, {0x0820,0x1C20,0xF020,0x10A8,0x10A4,0xFCA2,0x1122,0x3120,0x3A24,0x5424,0x5428,0x9008,0x1010,0x1020,0x10C0,0x1300}},
  {0x79FB, 15, {0x0820,0x1C20,0xF07C,0x1084,0x1148,0xFC30,0x1020,0x3048,0x3990,0x543E,0x5442,0x91A4,0x1018,0x1010,0x1060,0x1180}},
  {0x7B26, 15, {0x1040,0x1040,0x3F7E,0x4890,0x8508,0x0810,0x0810,0x13FE,0x3010,0x5110,0x9090,0x1090,0x1010,0x1010,0x1050,0x1020}},
  {0x7B52, 15, {0x1040,0x1040,0x3F7E,0x2890,0x4508,0xBFF8,0x2008,0x2FE8,0x2008,0x27C8,0x2448,0x2448,0x27C8,0x2008,0x2028,0x2010}},
  {0x7B80, 15, {0x2040,0x3F7E,0x4890,0x8508,0x1000,0x0BF8,0x2008,0x27C8,0x2448,0x2448,0x27C8,0x2448,0x2448,0x27C8,0x2008,0x2018}},
  {0x7B97, 15, {0x2040,0x3E7E,0x4890,0x8000,0x3FF8,0x2008,0x3FF8,0x2008,0x3FF8,0x2008,0x3FF8,0x0820,0xFFFE,0x0820,0x1020,0x2020}},
  {0x7C89, 15, {0x1010,0x1050,0x9450,0x5450,0x5888,0x1088,0xFD04,0x32FA,0x3848,0x5448,0x5448,0x9048,0x1088,0x1088,0x1128,0x1210}},
  {0x7CFB, 15, {0x00F8,0x3F00,0x0400,0x0820,0x1040,0x3F80,0x0100,0x0610,0x1808,0x7FFC,0x0104,0x0920,0x1110,0x2108,0x4504,0x0200}},
  {0x7D20, 15, {0x0100,0x3FF8,0x0100,0x1FF0,0x0100,0xFFFE,0x0200,0x0420,0x1FC0,0x0180,0x0610,0x3FF8,0x0108,0x1120,0x2510,0x4208}},
  {0x7EA2, 15, {0x1000,0x1000,0x21FC,0x2420,0x4420,0xF820,0x1020,0x2020,0x4020,0xFC20,0x4020,0x0020,0x1C20,0xE020,0x43FE,0x0000}},
  {0x7EBF, 15, {0x1050,0x1048,0x2040,0x245C,0x45E0,0xF840,0x105E,0x23E0,0x4044,0xFC48,0x4030,0x0022,0x1C52,0xE08A,0x4306,0x0002}},
  {0x7EDF, 15, {0x1040,0x1020,0x2020,0x23FE,0x4840,0xF888,0x1104,0x23FE,0x4092,0xF890,0x4090,0x0090,0x1912,0xE112,0x420E,0x0400}},
  {0x7EFF, 15, {0x1000,0x11F8,0x2008,0x2008,0x49F8,0xF808,0x1008,0x23FE,0x4020,0xFA22,0x4174,0x00A8,0x1924,0xE222,0x40A0,0x0040}},
  {0x7F57, 15, {0x0000,0x3FF8,0x2448,0x2448,0x2448,0x3FF8,0x0200,0x0400,0x0FF0,0x1010,0x6820,0x0440,0x0280,0x0300,0x1C00,0xE000}},
  {0x7F6E, 15, {0x7FFC,0x4444,0x4444,0x7FFC,0x0100,0xFFFE,0x0200,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x1010,0xFFFE}},
  {0x80CC, 15, {0x0480,0x0498,0x7CE0,0x0484,0x1C84,0xE47C,0x4000,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x1010,0x1010,0x1050,0x1020}},
  {0x81EA, 15, {0x0100,0x0200,0x0400,0x1FF0,0x1010,0x1010,0x1010,0x1FF0,0x1010,0x1010,0x1FF0,0x1010,0x1010,0x1010,0x1FF0,0x1010}},
  {0x81F3, 15, {0x0000,0x7FFC,0x0200,0x0400,0x0820,0x1010,0x3FF8,0x0008,0x0100,0x0100,0x3FF8,0x0100,0x0100,0x0100,0xFFFE,0x0000}},
  {0x8272, 15, {0x0800,0x0800,0x1FE0,0x2020,0x4040,0xBFF8,0x2108,0x2108,0x2108,0x3FF8,0x2000,0x2002,0x2002,0x2002,0x1FFE,0x0000}},
  {0x82F1, 15, {0x0820,0x0820,0xFFFE,0x0820,0x0100,0x0100,0x1FF0,0x1110,0x1110,0x1110,0xFFFE,0x0280,0x0440,0x0820,0x3018,0xC006}},
  {0x84DD, 15, {0x0820,0x0820,0xFFFE,0x0820,0x0480,0x2480,0x24FC,0x24A0,0x2510,0x0000,0x3FF8,0x2448,0x2448,0x2448,0xFFFE,0x0000}},
  {0x8868, 15, {0x0100,0x0100,0x7FFC,0x0100,0x0100,0x3FF8,0x0100,0x0100,0xFFFE,0x0500,0x0888,0x1850,0x2820,0xC918,0x0A06,0x0C00}},
  {0x897F, 15, {0x0000,0xFFFE,0x0440,0x0440,0x0440,0x3FF8,0x2448,0x2448,0x2448,0x2448,0x2838,0x3008,0x2008,0x2008,0x3FF8,0x2008}},
  {0x89D2, 15, {0x0800,0x0800,0x1FE0,0x2020,0x4040,0xBFF8,0x2108,0x2108,0x3FF8,0x2108,0x2108,0x3FF8,0x2108,0x4108,0x4128,0x8010}},
  {0x89E6, 15, {0x2020,0x2020,0x7820,0x49FC,0x9124,0x7D24,0x5524,0x5524,0x7DFC,0x5524,0x5420,0x7C28,0x5424,0x57FE,0x4502,0x8C00}},
  {0x8A00, 15, {0x0200,0x0100,0xFFFE,0x0000,0x0000,0x3FF8,0x0000,0x0000,0x3FF8,0x0000,0x0000,0x3FF8,0x2008,0x2008,0x3FF8,0x2008}},
  {0x8BA1, 15, {0x0040,0x2040,0x1040,0x1040,0x0040,0x0040,0xF7FE,0x1040,0x1040,0x1040,0x1040,0x1040,0x1440,0x1840,0x1040,0x0040}},
  {0x8BBE, 15, {0x0000,0x21F0,0x1110,0x1110,0x0110,0x020E,0xF400,0x13F8,0x1108,0x1110,0x1090,0x14A0,0x1840,0x10A0,0x0318,0x0C06}},
  {0x8BED, 15, {0x0000,0x47FC,0x2040,0x2040,0x03F8,0x0088,0xE088,0x27FE,0x2000,0x2000,0x23F8,0x2208,0x2A08,0x3208,0x23F8,0x0208}},
  {0x8BF7, 15, {0x0040,0x4040,0x27FC,0x2040,0x03F8,0x0040,0xE7FE,0x2000,0x23F8,0x2208,0x23F8,0x2208,0x2BF8,0x3208,0x2228,0x0210}},
  {0x8C31, 15, {0x0208,0x4110,0x27FC,0x20A0,0x04A4,0x02A8,0xEFFE,0x2000,0x23F8,0x2208,0x2208,0x23F8,0x2A08,0x3208,0x23F8,0x0208}},
  {0x8D70, 15, {0x0100,0x0100,0x0100,0x3FF8,0x0100,0x0100,0xFFFE,0x0100,0x0100,0x1100,0x11F8,0x1100,0x1100,0x2900,0x47FE,0x8000}},
  {0x8FDE, 15, {0x0040,0x2040,0x17FE,0x1080,0x00A0,0x0120,0xF3FC,0x1020,0x1020,0x1020,0x17FE,0x1020,0x1020,0x2820,0x47FE,0x0000}},
  {0x9009, 15, {0x0040,0x2240,0x1240,0x13F8,0x0440,0x0040,0xF7FC,0x1120,0x1120,0x1120,0x1224,0x1224,0x141C,0x2800,0x47FE,0x0000}},
  {0x901F, 15, {0x0040,0x2040,0x17FC,0x1040,0x03F8,0x0248,0xF248,0x13F8,0x10E0,0x1150,0x1248,0x1444,0x1040,0x2800,0x47FE,0x0000}},
  {0x9065, 15, {0x003C,0x23C0,0x1004,0x1244,0x0128,0x01FC,0xF220,0x1020,0x13FE,0x1020,0x1124,0x1124,0x1124,0x11FC,0x2800,0x47FE}},
  {0x9192, 15, {0x0000,0xFE7C,0x2844,0x287C,0xFE44,0xAA7C,0xAA10,0xAA50,0xAE7C,0xC290,0x8210,0xFE7C,0x8210,0x8210,0xFEFE,0x8200}},
  {0x949F, 15, {0x1020,0x1020,0x3C20,0x2020,0x41FC,0xBD24,0x1124,0x1124,0xFD24,0x11FC,0x1124,0x1020,0x1420,0x1820,0x1020,0x0020}},
  {0x952E, 15, {0x2010,0x2010,0x3B7C,0x2114,0x41FE,0x7A14,0xA27C,0x2710,0xF97C,0x2510,0x25FE,0x2210,0x2A10,0x3500,0x28FE,0x0000}},
  {0x95ED, 15, {0x2000,0x17FC,0x0004,0x4084,0x4084,0x5FF4,0x4084,0x4184,0x4284,0x4484,0x4884,0x5084,0x4284,0x4104,0x4014,0x4008}},
  {0x95F4, 15, {0x2000,0x13FC,0x1004,0x4004,0x47C4,0x4444,0x4444,0x4444,0x47C4,0x4444,0x4444,0x4444,0x47C4,0x4004,0x4014,0x4008}},
  {0x95F9, 15, {0x2000,0x17FC,0x0004,0x4204,0x4104,0x5FF4,0x4104,0x4104,0x4FE4,0x4924,0x4924,0x49A4,0x4944,0x4104,0x4114,0x4008}},
  {0x9633, 15, {0x0000,0x7C00,0x45FC,0x4904,0x4904,0x5104,0x4904,0x4904,0x45FC,0x4504,0x4504,0x6904,0x5104,0x4104,0x41FC,0x4104}},
  {0x963B, 15, {0x0000,0x7DF8,0x4508,0x4908,0x4908,0x51F8,0x4908,0x4908,0x4508,0x45F8,0x4508,0x6908,0x5108,0x4108,0x47FE,0x4000}},
  {0x963F, 15, {0x0000,0x7DFE,0x4408,0x4808,0x49E8,0x5128,0x4928,0x4928,0x4528,0x4528,0x45E8,0x6928,0x5008,0x4008,0x4028,0x4010}},
  {0x9650, 15, {0x0000,0x7BF8,0x4A08,0x5208,0x53F8,0x6208,0x5208,0x4BF8,0x4A44,0x4A48,0x6A30,0x5220,0x4210,0x4288,0x4306,0x4200}},
  {0x9752, 15, {0x0100,0x0100,0x7FFC,0x0100,0x3FF8,0x0100,0xFFFE,0x0000,0x1FF0,0x1010,0x1FF0,0x1010,0x1FF0,0x1010,0x1050,0x1020}},
  {0x9759, 15, {0x1040,0x1040,0xFE78,0x1088,0x7C10,0x11FC,0xFE24,0x0024,0x7DFE,0x4424,0x7C24,0x45FC,0x7C24,0x4420,0x54A0,0x4840}},
  {0x9762, 15, {0x0000,0xFFFE,0x0200,0x0200,0x0400,0x3FF8,0x2448,0x2448,0x27C8,0x2448,0x2448,0x27C8,0x2448,0x2448,0x3FF8,0x2008}},
  {0x97F3, 15, {0x0200,0x0100,0x3FF8,0x0000,0x0820,0x0440,0xFFFE,0x0000,0x1FF0,0x1010,0x1010,0x1FF0,0x1010,0x1010,0x1FF0,0x1010}},
  {0x9879, 15, {0x0000,0x01FE,0x0020,0xFC40,0x11FC,0x1104,0x1124,0x1124,0x1124,0x1124,0x1124,0x1D44,0xE050,0x4088,0x0104,0x0202}},
  {0x9891, 15, {0x1000,0x11FE,0x5020,0x5C40,0x51FC,0x5104,0xFF24,0x0124,0x1124,0x5524,0x5524,0x5544,0x8450,0x0888,0x3104,0xC202}},
  {0x989C, 15, {0x1000,0x08FE,0x7F10,0x2220,0x147C,0x7F44,0x4454,0x4854,0x5254,0x4454,0x4854,0x5154,0x4228,0x4424,0x8842,0x3082}},
  {0x98CE, 15, {0x0000,0x3FF0,0x2010,0x2010,0x2850,0x2450,0x2290,0x2290,0x2110,0x2110,0x2290,0x2292,0x244A,0x484A,0x4006,0x8002}},
  {0x98DF, 15, {0x0100,0x0280,0x0440,0x0A20,0x3118,0xDFF6,0x1010,0x1FF0,0x1010,0x1FF0,0x1008,0x1190,0x1060,0x1210,0x1408,0x1804}},
  {0x9EC4, 15, {0x0440,0x0440,0x3FF8,0x0440,0x0440,0xFFFE,0x0100,0x1FF0,0x1110,0x1FF0,0x1110,0x1FF0,0x0000,0x0820,0x1010,0x600C}},
  {0x9F20, 15, {0x0600,0x38F8,0x2008,0x3EF8,0x2008,0x2008,0x3FF8,0x0000,0x2948,0x2528,0x2108,0x2948,0x252A,0x210A,0x2D66,0x3182}},
  {0xFB58, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0400,0x0400,0xF800,0x0000,0x1400,0x0000,0x0800,0x0000}},
  {0xFB59, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0400,0x0400,0xFF00,0x0000,0x1400,0x0000,0x0800,0x0000}},
  {0xFB7C, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x7000,0x0C00,0xFC00,0x0000,0x2800,0x0000,0x1000,0x0000}},
  {0xFB8A, 15, {0x0000,0x0000,0x0000,0x0800,0x0000,0x1400,0x0000,0x0000,0x0400,0x0200,0x0200,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFB8F, 15, {0x0000,0x0000,0x0000,0x0400,0x0800,0x1000,0x2000,0x4000,0x3C00,0x8200,0x7F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFB90, 15, {0x0000,0x0000,0x0000,0x0400,0x0800,0x1000,0x2000,0x4000,0x3C00,0x0200,0xFE00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFB91, 15, {0x0000,0x0000,0x0000,0x0400,0x0800,0x1000,0x2000,0x4000,0x3C00,0x0200,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFB93, 15, {0x0000,0x0800,0x1000,0x2400,0x4800,0x1000,0x2000,0x4000,0x3C00,0x8200,0x7F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFB95, 15, {0x0000,0x0800,0x1000,0x2400,0x4800,0x1000,0x2000,0x4000,0x3C00,0x0200,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFBFC, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x4A00,0x4800,0x4400,0x4200,0x4200,0x3C00,0x0000}},
  {0xFBFD, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x4300,0x4400,0x4200,0x4200,0x3C00,0x0000}},
  {0xFBFE, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0800,0x0400,0xF800,0x0000,0x2800,0x0000,0x0000,0x0000}},
  {0xFBFF, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0800,0x0400,0xFB00,0x0000,0x2800,0x0000,0x0000,0x0000}},
  {0xFE80, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1C00,0x2000,0x3C00,0x1000,0x2000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE81, 15, {0x0000,0x0100,0x3E00,0x4000,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE83, 8, {0x1800,0x2000,0x1800,0x2000,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE84, 8, {0x3000,0x4000,0x3000,0x4000,0x2000,0x2000,0x2000,0x2000,0x2000,0x2000,0x1F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE86, 8, {0x0000,0x0000,0x0C00,0x1000,0x0C00,0x1000,0x0000,0x0C00,0x1200,0x1200,0x1F00,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFE87, 8, {0x0000,0x0000,0x0000,0x0000,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0000,0x0C00,0x1000,0x0C00,0x1000}},
  {0xFE8B, 8, {0x0000,0x0000,0x0000,0x0C00,0x1000,0x0C00,0x1000,0x0000,0x0400,0x0400,0xF800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE8D, 8, {0x0000,0x0000,0x0000,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE8E, 8, {0x0000,0x0000,0x0000,0x2000,0x2000,0x2000,0x2000,0x2000,0x2000,0x2000,0x1F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE8F, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x2200,0x4200,0x3C00,0x0000,0x0000,0x0800,0x0000,0x0000}},
  {0xFE90, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x2200,0x4200,0x3F00,0x0000,0x0000,0x0800,0x0000,0x0000}},
  {0xFE91, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0400,0x0400,0xFC00,0x0000,0x0000,0x1000,0x0000,0x0000}},
  {0xFE92, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0400,0x0400,0xFF00,0x0000,0x0000,0x1000,0x0000,0x0000}},
  {0xFE93, 8, {0x0000,0x0000,0x0000,0x0000,0x2400,0x0000,0x1000,0x1800,0x2400,0x2400,0x3C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE94, 8, {0x0000,0x0000,0x0000,0x1200,0x0000,0x0400,0x0C00,0x1400,0x2400,0x3C00,0x0700,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE95, 8, {0x0000,0x0000,0x0000,0x0000,0x1400,0x0000,0x0000,0x0400,0x2200,0x4200,0x3C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE96, 8, {0x0000,0x0000,0x0000,0x0000,0x1400,0x0000,0x0000,0x0400,0x2200,0x4200,0x3F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE97, 8, {0x0000,0x0000,0x0000,0x0000,0x2800,0x0000,0x0000,0x0800,0x0400,0x0400,0xF800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE98, 8, {0x0000,0x0000,0x0000,0x0000,0x2800,0x0000,0x0000,0x0800,0x0400,0x0400,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE99, 8, {0x0000,0x0000,0x1000,0x0000,0x2400,0x0000,0x0000,0x0400,0x2200,0x4200,0x3C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE9B, 15, {0x0000,0x0000,0x2000,0x0000,0x4800,0x0000,0x0000,0x0800,0x0400,0x0400,0xF800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFE9E, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x1400,0x2300,0x4000,0x4800,0x4000,0x2100,0x1E00}},
  {0xFE9F, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x3800,0x0600,0xFE00,0x0000,0x1000,0x0000,0x0000,0x0000}},
  {0xFEA0, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x3800,0x0600,0xFF00,0x0000,0x1000,0x0000,0x0000,0x0000}},
  {0xFEA1, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x7E00,0x1000,0x2000,0x4000,0x4000,0x4000,0x2200,0x1C00}},
  {0xFEA3, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x7000,0x0C00,0xFC00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEA4, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x7000,0x0C00,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEA7, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x2000,0x0000,0x0000,0x7000,0x0C00,0xFC00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEA8, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x2000,0x0000,0x0000,0x7000,0x0C00,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEA9, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0400,0x0200,0x4200,0x7C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEAA, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0400,0x0200,0x4200,0x7F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEAD, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x0200,0x0200,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFEAE, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x0200,0x0300,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFEAF, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x0400,0x0200,0x0200,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFEB0, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x0400,0x0200,0x0300,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFEB1, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0100,0x1500,0x1500,0x5E00,0x4800,0x4800,0x3000,0x0000,0x0000}},
  {0xFEB2, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0100,0x1500,0x1500,0x5F00,0x4800,0x4800,0x3000,0x0000,0x0000}},
  {0xFEB3, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0200,0x2A00,0x2A00,0xFC00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEB4, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0200,0x2A00,0x2A00,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEB5, 15, {0x0000,0x0000,0x0000,0x0800,0x0000,0x1200,0x0000,0x0000,0x0100,0x1500,0x1500,0x5E00,0x4800,0x4800,0x3000,0x0000}},
  {0xFEB6, 8, {0x0000,0x0000,0x0000,0x0800,0x0000,0x1200,0x0000,0x0100,0x1500,0x1500,0x5F00,0x4800,0x4800,0x3000,0x0000,0x0000}},
  {0xFEB7, 8, {0x0000,0x0000,0x0000,0x1000,0x0000,0x2400,0x0000,0x0200,0x2A00,0x2A00,0xFC00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEB8, 8, {0x0000,0x0000,0x0000,0x1000,0x0000,0x2400,0x0000,0x0200,0x2A00,0x2A00,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEBA, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0600,0x1900,0x4F00,0x4800,0x4800,0x3000,0x0000,0x0000}},
  {0xFEBB, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0C00,0x5200,0xFC00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEBC, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0C00,0x5200,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEBD, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x0000,0x0000,0x0600,0x1900,0x4E00,0x4800,0x4800,0x3000,0x0000,0x0000}},
  {0xFEBE, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x0000,0x0000,0x0600,0x1900,0x4F00,0x4800,0x4800,0x3000,0x0000,0x0000}},
  {0xFEBF, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0000,0x0000,0x0C00,0x5200,0xFC00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC0, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0000,0x0000,0x0C00,0x5200,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC1, 8, {0x0000,0x0000,0x0000,0x2000,0x2000,0x2000,0x2000,0x2C00,0x3200,0x2200,0x7C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC2, 8, {0x0000,0x0000,0x0000,0x2000,0x2000,0x2000,0x2000,0x2C00,0x3200,0x2200,0x7F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC3, 8, {0x0000,0x0000,0x0000,0x2000,0x2000,0x2000,0x2000,0x2C00,0x3200,0x2200,0xFC00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC4, 8, {0x0000,0x0000,0x0000,0x2000,0x2000,0x2000,0x2000,0x2C00,0x3200,0x2200,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC5, 8, {0x0000,0x0000,0x0000,0x2000,0x2400,0x2000,0x2000,0x2C00,0x3200,0x2200,0x7C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC8, 8, {0x0000,0x0000,0x0000,0x2000,0x2400,0x2000,0x2000,0x2C00,0x3200,0x2200,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEC9, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1800,0x2400,0x2000,0x1C00,0x2000,0x4000,0x4000,0x4200,0x3C00}},
  {0xFECA, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x3000,0x3000,0x1F00,0x2000,0x4000,0x4000,0x4200,0x3C00}},
  {0xFECB, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1800,0x2400,0x2000,0xFE00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFECC, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1800,0x1800,0x0800,0xF700,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFECD, 15, {0x0000,0x0000,0x0000,0x0000,0x0800,0x0000,0x0000,0x1800,0x2400,0x2000,0x1C00,0x2000,0x4000,0x4000,0x4200,0x3C00}},
  {0xFECF, 15, {0x0000,0x0000,0x0000,0x0000,0x0800,0x0000,0x0000,0x1800,0x2400,0x2000,0xFE00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFED0, 8, {0x0000,0x0000,0x0000,0x0000,0x0800,0x0000,0x0000,0x1800,0x1800,0x0800,0xF700,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFED1, 8, {0x0000,0x0000,0x0000,0x0800,0x0000,0x0600,0x0A00,0x0600,0x4200,0x4200,0x3C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFED2, 8, {0x0000,0x0000,0x0000,0x0800,0x0000,0x0600,0x0A00,0x0600,0x4200,0x4200,0x3F00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFED3, 8, {0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x3800,0x2400,0x1400,0x0C00,0xF800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFED4, 8, {0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x3800,0x2400,0x1400,0x0C00,0xFB00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFED5, 8, {0x0000,0x0000,0x0000,0x0000,0x2400,0x0000,0x0000,0x1C00,0x1200,0x0A00,0x2600,0x4200,0x4400,0x3800,0x0000,0x0000}},
  {0xFED6, 8, {0x0000,0x0000,0x0000,0x0000,0x2400,0x0000,0x0000,0x1C00,0x1200,0x0A00,0x2700,0x4200,0x4400,0x3800,0x0000,0x0000}},
  {0xFED7, 8, {0x0000,0x0000,0x0000,0x4800,0x0000,0x0000,0x3800,0x2400,0x1400,0x0C00,0xF800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFED8, 8, {0x0000,0x0000,0x0000,0x4800,0x0000,0x0000,0x3800,0x2400,0x1400,0x0C00,0xFB00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEDB, 8, {0x0000,0x0000,0x0000,0x0400,0x0800,0x1000,0x2000,0x4000,0x3C00,0x0200,0xFE00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEDC, 8, {0x0000,0x0000,0x0000,0x0400,0x0800,0x1000,0x2000,0x4000,0x3C00,0x0200,0xFF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEDD, 8, {0x0000,0x0000,0x0000,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x2200,0x4200,0x4200,0x4400,0x3C00,0x0000,0x0000}},
  {0xFEDE, 8, {0x0000,0x0000,0x0000,0x0200,0x0200,0x0200,0x0200,0x0200,0x0200,0x2300,0x4200,0x4200,0x4400,0x3C00,0x0000,0x0000}},
  {0xFEDF, 8, {0x0000,0x0000,0x0000,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0xF800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEE0, 8, {0x0000,0x0000,0x0000,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0x0400,0xFB00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEE1, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1C00,0x0600,0x1E00,0x2000,0x2000,0x2000,0x2000,0x2000}},
  {0xFEE2, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1C00,0x0600,0x1F00,0x2000,0x2000,0x2000,0x2000,0x2000}},
  {0xFEE3, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x1400,0x3200,0xEE00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEE4, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x1400,0x3200,0xEF00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEE5, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x0400,0x2200,0x4200,0x4200,0x4400,0x3800,0x0000,0x0000}},
  {0xFEE6, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x0400,0x2200,0x4300,0x4200,0x4400,0x3800,0x0000,0x0000}},
  {0xFEE7, 8, {0x0000,0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x0800,0x0400,0x0400,0xF800,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEE8, 8, {0x0000,0x0000,0x0000,0x0000,0x1000,0x0000,0x0000,0x0800,0x0400,0x0400,0xFB00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEE9, 15, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1000,0x1800,0x2400,0x2400,0x3C00,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEEA, 8, {0x0000,0x0000,0x0000,0x0000,0x0400,0x0400,0x0C00,0x1400,0x2400,0x3C00,0x0700,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEEB, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x1000,0x0800,0x3C00,0x2A00,0x3A00,0xF600,0x0000,0x0000,0x0000,0x0000,0x0000}},
  {0xFEEC, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0C00,0x1400,0x1400,0xFF00,0x1400,0x0C00,0x0000,0x0000,0x0000}},
  {0xFEED, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0C00,0x1200,0x1200,0x1E00,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFEEE, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0C00,0x1200,0x1200,0x1F00,0x0200,0x0400,0x4800,0x3000,0x0000}},
  {0xFEF1, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0400,0x4A00,0x4800,0x4400,0x4200,0x3C00,0x0000,0x2800}},
  {0xFEF2, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x4300,0x4400,0x4200,0x3C00,0x0000,0x2800}},
  {0xFEF3, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0800,0x0400,0xF800,0x0000,0x2800,0x0000,0x0000,0x0000}},
  {0xFEF4, 8, {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0800,0x0800,0x0400,0xFB00,0x0000,0x2800,0x0000,0x0000,0x0000}},
  {0xFEF7, 8, {0x0000,0x0000,0x3000,0x4200,0x3200,0x4200,0x1200,0x0A00,0x0400,0x0C00,0x1400,0x1C00,0x0000,0x0000,0x0000,0x0000}},
  {0xFEF9, 8, {0x0000,0x0000,0x0200,0x0200,0x2200,0x1200,0x0A00,0x0400,0x0C00,0x1400,0x1C00,0x0000,0x0C00,0x1000,0x0C00,0x1000}},
  {0xFEFB, 8, {0x0000,0x0000,0x0000,0x0200,0x0200,0x2200,0x1200,0x0A00,0x0400,0x0C00,0x1400,0x1C00,0x0000,0x0000,0x0000,0x0000}},
  {0xFEFC, 8, {0x0000,0x0000,0x0000,0x0200,0x0200,0x2200,0x1200,0x0A00,0x0E00,0x0A00,0x1300,0x6000,0x0000,0x0000,0x0000,0x0000}},
};

// Compact 5x8 Latin-Extended diacritic glyphs (FR, DE, IT, ES, PL)
struct UiLatinExtGlyph5x8 {
  uint16_t cp;
  uint8_t cols[5];
};
const uint8_t UI_LATIN_EXT_COUNT = 31;
const UiLatinExtGlyph5x8 UI_LATIN_EXT_5X8[UI_LATIN_EXT_COUNT] PROGMEM = {
  {0x00A1, {0x00,0x00,0xFA,0x00,0x00}},
  {0x00C0, {0xF8,0x25,0x26,0x24,0xF8}},
  {0x00C1, {0xF8,0x24,0x26,0x25,0xF8}},
  {0x00C9, {0xFC,0x94,0x96,0x95,0x84}},
  {0x00D3, {0x78,0x84,0x86,0x85,0x78}},
  {0x00DC, {0x7C,0x81,0x80,0x81,0x7C}},
  {0x00DF, {0xFC,0x02,0x22,0x52,0x8C}},
  {0x00E0, {0x40,0xA9,0xAA,0xA8,0xF0}},
  {0x00E1, {0x40,0xA8,0xAA,0xA9,0xF0}},
  {0x00E4, {0x40,0xAA,0xA8,0xAA,0xF0}},
  {0x00E7, {0x38,0x44,0xC4,0xC4,0x28}},
  {0x00E8, {0x70,0xA9,0xAA,0xA8,0x30}},
  {0x00E9, {0x70,0xA8,0xAA,0xA9,0x30}},
  {0x00ED, {0x00,0x88,0xFA,0x81,0x00}},
  {0x00F1, {0xF8,0x12,0x09,0x0A,0xF1}},
  {0x00F3, {0x70,0x88,0x8A,0x89,0x70}},
  {0x00F4, {0x70,0x8A,0x89,0x8A,0x70}},
  {0x00F6, {0x70,0x8A,0x88,0x8A,0x70}},
  {0x00FC, {0x78,0x82,0x80,0x42,0xF8}},
  {0x0104, {0x7C,0x12,0x11,0x12,0xFC}},
  {0x0105, {0x20,0x54,0x54,0x54,0xF8}},
  {0x0107, {0x70,0x88,0x8A,0x89,0x50}},
  {0x0119, {0x38,0x54,0x54,0xD4,0x98}},
  {0x0141, {0x20,0xFC,0x88,0x84,0x80}},
  {0x0142, {0x20,0xFE,0x88,0x84,0x00}},
  {0x0144, {0xF8,0x10,0x0A,0x09,0xF0}},
  {0x015A, {0x48,0x94,0x96,0x95,0x64}},
  {0x015B, {0x90,0xA8,0xAA,0xA9,0x48}},
  {0x017A, {0x88,0xC8,0xAA,0x99,0x88}},
  {0x017B, {0x84,0xC4,0xA5,0x94,0x84}},
  {0x017C, {0x88,0xC8,0xAA,0x98,0x88}},
};

const char* MENU_LABELS_ZH[9] = { "\xE6\x97\xA5\xE5\x8E\x86", "\xE8\xAE\xA1\xE7\xAE\x97\xE5\x99\xA8", "\xE6\x97\xB6\xE9\x92\x9F", "GPS", "\xE7\xBA\xA2\xE5\xA4\x96\xE9\x81\xA5\xE6\x8E\xA7", "\xE8\xAE\xA1\xE6\xAD\xA5\xE5\x99\xA8", "\xE5\x80\xBE\xE8\xA7\x92\xE4\xBB\xAA", "\xE5\x9C\xB0\xE7\x90\x83/\xE5\x8D\xAB\xE6\x98\x9F", "\xE8\xAE\xBE\xE7\xBD\xAE" };
const char* MENU_LABELS_PAGE2_ZH[9] = { "Wi-Fi\xE8\xBF\x9E\xE6\x8E\xA5", "Wi-Fi\xE5\x88\x97\xE8\xA1\xA8", "Wi-Fi\xE5\x88\x86\xE6\x9E\x90", "Wi-Fi\xE4\xBF\xA1\xE6\x81\xAF", "Wi-Fi\xE5\xB9\xB2\xE6\x89\xB0", "\xE4\xB8\xBB\xE6\x9C\xBA\xE6\x89\xAB\xE6\x8F\x8F", "\xE8\x93\x9D\xE7\x89\x99\xE6\x89\xAB\xE6\x8F\x8F", "\xE9\x9F\xB3\xE9\xA2\x91\xE9\xA2\x91\xE8\xB0\xB1", "\xE4\xBF\xA1\xE5\x8F\xB7\xE5\x8F\x91\xE7\x94\x9F" };
const char* MENU_LABELS_PAGE3_ZH[9] = { "ASCII\xE8\xA1\xA8", "\xE5\x85\x83\xE7\xB4\xA0\xE5\x91\xA8\xE6\x9C\x9F", "\xE9\xA3\x9F\xE5\x93\x81\xE6\xB7\xBB\xE5\x8A\xA0", "\xE6\xB8\xA9\xE5\xBA\xA6\xE4\xBC\xA0\xE6\x84\x9F", "\xE5\x8A\xA0\xE9\x80\x9F\xE5\xBA\xA6\xE8\xAE\xA1", "\xE5\xA4\xAA\xE9\x98\xB3\xE6\xB4\xBB\xE5\x8A\xA8", "\xE5\xA4\xA9\xE6\xB0\x94", "\xE7\xB3\xBB\xE7\xBB\x9F\xE4\xBF\xA1\xE6\x81\xAF", "\xE5\x85\xB3\xE4\xBA\x8E" };
const char* MENU_LABELS_PAGE4_ZH[9] = { "\xE9\x97\xB9\xE9\x92\x9F", "\xE7\xA7\x92\xE8\xA1\xA8", "\xE5\x80\x92\xE8\xAE\xA1\xE6\x97\xB6", "\xE6\x89\x8B\xE7\x94\xB5\xE7\xAD\x92", "SOS\xE6\xB1\x82\xE6\x95\x91", "\xE6\x91\xA9\xE6\x96\xAF\xE7\x94\xB5\xE7\xA0\x81", "Test watch", "\xE7\x94\xBB\xE6\x9D\xBF", "\xE6\x8C\xAF\xE5\x8A\xA8\xE9\xA2\x91\xE8\xB0\xB1" };
const char* MENU_LABELS_PAGE5_ZH[9] = { "\xE8\x93\x9D\xE7\x89\x99\xE9\x94\xAE\xE7\x9B\x98", "\xE8\x93\x9D\xE7\x89\x99\xE9\xBC\xA0\xE6\xA0\x87", "\xE6\xBC\x94\xE7\xA4\xBA\xE9\x81\xA5\xE6\x8E\xA7", "\xE9\xA2\x9C\xE8\x89\xB2\xE8\xA1\xA8", "\xE7\x94\xB5\xE9\x98\xBB\xE8\x89\xB2\xE7\x8E\xAF", "\xE5\x88\x86\xE5\x8E\x8B\xE8\xAE\xA1\xE7\xAE\x97", "\xE9\x9F\xB3\xE7\xAC\xA6\xE8\xA1\xA8", "\xE8\xB5\xB0\xE7\xBA\xBF\xE5\xAE\xBD\xE5\xBA\xA6", "Wi-Fi SDR" };
const char* MENU_LABELS_PAGE6_ZH[9] = { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "DTMF table", "DTMF decoder", "Morze decoder", "Standard Model" };
const char* MENU_LABELS_PAGE7_ZH[9] = { "Chess", "Checkers", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "\xE4\xBF\x84\xE7\xBD\x97\xE6\x96\xAF\xE6\x96\xB9\xE5\x9D\x97", "Wastelad", "Atomic Command" };
const char* MENU_LABELS_PAGE8_ZH[9] = { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" };
const char* MENU_LABELS_AR[9] = { "\xEF\xBB\xA2\xEF\xBB\xB3\xEF\xBB\xAE\xEF\xBB\x98\xEF\xBA\x98\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBA\x92\xEF\xBA\xB3\xEF\xBA\x8E\xEF\xBA\xA3", "\xEF\xBA\x94\xEF\xBB\x8B\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBB\x9F\xEF\xBA\x8D", "GPS", "IR \xEF\xBA\x95\xEF\xBB\xAE\xEF\xBB\xA4\xEF\xBB\xB3\xEF\xBA\xAD", "\xEF\xBA\x95\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x84\xEF\xBA\xA8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\xA5\xEF\xBA\x8D\xEF\xBA\xB0\xEF\xBB\xB4\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xBD\xEF\xBA\xAD\xEF\xBB\xB7\xEF\xBA\x8D", "\xEF\xBA\x95\xEF\xBA\x8D\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\x8B\xEF\xBB\xB9\xEF\xBA\x8D" };
const char* MENU_LABELS_PAGE2_AR[9] = { "Wi-Fi \xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBA\xBC\xEF\xBA\x97\xEF\xBA\x8D", "Wi-Fi \xEF\xBA\x94\xEF\xBB\xA4\xEF\xBA\x8B\xEF\xBA\x8E\xEF\xBB\x97", "Wi-Fi \xEF\xBB\x9E\xEF\xBB\xB4\xEF\xBB\xA0\xEF\xBA\xA4\xEF\xBA\x97", "\xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA3\xEF\xBB\xAE\xEF\xBB\xA0\xEF\xBB\x8C\xEF\xBB\xA3", "\xEF\xBA\xB6\xEF\xBB\xB3\xEF\xBB\xAE\xEF\xBA\xB8\xEF\xBA\x97", "\xEF\xBA\x94\xEF\xBB\x9C\xEF\xBA\x92\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xBA\xEF\xBA\xA4\xEF\xBB\x93", "BT \xEF\xBA\xBA\xEF\xBA\xA4\xEF\xBB\x93", "\xEF\xBA\x95\xEF\xBB\xAE\xEF\xBA\xBC\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\x92\xEF\xBB\xB4\xEF\xBB\x83", "\xEF\xBA\x95\xEF\xBB\xAE\xEF\xBA\xBB \xEF\xBA\xAA\xEF\xBB\x9F\xEF\xBB\xAE\xEF\xBB\xA3" };
const char* MENU_LABELS_PAGE3_AR[9] = { "ASCII \xEF\xBB\x9D\xEF\xBB\xAD\xEF\xBA\xAA\xEF\xBA\x9F", "\xEF\xBA\xAE\xEF\xBA\xBB\xEF\xBA\x8E\xEF\xBB\xA8\xEF\xBB\x8C\xEF\xBB\x9F\xEF\xBA\x8D", "E \xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\x93\xEF\xBA\x8E\xEF\xBA\xBF\xEF\xBA\x87", "\xEF\xBA\x93\xEF\xBA\xAD\xEF\xBA\x8D\xEF\xBA\xAE\xEF\xBA\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x89\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBA\x98\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xB2\xEF\xBB\x98\xEF\xBB\x84\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\xA1\xEF\xBA\x8E\xEF\xBB\x88\xEF\xBB\xA8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x9D\xEF\xBB\xAE\xEF\xBA\xA3" };
const char* MENU_LABELS_PAGE4_AR[9] = { "\xEF\xBB\xAA\xEF\xBA\x92\xEF\xBB\xA8\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x91\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xB3\xEF\xBA\x87 \xEF\xBA\x94\xEF\xBB\x8B\xEF\xBA\x8E\xEF\xBA\xB3", "\xEF\xBA\x96\xEF\xBB\x97\xEF\xBA\x86\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xA1\xEF\xBA\x8E\xEF\xBA\x92\xEF\xBA\xBC\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "SOS \xEF\xBA\x80\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\xA7", "\xEF\xBA\xB1\xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBB\xA3", "Test watch", "\xEF\xBB\xA2\xEF\xBA\xB3\xEF\xBA\xAE\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xAF\xEF\xBA\x8D\xEF\xBA\xB0\xEF\xBA\x98\xEF\xBB\xAB\xEF\xBB\xBB\xEF\xBA\x8D \xEF\xBB\x92\xEF\xBB\xB4\xEF\xBB\x83" };
const char* MENU_LABELS_PAGE5_AR[9] = { "BT \xEF\xBA\x94\xEF\xBA\xA3\xEF\xBB\xAE\xEF\xBB\x9F", "BT \xEF\xBA\x93\xEF\xBA\xAD\xEF\xBA\x84\xEF\xBB\x93", "BT \xEF\xBA\xBD\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\x8B", "\xEF\xBB\xA5\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x9F\xEF\xBB\xB7\xEF\xBA\x8D", "\xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA3\xEF\xBB\xAD\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xAA\xEF\xBB\xAC\xEF\xBA\xA0\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\xA2\xEF\xBA\xB4\xEF\xBB\x98\xEF\xBB\xA3", "\xEF\xBA\x95\xEF\xBA\x8E\xEF\xBA\x97\xEF\xBB\xAE\xEF\xBB\xA8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xBD\xEF\xBA\xAE\xEF\xBB\x8B", "Wi-Fi SDR" };
const char* MENU_LABELS_PAGE6_AR[9] = { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "DTMF table", "DTMF decoder", "Morze decoder", "Standard Model" };
const char* MENU_LABELS_PAGE7_AR[9] = { "Chess", "Checkers", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "\xEF\xBA\xB2\xEF\xBB\xB3\xEF\xBA\xAE\xEF\xBA\x98\xEF\xBA\x97", "Wastelad", "Atomic Command" };
const char* MENU_LABELS_PAGE8_AR[9] = { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" };
const char* SETTINGS_TITLES_ZH[10] = { "Wi-Fi \xE7\x94\xB5\xE6\xBA\x90", "\xE5\xB1\x8F\xE5\xB9\x95\xE4\xBA\xAE\xE5\xBA\xA6", "\xE8\x83\x8C\xE5\x85\x89\xE6\x97\xB6\xE9\x97\xB4", "\xE8\xA7\xA6\xE6\x8E\xA7\xE6\x8C\xAF\xE5\x8A\xA8", "\xE8\xA7\xA6\xE6\x8E\xA7\xE7\x81\xB5\xE6\x95\x8F\xE5\xBA\xA6", "\xE5\x85\x85\xE7\x94\xB5\xE7\x94\xB5\xE6\xB5\x81", "\xE6\xA8\xA1\xE5\x9D\x97\xE7\x94\xB5\xE6\xBA\x90", "\xE5\x94\xA4\xE9\x86\x92\xE6\x9D\xA1\xE4\xBB\xB6", "\xE7\x95\x8C\xE9\x9D\xA2\xE8\xAF\xAD\xE8\xA8\x80", "\xE7\x95\x8C\xE9\x9D\xA2\xE9\xA3\x8E\xE6\xA0\xBC" };
const char* SETTINGS_TITLES_AR[10] = { "Wi-Fi \xEF\xBA\x94\xEF\xBB\x97\xEF\xBA\x8E\xEF\xBB\x83", "\xEF\xBA\x94\xEF\xBA\xB7\xEF\xBA\x8E\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\x89\xEF\xBB\xAE\xEF\xBB\x84\xEF\xBA\xB3", "\xEF\xBA\x93\xEF\xBA\x80\xEF\xBA\x8E\xEF\xBA\xBF\xEF\xBB\xB9\xEF\xBA\x8D \xEF\xBA\x93\xEF\xBA\xAA\xEF\xBB\xA3", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\xA0\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xAF\xEF\xBA\x8D\xEF\xBA\xB0\xEF\xBA\x98\xEF\xBB\xAB\xEF\xBA\x8D", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\xA0\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB3\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBA\xA3", "\xEF\xBB\xA6\xEF\xBA\xA4\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\xB4\xEF\xBA\x97", "\xEF\xBA\x94\xEF\xBB\x97\xEF\xBA\x8E\xEF\xBB\x84\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x95\xEF\xBA\x8D\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\x8B\xEF\xBA\x87", "\xEF\xBB\x85\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xB3\xEF\xBB\xB9\xEF\xBA\x8D \xEF\xBB\x81\xEF\xBB\xAD\xEF\xBA\xAE\xEF\xBA\xB7", "\xEF\xBA\x94\xEF\xBB\xAC\xEF\xBA\x9F\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x94\xEF\xBB\x90\xEF\xBB\x9F", "\xEF\xBA\x94\xEF\xBB\xAC\xEF\xBA\x9F\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\x82\xEF\xBB\xA4\xEF\xBB\xA7" };
const char* LANG_NAMES_EN[UI_LANG_COUNT] = { "English", "Russian", "Chinese (Simp.)", "Arabic", "Persian", "Hebrew", "French", "German", "Italian", "Spanish", "Polish" };
const char* LANG_NAMES_ZH[UI_LANG_COUNT] = { "\xE8\x8B\xB1\xE8\xAF\xAD", "\xE4\xBF\x84\xE8\xAF\xAD", "\xE7\xAE\x80\xE4\xBD\x93\xE4\xB8\xAD\xE6\x96\x87", "\xE9\x98\xBF\xE6\x8B\x89\xE4\xBC\xAF\xE8\xAF\xAD", "\xE6\xB3\xA2\xE6\x96\xAF\xE8\xAF\xAD", "\xE5\xB8\x8C\xE4\xBC\xAF\xE6\x9D\xA5\xE8\xAF\xAD", "\xE6\xB3\x95\xE8\xAF\xAD", "\xE5\xBE\xB7\xE8\xAF\xAD", "\xE6\x84\x8F\xE5\xA4\xA7\xE5\x88\xA9\xE8\xAF\xAD", "\xE8\xA5\xBF\xE7\x8F\xAD\xE7\x89\x99\xE8\xAF\xAD", "\xE6\xB3\xA2\xE5\x85\xB0\xE8\xAF\xAD" };
const char* LANG_NAMES_AR[UI_LANG_COUNT] = { "\xEF\xBA\x94\xEF\xBB\xB3\xEF\xBA\xB0\xEF\xBB\xB4\xEF\xBB\xA0\xEF\xBA\xA0\xEF\xBB\xA7\xEF\xBB\xB9\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB3\xEF\xBB\xAD\xEF\xBA\xAE\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\x84\xEF\xBA\xB4\xEF\xBA\x92\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\xA8\xEF\xBB\xB4\xEF\xBA\xBC\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\x91\xEF\xBA\xAE\xEF\xBB\x8C\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB3\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\x94\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB3\xEF\xBA\xAE\xEF\xBA\x92\xEF\xBB\x8C\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB4\xEF\xBB\xA7\xEF\xBA\xAE\xEF\xBB\x94\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBB\xB7\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\x9F\xEF\xBA\x8E\xEF\xBB\x84\xEF\xBB\xB3\xEF\xBB\xB9\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xBA\x92\xEF\xBA\xB3\xEF\xBB\xB9\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB3\xEF\xBA\xAA\xEF\xBB\xA8\xEF\xBB\x9F\xEF\xBB\xAE\xEF\xBA\x92\xEF\xBB\x9F\xEF\xBA\x8D" };
const char* STYLE_NAMES_ZH[10] = { "\xE5\xBD\xA9\xE8\x89\xB2", "\xE7\xBA\xA2\xE8\x89\xB2", "\xE7\xBB\xBF\xE8\x89\xB2", "\xE8\x93\x9D\xE8\x89\xB2", "\xE7\x99\xBD\xE8\x89\xB2", "\xE9\xBB\x84\xE8\x89\xB2", "\xE7\xB2\x89\xE8\x89\xB2", "\xE9\x9D\x92\xE8\x93\x9D\xE8\x89\xB2", "\xE6\xA9\x99\xE8\x89\xB2", "\xE5\x8F\x8D\xE8\x89\xB2\xE7\x99\xBD" };
const char* STYLE_NAMES_AR[10] = { "\xEF\xBB\xA5\xEF\xBB\xAE\xEF\xBB\xA0\xEF\xBB\xA3", "\xEF\xBA\xAE\xEF\xBB\xA4\xEF\xBA\xA3\xEF\xBA\x83", "\xEF\xBA\xAE\xEF\xBB\x80\xEF\xBA\xA7\xEF\xBA\x83", "\xEF\xBB\x95\xEF\xBA\xAD\xEF\xBA\xAF\xEF\xBA\x83", "\xEF\xBA\xBE\xEF\xBB\xB4\xEF\xBA\x91\xEF\xBA\x83", "\xEF\xBA\xAE\xEF\xBB\x94\xEF\xBA\xBB\xEF\xBA\x83", "\xEF\xBB\xB1\xEF\xBA\xA9\xEF\xBA\xAD\xEF\xBB\xAD", "\xEF\xBB\xB1\xEF\xBB\xAD\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xBA\xB3", "\xEF\xBB\xB2\xEF\xBB\x9F\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBA\x97\xEF\xBA\xAE\xEF\xBA\x91", "\xEF\xBA\xB1\xEF\xBB\xAE\xEF\xBB\x9C\xEF\xBB\x8C\xEF\xBB\xA3 \xEF\xBA\xBE\xEF\xBB\xB4\xEF\xBA\x91\xEF\xBA\x83" };

const char* UI_LANG_CODES[UI_LANG_COUNT] = {"EN", "RU", "ZH", "AR", "FA", "HE", "FR", "DE", "IT", "ES", "PL"};

const char* UI_MENU_LABELS[UI_LANG_COUNT][8][9] = {
  { // EN
    { "Calendar", "Calc", "Clock", "GPS", "IR remote", "Step counter", "Inclinometer", "Earth/Sat", "Settings" },
    { "Wi-Fi conn", "Wi-Fi list", "Wi-Fi anal", "Wi-Fi info", "Wi-Fi jam", "Hosts scan", "BT scan", "Audio spec", "Audio gen" },
    { "ASCII tab", "Elements", "E-additives", "Temp sens", "Accel", "Sun act", "Weather", "System info", "About" },
    { "Alarm", "Stopwatch", "Timer", "Flashlight", "SOS signal", "Morse code", "Test watch", "Paint", "Acc spec" },
    { "BT keyb", "BT mouse", "BT pres", "Color tab", "Resistors", "Volt div", "Note chart", "PCB trace", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC photo", "GPS SDR", "Lora SDR", "DTMF table", "DTMF decoder", "Morze decoder", "Standard Model" },
    { "Chess", "Checkers", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "Tetris", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // RU
    { "\xCA\xE0\xEB\xE5\xED\xE4\xE0\xF0\xFC", "\xCA\xE0\xEB\xFC\xEA.", "\xD7\xE0\xF1\xFB", "GPS", "\xC8\xCA \xEF\xF3\xEB\xFC\xF2", "\xD8\xE0\xE3\xEE\xEC\xE5\xF0", "\xD3\xEA\xEB\xEE\xED\xEE\xEC\xE5\xF0", "\xC7\xE5\xEC\xEB\xFF / \xD1\xEF\xF3\xF2\xED.", "\xCD\xE0\xF1\xF2\xF0\xEE\xE9\xEA\xE8" },
    { "Wi-Fi \xEF\xEE\xE4\xEA\xEB.", "Wi-Fi \xF1\xEF\xE8\xF1\xEE\xEA", "Wi-Fi \xE0\xED\xE0\xEB\xE8\xE7", "Wi-Fi \xE8\xED\xF4\xEE", "Wi-Fi \xEF\xEE\xEC\xE5\xF5\xE8", "\xD1\xEA\xE0\xED \xF5\xEE\xF1\xF2\xEE\xE2", "BT \xF1\xEA\xE0\xED", "\xC7\xE2\xF3\xEA \xF1\xEF\xE5\xEA\xF2\xF0", "\xC7\xE2\xF3\xEA \xE3\xE5\xED\xE5\xF0." },
    { "\xD2\xE0\xE1\xEB. ASCII", "\xCC\xE5\xED\xE4\xE5\xEB\xE5\xE5\xE2", "\xC5-\xE4\xEE\xE1\xE0\xE2\xEA\xE8", "\xC4\xE0\xF2\xF7\xE8\xEA \xF2\xE5\xEC\xEF.", "\xC0\xEA\xF1\xE5\xEB\xE5\xF0\xEE\xEC.", "\xD1\xEE\xEB\xED\xF6\xE5 \xE0\xEA\xF2.", "\xCF\xEE\xE3\xEE\xE4\xE0", "\xD1\xE8\xF1\xF2\xE5\xEC\xE0", "\xCE \xEF\xF0\xEE\xF8\xE8\xE2\xEA\xE5" },
    { "\xC1\xF3\xE4\xE8\xEB\xFC\xED\xE8\xEA", "\xD1\xE5\xEA\xF3\xED\xE4\xEE\xEC\xE5\xF0", "\xD2\xE0\xE9\xEC\xE5\xF0", "\xD4\xEE\xED\xE0\xF0\xE8\xEA", "\xD1\xE8\xE3\xED\xE0\xEB SOS", "\xC0\xE7\xE1\xF3\xEA\xE0 \xCC\xEE\xF0\xE7\xE5", "\xD2\xE5\xF1\xF2 \xF7\xE0\xF1\xEE\xE2", "\xD0\xE8\xF1\xEE\xE2\xE0\xED\xE8\xE5", "\xD1\xEF\xE5\xEA\xF2\xF0 \xE0\xEA\xF1." },
    { "BT \xEA\xEB\xE0\xE2.", "BT \xEC\xFB\xF8\xFC", "BT \xEF\xF0\xE5\xE7\xE5\xED\xF2.", "\xD2\xE0\xE1\xEB. \xF6\xE2\xE5\xF2\xEE\xE2", "\xD0\xE5\xE7\xE8\xF1\xF2\xEE\xF0\xFB", "\xC4\xE5\xEB\xE8\xF2\xE5\xEB\xFC U", "\xD2\xE0\xE1\xEB. \xED\xEE\xF2", "\xD8\xE8\xF0\xE8\xED\xE0 \xE4\xEE\xF0.", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC \xF4\xEE\xF2\xEE", "GPS SDR", "Lora SDR", "DTMF \xF2\xE0\xE1\xEB.", "DTMF \xE4\xE5\xEA\xEE\xE4.", "\xCC\xEE\xF0\xE7\xE5 \xE4\xE5\xEA.", "\xD1\xF2\xE0\xED\xE4. \xEC\xEE\xE4\xE5\xEB\xFC" },
    { "\xD8\xE0\xF5\xEC\xE0\xF2\xFB", "\xD8\xE0\xF8\xEA\xE8", "\xCF\xE0\xEA\xEC\xE0\xED", "\xC0\xF0\xEA\xE0\xED\xEE\xE8\xE4", "Flappy Bird", "Space Invaders", "\xD2\xE5\xF2\xF0\xE8\xF1", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // ZH
    { "\xE6\x97\xA5\xE5\x8E\x86", "\xE8\xAE\xA1\xE7\xAE\x97\xE5\x99\xA8", "\xE6\x97\xB6\xE9\x92\x9F", "GPS", "\xE7\xBA\xA2\xE5\xA4\x96\xE9\x81\xA5\xE6\x8E\xA7", "\xE8\xAE\xA1\xE6\xAD\xA5\xE5\x99\xA8", "\xE5\x80\xBE\xE8\xA7\x92\xE4\xBB\xAA", "\xE5\x9C\xB0\xE7\x90\x83/\xE5\x8D\xAB\xE6\x98\x9F", "\xE8\xAE\xBE\xE7\xBD\xAE" },
    { "Wi-Fi\xE8\xBF\x9E\xE6\x8E\xA5", "Wi-Fi\xE5\x88\x97\xE8\xA1\xA8", "Wi-Fi\xE5\x88\x86\xE6\x9E\x90", "Wi-Fi\xE4\xBF\xA1\xE6\x81\xAF", "Wi-Fi\xE5\xB9\xB2\xE6\x89\xB0", "\xE4\xB8\xBB\xE6\x9C\xBA\xE6\x89\xAB\xE6\x8F\x8F", "\xE8\x93\x9D\xE7\x89\x99\xE6\x89\xAB\xE6\x8F\x8F", "\xE9\x9F\xB3\xE9\xA2\x91\xE9\xA2\x91\xE8\xB0\xB1", "\xE4\xBF\xA1\xE5\x8F\xB7\xE5\x8F\x91\xE7\x94\x9F" },
    { "ASCII\xE8\xA1\xA8", "\xE5\x85\x83\xE7\xB4\xA0\xE5\x91\xA8\xE6\x9C\x9F", "\xE9\xA3\x9F\xE5\x93\x81\xE6\xB7\xBB\xE5\x8A\xA0", "\xE6\xB8\xA9\xE5\xBA\xA6\xE4\xBC\xA0\xE6\x84\x9F", "\xE5\x8A\xA0\xE9\x80\x9F\xE5\xBA\xA6\xE8\xAE\xA1", "\xE5\xA4\xAA\xE9\x98\xB3\xE6\xB4\xBB\xE5\x8A\xA8", "\xE5\xA4\xA9\xE6\xB0\x94", "\xE7\xB3\xBB\xE7\xBB\x9F\xE4\xBF\xA1\xE6\x81\xAF", "\xE5\x85\xB3\xE4\xBA\x8E" },
    { "\xE9\x97\xB9\xE9\x92\x9F", "\xE7\xA7\x92\xE8\xA1\xA8", "\xE5\x80\x92\xE8\xAE\xA1\xE6\x97\xB6", "\xE6\x89\x8B\xE7\x94\xB5\xE7\xAD\x92", "SOS\xE6\xB1\x82\xE6\x95\x91", "\xE6\x91\xA9\xE6\x96\xAF\xE7\x94\xB5\xE7\xA0\x81", "Test watch", "\xE7\x94\xBB\xE6\x9D\xBF", "\xE6\x8C\xAF\xE5\x8A\xA8\xE9\xA2\x91\xE8\xB0\xB1" },
    { "\xE8\x93\x9D\xE7\x89\x99\xE9\x94\xAE\xE7\x9B\x98", "\xE8\x93\x9D\xE7\x89\x99\xE9\xBC\xA0\xE6\xA0\x87", "\xE6\xBC\x94\xE7\xA4\xBA\xE9\x81\xA5\xE6\x8E\xA7", "\xE9\xA2\x9C\xE8\x89\xB2\xE8\xA1\xA8", "\xE7\x94\xB5\xE9\x98\xBB\xE8\x89\xB2\xE7\x8E\xAF", "\xE5\x88\x86\xE5\x8E\x8B\xE8\xAE\xA1\xE7\xAE\x97", "\xE9\x9F\xB3\xE7\xAC\xA6\xE8\xA1\xA8", "\xE8\xB5\xB0\xE7\xBA\xBF\xE5\xAE\xBD\xE5\xBA\xA6", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "DTMF table", "DTMF decoder", "Morze decoder", "Standard Model" },
    { "Chess", "Checkers", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "\xE4\xBF\x84\xE7\xBD\x97\xE6\x96\xAF\xE6\x96\xB9\xE5\x9D\x97", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // AR
    { "\xEF\xBB\xA2\xEF\xBB\xB3\xEF\xBB\xAE\xEF\xBB\x98\xEF\xBA\x98\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBA\x92\xEF\xBA\xB3\xEF\xBA\x8E\xEF\xBA\xA3", "\xEF\xBA\x94\xEF\xBB\x8B\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBB\x9F\xEF\xBA\x8D", "GPS", "IR \xEF\xBA\x95\xEF\xBB\xAE\xEF\xBB\xA4\xEF\xBB\xB3\xEF\xBA\xAD", "\xEF\xBA\x95\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x84\xEF\xBA\xA8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\xA5\xEF\xBA\x8D\xEF\xBA\xB0\xEF\xBB\xB4\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xBD\xEF\xBA\xAD\xEF\xBB\xB7\xEF\xBA\x8D", "\xEF\xBA\x95\xEF\xBA\x8D\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\x8B\xEF\xBB\xB9\xEF\xBA\x8D" },
    { "Wi-Fi \xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBA\xBC\xEF\xBA\x97\xEF\xBA\x8D", "Wi-Fi \xEF\xBA\x94\xEF\xBB\xA4\xEF\xBA\x8B\xEF\xBA\x8E\xEF\xBB\x97", "Wi-Fi \xEF\xBB\x9E\xEF\xBB\xB4\xEF\xBB\xA0\xEF\xBA\xA4\xEF\xBA\x97", "\xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA3\xEF\xBB\xAE\xEF\xBB\xA0\xEF\xBB\x8C\xEF\xBB\xA3", "\xEF\xBA\xB6\xEF\xBB\xB3\xEF\xBB\xAE\xEF\xBA\xB8\xEF\xBA\x97", "\xEF\xBA\x94\xEF\xBB\x9C\xEF\xBA\x92\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xBA\xEF\xBA\xA4\xEF\xBB\x93", "BT \xEF\xBA\xBA\xEF\xBA\xA4\xEF\xBB\x93", "\xEF\xBA\x95\xEF\xBB\xAE\xEF\xBA\xBC\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\x92\xEF\xBB\xB4\xEF\xBB\x83", "\xEF\xBA\x95\xEF\xBB\xAE\xEF\xBA\xBB \xEF\xBA\xAA\xEF\xBB\x9F\xEF\xBB\xAE\xEF\xBB\xA3" },
    { "ASCII \xEF\xBB\x9D\xEF\xBB\xAD\xEF\xBA\xAA\xEF\xBA\x9F", "\xEF\xBA\xAE\xEF\xBA\xBB\xEF\xBA\x8E\xEF\xBB\xA8\xEF\xBB\x8C\xEF\xBB\x9F\xEF\xBA\x8D", "E \xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\x93\xEF\xBA\x8E\xEF\xBA\xBF\xEF\xBA\x87", "\xEF\xBA\x93\xEF\xBA\xAD\xEF\xBA\x8D\xEF\xBA\xAE\xEF\xBA\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x89\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBA\x98\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xB2\xEF\xBB\x98\xEF\xBB\x84\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\xA1\xEF\xBA\x8E\xEF\xBB\x88\xEF\xBB\xA8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x9D\xEF\xBB\xAE\xEF\xBA\xA3" },
    { "\xEF\xBB\xAA\xEF\xBA\x92\xEF\xBB\xA8\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x91\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xB3\xEF\xBA\x87 \xEF\xBA\x94\xEF\xBB\x8B\xEF\xBA\x8E\xEF\xBA\xB3", "\xEF\xBA\x96\xEF\xBB\x97\xEF\xBA\x86\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xA1\xEF\xBA\x8E\xEF\xBA\x92\xEF\xBA\xBC\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "SOS \xEF\xBA\x80\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\xA7", "\xEF\xBA\xB1\xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBB\xA3", "Test watch", "\xEF\xBB\xA2\xEF\xBA\xB3\xEF\xBA\xAE\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xAF\xEF\xBA\x8D\xEF\xBA\xB0\xEF\xBA\x98\xEF\xBB\xAB\xEF\xBB\xBB\xEF\xBA\x8D \xEF\xBB\x92\xEF\xBB\xB4\xEF\xBB\x83" },
    { "BT \xEF\xBA\x94\xEF\xBA\xA3\xEF\xBB\xAE\xEF\xBB\x9F", "BT \xEF\xBA\x93\xEF\xBA\xAD\xEF\xBA\x84\xEF\xBB\x93", "BT \xEF\xBA\xBD\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\x8B", "\xEF\xBB\xA5\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x9F\xEF\xBB\xB7\xEF\xBA\x8D", "\xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA3\xEF\xBB\xAD\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xAA\xEF\xBB\xAC\xEF\xBA\xA0\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\xA2\xEF\xBA\xB4\xEF\xBB\x98\xEF\xBB\xA3", "\xEF\xBA\x95\xEF\xBA\x8E\xEF\xBA\x97\xEF\xBB\xAE\xEF\xBB\xA8\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xBD\xEF\xBA\xAE\xEF\xBB\x8B", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "DTMF table", "DTMF decoder", "Morze decoder", "Standard Model" },
    { "Chess", "Checkers", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "\xEF\xBA\xB2\xEF\xBB\xB3\xEF\xBA\xAE\xEF\xBA\x98\xEF\xBA\x97", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // FA
    { "\xEF\xBB\xA2\xEF\xAF\xBE\xEF\xBB\xAE\xEF\xBB\x98\xEF\xBA\x97", "\xEF\xBA\x8F\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBA\xA3\xEF\xBB\xA6\xEF\xAF\xBF\xEF\xBA\xB7\xEF\xBA\x8E\xEF\xBB\xA3", "\xEF\xBA\x96\xEF\xBB\x8B\xEF\xBA\x8E\xEF\xBA\xB3", "GPS", "IR \xEF\xBB\x9D\xEF\xBA\xAE\xEF\xBA\x98\xEF\xBB\xA8\xEF\xAE\x90", "\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xBA\xB7\xEF\xBB\xA1\xEF\xBA\xAA\xEF\xBB\x97", "\xEF\xBA\x9E\xEF\xBB\xA8\xEF\xBA\xB3\xEF\xBA\x90\xEF\xAF\xBF\xEF\xBA\xB7", "\xEF\xBB\xA9\xEF\xBA\xAD\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\xAB\xEF\xBA\x8E\xEF\xBB\xA3/\xEF\xBB\xA6\xEF\xAF\xBF\xEF\xBB\xA3\xEF\xBA\xAF", "\xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xAF\xBF\xEF\xBB\x88\xEF\xBB\xA8\xEF\xBA\x97" },
    { "Wi-Fi \xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBA\xBC\xEF\xBA\x97\xEF\xBA\x8D", "Wi-Fi \xEF\xBA\x96\xEF\xBA\xB4\xEF\xAF\xBF\xEF\xBB\x9F", "Wi-Fi \xEF\xBB\x9E\xEF\xAF\xBF\xEF\xBB\xA0\xEF\xBA\xA4\xEF\xBA\x97", "Wi-Fi \xEF\xBB\x89\xEF\xBB\xBC\xEF\xBB\x83\xEF\xBA\x8D", "Wi-Fi \xEF\xBB\x9E\xEF\xBA\xA7\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBA\x97", "\xEF\xBB\xAA\xEF\xAE\x91\xEF\xBA\x92\xEF\xBA\xB7 \xEF\xBB\xA6\xEF\xAE\x91\xEF\xBA\xB3\xEF\xBA\x8D", "BT \xEF\xBB\xA6\xEF\xAE\x91\xEF\xBA\xB3\xEF\xBA\x8D", "\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBA\xBB \xEF\xBB\x92\xEF\xAF\xBF\xEF\xBB\x83", "\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBA\xBB \xEF\xBA\xAA\xEF\xBB\x9F\xEF\xBB\xAE\xEF\xBB\xA3" },
    { "ASCII \xEF\xBB\x9D\xEF\xBB\xAD\xEF\xBA\xAA\xEF\xBA\x9F", "\xEF\xBA\xAE\xEF\xBA\xBB\xEF\xBA\x8E\xEF\xBB\xA8\xEF\xBB\x8B", "E \xEF\xAF\xBD\xEF\xBB\xA7\xEF\xBA\xA9\xEF\xBB\xAD\xEF\xBA\xB0\xEF\xBB\x93\xEF\xBA\x8D", "\xEF\xBA\x9E\xEF\xBB\xA8\xEF\xBA\xB3\xEF\xBA\x8E\xEF\xBB\xA3\xEF\xBA\xA9", "\xEF\xBA\x9E\xEF\xBB\xA8\xEF\xBA\xB3\xEF\xBA\x8F\xEF\xBA\x8E\xEF\xBA\x98\xEF\xBA\xB7", "\xEF\xBA\xAA\xEF\xAF\xBF\xEF\xBA\xB7\xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBA\xA7", "\xEF\xAF\xBD\xEF\xBA\xB3\xEF\xBA\x8E\xEF\xBB\xA8\xEF\xBA\xB7\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\xAB", "\xEF\xBB\xA2\xEF\xBA\x98\xEF\xBA\xB4\xEF\xAF\xBF\xEF\xBA\xB3", "\xEF\xBB\xA9\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBA\x91\xEF\xBA\xAD\xEF\xBA\xA9" },
    { "\xEF\xBA\xAD\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBA\xB8\xEF\xBB\xAB \xEF\xAE\x93\xEF\xBB\xA7\xEF\xBA\xAF", "\xEF\xBA\xAE\xEF\xBA\x98\xEF\xBB\xA3\xEF\xBB\xAE\xEF\xBB\xA7\xEF\xBA\xAE\xEF\xAE\x90", "\xEF\xBA\xAE\xEF\xBB\xA4\xEF\xAF\xBE\xEF\xBA\x8E\xEF\xBA\x97", "\xEF\xBB\xA9\xEF\xBB\xAE\xEF\xBB\x97\xEF\xBB\x8D\xEF\xBA\x8D\xEF\xBA\xAE\xEF\xAD\xBC", "SOS \xEF\xBB\xA1\xEF\xBA\x8E\xEF\xAF\xBF\xEF\xAD\x98", "\xEF\xBA\xB1\xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBB\xA3 \xEF\xBA\xAA\xEF\xAE\x90", "Test watch", "\xEF\xAF\xBD\xEF\xBA\xB7\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xA7", "\xEF\xBA\x8F\xEF\xBA\x8E\xEF\xBA\x98\xEF\xBA\xB7 \xEF\xBB\x92\xEF\xAF\xBF\xEF\xBB\x83" },
    { "BT \xEF\xBA\xA9\xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBA\x92\xEF\xAF\xBF\xEF\xAE\x90", "BT \xEF\xBA\xB1\xEF\xBB\xAD\xEF\xBA\x8E\xEF\xBB\xA3", "BT \xEF\xBB\xAA\xEF\xBA\x8B\xEF\xBA\x8D\xEF\xBA\xAD\xEF\xBA\x8D", "\xEF\xAE\x93\xEF\xBB\xA7\xEF\xBA\xAD \xEF\xBB\x9D\xEF\xBB\xAD\xEF\xBA\xAA\xEF\xBA\x9F", "\xEF\xBA\x8E\xEF\xBB\xAB\xEF\xBA\x96\xEF\xBB\xA3\xEF\xBB\xAD\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xA3", "\xEF\xAE\x8A\xEF\xBA\x8E\xEF\xBA\x98\xEF\xBB\x9F\xEF\xBB\xAD \xEF\xBB\xA2\xEF\xAF\xBF\xEF\xBA\xB4\xEF\xBB\x98\xEF\xBA\x97", "\xEF\xBA\x96\xEF\xBB\xA7 \xEF\xBB\x9D\xEF\xBB\xAD\xEF\xBA\xAA\xEF\xBA\x9F", "\xEF\xBA\xAE\xEF\xAF\xBF\xEF\xBA\xB4\xEF\xBB\xA3 \xEF\xBA\xBD\xEF\xBA\xAE\xEF\xBB\x8B", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "DTMF table", "DTMF decoder", "Morze decoder", "Standard Model" },
    { "Chess", "Checkers", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "\xEF\xBA\xB2\xEF\xAF\xBE\xEF\xBA\xAE\xEF\xBA\x98\xEF\xBA\x97", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // HE
    { "\xD7\x94\xD7\xA0\xD7\xA9 \xD7\x97\xD7\x95\xD7\x9C", "\xD7\x9F\xD7\x95\xD7\x91\xD7\xA9\xD7\x97\xD7\x9E", "\xD7\x9F\xD7\x95\xD7\xA2\xD7\xA9", "GPS", "IR \xD7\x98\xD7\x9C\xD7\xA9", "\xD7\x9D\xD7\x99\xD7\x93\xD7\xA2\xD7\xA6 \xD7\x93\xD7\x9E", "\xD7\xA2\xD7\x95\xD7\xA4\xD7\x99\xD7\xA9 \xD7\x93\xD7\x9E", "\xD7\x9F\xD7\x99\xD7\x95\xD7\x95\xD7\x9C/\xD7\x90\"\xD7\x94\xD7\x93\xD7\x9B", "\xD7\xAA\xD7\x95\xD7\xA8\xD7\x93\xD7\x92\xD7\x94" },
    { "Wi-Fi \xD7\xA8\xD7\x95\xD7\x91\xD7\x99\xD7\x97", "Wi-Fi \xD7\xAA\xD7\x9E\xD7\x99\xD7\xA9\xD7\xA8", "Wi-Fi \xD7\x97\xD7\x95\xD7\xAA\xD7\x99\xD7\xA0", "Wi-Fi \xD7\xA2\xD7\x93\xD7\x99\xD7\x9E", "\xD7\xAA\xD7\x95\xD7\xA2\xD7\xA8\xD7\xA4\xD7\x94", "\xD7\xAA\xD7\xA9\xD7\xA8 \xD7\xAA\xD7\xA7\xD7\x99\xD7\xA8\xD7\xA1", "BT \xD7\xAA\xD7\xA7\xD7\x99\xD7\xA8\xD7\xA1", "\xD7\x9C\xD7\x95\xD7\xA7 \xD7\x9D\xD7\x95\xD7\xA8\xD7\x98\xD7\xA7\xD7\xA4\xD7\xA1", "\xD7\x9C\xD7\x99\xD7\x9C\xD7\xA6 \xD7\x9C\xD7\x9C\xD7\x95\xD7\x97\xD7\x9E" },
    { "ASCII \xD7\xAA\xD7\x9C\xD7\x91\xD7\x98", "\xD7\xAA\xD7\x95\xD7\x93\xD7\x95\xD7\xA1\xD7\x99", "E \xD7\x99\xD7\xA4\xD7\xA1\xD7\x95\xD7\xAA", "\xD7\x9D\xD7\x95\xD7\x97 \xD7\x9F\xD7\xA9\xD7\x99\xD7\x99\xD7\x97", "\xD7\x94\xD7\xA6\xD7\x95\xD7\x90\xD7\xAA \xD7\x93\xD7\x9E", "\xD7\xA9\xD7\x9E\xD7\xA9 \xD7\xAA\xD7\x95\xD7\x9C\xD7\x99\xD7\xA2\xD7\xA4", "\xD7\xA8\xD7\x99\xD7\x95\xD7\x95\xD7\x90 \xD7\x92\xD7\x96\xD7\x9E", "\xD7\xAA\xD7\x9B\xD7\xA8\xD7\xA2\xD7\x9E \xD7\xA2\xD7\x93\xD7\x99\xD7\x9E", "\xD7\xAA\xD7\x95\xD7\x93\xD7\x95\xD7\x90" },
    { "\xD7\xA8\xD7\xA8\xD7\x95\xD7\xA2\xD7\x9E \xD7\x9F\xD7\x95\xD7\xA2\xD7\xA9", "\xD7\xA8\xD7\xA4\xD7\x95\xD7\x98\xD7\xA1", "\xD7\xA8\xD7\x9E\xD7\x99\xD7\x99\xD7\x98", "\xD7\xA1\xD7\xA0\xD7\xA4", "SOS \xD7\xAA\xD7\x95\xD7\x90", "\xD7\xA1\xD7\xA8\xD7\x95\xD7\x9E \xD7\x93\xD7\x95\xD7\xA7", "Test watch", "\xD7\xA8\xD7\x95\xD7\x99\xD7\xA6", "\xD7\x94\xD7\xA6\xD7\x95\xD7\x90\xD7\xAA .\xD7\x98\xD7\xA7\xD7\xA4\xD7\xA1" },
    { "BT \xD7\xAA\xD7\x93\xD7\x9C\xD7\xA7\xD7\x9E", "BT \xD7\xA8\xD7\x91\xD7\x9B\xD7\xA2", "BT \xD7\xAA\xD7\x92\xD7\xA6\xD7\x9E", "\xD7\x9D\xD7\x99\xD7\xA2\xD7\x91\xD7\xA6 \xD7\xAA\xD7\x9C\xD7\x91\xD7\x98", "\xD7\x9D\xD7\x99\xD7\x93\xD7\x92\xD7\xA0", "\xD7\x97\xD7\xAA\xD7\x9E \xD7\xA7\xD7\x9C\xD7\x97\xD7\x9E", "\xD7\x9D\xD7\x99\xD7\x95\xD7\x95\xD7\xAA", "\xD7\x9A\xD7\x99\xD7\x9C\xD7\x95\xD7\x9E \xD7\x91\xD7\x97\xD7\x95\xD7\xA8", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "DTMF table", "DTMF decoder", "Morze decoder", "Standard Model" },
    { "Chess", "Checkers", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "\xD7\xA1\xD7\x99\xD7\xA8\xD7\x98\xD7\x98", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // FR
    { "Calendrier", "Calcul.", "Horloge", "GPS", "T\xC3\xA9l\xC3\xA9""com. IR", "Podom\xC3\xA8tre", "Inclinom.", "Terre/Sat", "Param\xC3\xA8tres" },
    { "Wi-Fi conn.", "Wi-Fi liste", "Wi-Fi anal.", "Wi-Fi info", "Wi-Fi brou.", "Scan h\xC3\xB4tes", "Scan BT", "Spectre aud.", "G\xC3\xA9n. audio" },
    { "Table ASCII", "\xC3\x89l\xC3\xA9ments", "Additifs E", "Temp\xC3\xA9rat.", "Acc\xC3\xA9l\xC3\xA9rom.", "Activ. sol.", "M\xC3\xA9t\xC3\xA9o", "Infos syst.", "\xC3\x80 propos" },
    { "Alarme", "Chrono", "Minuteur", "Lampe", "Signal SOS", "Code Morse", "Test montre", "Dessin", "Spectre acc." },
    { "Clavier BT", "Souris BT", "Pr\xC3\xA9sent. BT", "Couleurs", "R\xC3\xA9sistances", "Div. tens.", "Notes mus.", "Piste PCB", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "Table DTMF", "D\xC3\xA9""cod. DTMF", "D\xC3\xA9""cod. Morse", "Mod. Standard" },
    { "\xC3\x89""checs", "Dames", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "Tetris", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // DE
    { "Kalender", "Rechner", "Uhr", "GPS", "IR-Fernbed.", "Schrittz.", "Neigung", "Erde/Sat", "Einstell." },
    { "Wi-Fi Verb.", "Wi-Fi Liste", "Wi-Fi Anal.", "Wi-Fi Info", "Wi-Fi St\xC3\xB6r.", "Host-Scan", "BT-Scan", "Audio-Spek.", "Tongener." },
    { "ASCII-Tab.", "Elemente", "E-Nummern", "Temperatur", "Beschleun.", "Sonnenakt.", "Wetter", "Systeminfo", "\xC3\x9C""ber" },
    { "Wecker", "Stoppuhr", "Timer", "Taschenl.", "SOS-Signal", "Morsecode", "Uhr-Test", "Zeichnen", "Acc-Spekt." },
    { "BT-Tastat.", "BT-Maus", "BT-Pr\xC3\xA4sent.", "Farbtabelle", "Widerst.", "Spannungst.", "Notentab.", "Leiterbahn", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "DTMF-Tab.", "DTMF-Dek.", "Morse-Dek.", "Standardmod." },
    { "Schach", "Dame", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "Tetris", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // IT
    { "Calendario", "Calcol.", "Orologio", "GPS", "Telecom. IR", "Contapassi", "Inclinom.", "Terra/Sat", "Impostaz." },
    { "Wi-Fi conn.", "Wi-Fi lista", "Wi-Fi anal.", "Wi-Fi info", "Wi-Fi dist.", "Scan host", "Scan BT", "Spettro aud.", "Gen. audio" },
    { "Tab. ASCII", "Elementi", "Additivi E", "Temperat.", "Accelerom.", "Att. solare", "Meteo", "Info sist.", "Info app" },
    { "Sveglia", "Cronometro", "Timer", "Torcia", "Segnale SOS", "Codice Morse", "Test orol.", "Disegno", "Spettro acc." },
    { "Tastiera BT", "Mouse BT", "Present. BT", "Colori", "Resistori", "Part. tens.", "Note mus.", "Traccia PCB", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "Tab. DTMF", "Dec. DTMF", "Dec. Morse", "Mod. Standard" },
    { "Scacchi", "Dama", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "Tetris", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // ES
    { "Calendario", "Calcul.", "Reloj", "GPS", "Mando IR", "Pod\xC3\xB3metro", "Inclin\xC3\xB3m.", "Tierra/Sat", "Ajustes" },
    { "Wi-Fi conex.", "Wi-Fi lista", "Wi-Fi an\xC3\xA1l.", "Wi-Fi info", "Wi-Fi interf.", "Esc. hosts", "Esc. BT", "Esp. audio", "Gen. audio" },
    { "Tabla ASCII", "Elementos", "Aditivos E", "Temperat.", "Aceler\xC3\xB3m.", "Act. solar", "Clima", "Info sist.", "Acerca de" },
    { "Alarma", "Cron\xC3\xB3metro", "Temporiz.", "Linterna", "Se\xC3\xB1""al SOS", "C\xC3\xB3""digo Morse", "Test reloj", "Dibujo", "Esp. acel." },
    { "Teclado BT", "Rat\xC3\xB3n BT", "Present. BT", "Colores", "Resistores", "Div. tens.", "Notas mus.", "Pista PCB", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "Tabla DTMF", "Dec. DTMF", "Dec. Morse", "Mod. Est\xC3\xA1ndar" },
    { "Ajedrez", "Damas", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "Tetris", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
  { // PL
    { "Kalendarz", "Kalkul.", "Zegar", "GPS", "Pilot IR", "Krokomierz", "Pochy\xC5\x82om.", "Ziemia/Sat", "Ustawienia" },
    { "Wi-Fi po\xC5\x82.", "Wi-Fi lista", "Wi-Fi anal.", "Wi-Fi info", "Wi-Fi zak\xC5\x82.", "Skan host.", "Skan BT", "Widmo audio", "Gen. audio" },
    { "Tab. ASCII", "Pierwiastki", "Dodatki E", "Temperat.", "Akcelerom.", "Akt. s\xC5\x82on.", "Pogoda", "Info syst.", "O programie" },
    { "Budzik", "Stoper", "Minutnik", "Latarka", "Sygna\xC5\x82 SOS", "Alf. Morse", "Test zeg.", "Rysowanie", "Widmo akc." },
    { "Klaw. BT", "Mysz BT", "Prezent. BT", "Kolory", "Rezystory", "Dziel. nap.", "Tabela nut", "\xC5\x9A""cie\xC5\xBCka PCB", "Wi-Fi SDR" },
    { "Wi-Fi CSI", "Wi-Fi AP", "NASA EPIC", "GPS SDR", "Lora SDR", "Tab. DTMF", "Dek. DTMF", "Dek. Morse", "Model Stand." },
    { "Szachy", "Warcaby", "Pac-Man", "Arkanoid", "Flappy Bird", "Space Invaders", "Tetris", "Wastelad", "Atomic Command" },
    { "Zeta Invaders", "Grognak & the Ruby Ruins", "Automatron", "Nuka Tapper", "OpenStreetMap", "TV Out", "Voice recorder", "", "" },
  },
};

const char* UI_SETTINGS_TITLES[UI_LANG_COUNT][17] = {
  { "Wi-Fi power", "Display light intensity", "Display light time", "Touch vibration", "Touch sensitivity", "Charge current", "Power settings", "Wake-up condition", "Interface language", "Interface style", "Lora frequency", "CPU frequency", "Clock settings", "Start application", "Sound settings", "Touch swipe", "Menu design" }, // EN
  { "\xCF\xE8\xF2\xE0\xED\xE8\xE5 Wi-Fi", "\xDF\xF0\xEA\xEE\xF1\xF2\xFC \xFD\xEA\xF0\xE0\xED\xE0", "\xC2\xF0\xE5\xEC\xFF \xEF\xEE\xE4\xF1\xE2\xE5\xF2\xEA\xE8", "\xC2\xE8\xE1\xF0\xEE\xEE\xF2\xEA\xEB\xE8\xEA", "\xD7\xF3\xE2\xF1\xF2\xE2. \xF2\xE0\xF7\xF1\xEA\xF0\xE8\xED\xE0", "\xD2\xEE\xEA \xE7\xE0\xF0\xFF\xE4\xEA\xE8", "\xCF\xE8\xF2\xE0\xED\xE8\xE5 \xEC\xEE\xE4\xF3\xEB\xE5\xE9", "\xD3\xF1\xEB\xEE\xE2\xE8\xE5 \xEF\xF0\xEE\xE1\xF3\xE6\xE4.", "\xDF\xE7\xFB\xEA \xE8\xED\xF2\xE5\xF0\xF4\xE5\xE9\xF1\xE0", "\xD1\xF2\xE8\xEB\xFC \xE8\xED\xF2\xE5\xF0\xF4\xE5\xE9\xF1\xE0", "\xD7\xE0\xF1\xF2\xEE\xF2\xE0 LoRa", "\xD7\xE0\xF1\xF2\xEE\xF2\xE0 CPU", "\xCD\xE0\xF1\xF2\xF0\xEE\xE9\xEA\xE0 \xF7\xE0\xF1\xEE\xE2", "\xD1\xF2\xE0\xF0\xF2. \xEF\xF0\xE8\xEB\xEE\xE6.", "\xCD\xE0\xF1\xF2\xF0\xEE\xE9\xEA\xE0 \xE7\xE2\xF3\xEA\xE0", "\xD1\xE2\xE0\xE9\xEF \xEC\xE5\xED\xFE", "\xC4\xE8\xE7\xE0\xE9\xED \xEC\xE5\xED\xFE" }, // RU
  { "Wi-Fi \xE7\x94\xB5\xE6\xBA\x90", "\xE5\xB1\x8F\xE5\xB9\x95\xE4\xBA\xAE\xE5\xBA\xA6", "\xE8\x83\x8C\xE5\x85\x89\xE6\x97\xB6\xE9\x97\xB4", "\xE8\xA7\xA6\xE6\x8E\xA7\xE6\x8C\xAF\xE5\x8A\xA8", "\xE8\xA7\xA6\xE6\x8E\xA7\xE7\x81\xB5\xE6\x95\x8F\xE5\xBA\xA6", "\xE5\x85\x85\xE7\x94\xB5\xE7\x94\xB5\xE6\xB5\x81", "\xE6\xA8\xA1\xE5\x9D\x97\xE7\x94\xB5\xE6\xBA\x90", "\xE5\x94\xA4\xE9\x86\x92\xE6\x9D\xA1\xE4\xBB\xB6", "\xE7\x95\x8C\xE9\x9D\xA2\xE8\xAF\xAD\xE8\xA8\x80", "\xE7\x95\x8C\xE9\x9D\xA2\xE9\xA3\x8E\xE6\xA0\xBC", "LoRa \xE4\xB8\xBB\xE9\xA2\x91", "CPU \xE4\xB8\xBB\xE9\xA2\x91", "\xE6\x97\xB6\xE9\x92\x9F\xE8\xAE\xBE\xE7\xBD\xAE", "Start application", "Sound settings", "Touch swipe", "Menu design" }, // ZH
  { "Wi-Fi \xEF\xBA\x94\xEF\xBB\x97\xEF\xBA\x8E\xEF\xBB\x83", "\xEF\xBA\x94\xEF\xBA\xB7\xEF\xBA\x8E\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\x89\xEF\xBB\xAE\xEF\xBB\x84\xEF\xBA\xB3", "\xEF\xBA\x93\xEF\xBA\x80\xEF\xBA\x8E\xEF\xBA\xBF\xEF\xBB\xB9\xEF\xBA\x8D \xEF\xBA\x93\xEF\xBA\xAA\xEF\xBB\xA3", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\xA0\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xAF\xEF\xBA\x8D\xEF\xBA\xB0\xEF\xBA\x98\xEF\xBB\xAB\xEF\xBA\x8D", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\xA0\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB3\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBA\xA3", "\xEF\xBB\xA6\xEF\xBA\xA4\xEF\xBA\xB8\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\xB4\xEF\xBA\x97", "\xEF\xBA\x94\xEF\xBB\x97\xEF\xBA\x8E\xEF\xBB\x84\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x95\xEF\xBA\x8D\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\x8B\xEF\xBA\x87", "\xEF\xBB\x85\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xB3\xEF\xBB\xB9\xEF\xBA\x8D \xEF\xBB\x81\xEF\xBB\xAD\xEF\xBA\xAE\xEF\xBA\xB7", "\xEF\xBA\x94\xEF\xBB\xAC\xEF\xBA\x9F\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x94\xEF\xBB\x90\xEF\xBB\x9F", "\xEF\xBA\x94\xEF\xBB\xAC\xEF\xBA\x9F\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBB\x82\xEF\xBB\xA4\xEF\xBB\xA7", "LoRa \xEF\xBA\xA9\xEF\xBA\xA9\xEF\xBA\xAE\xEF\xBA\x97", "CPU \xEF\xBA\xA9\xEF\xBA\xA9\xEF\xBA\xAE\xEF\xBA\x97", "\xEF\xBA\x94\xEF\xBB\x8B\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x95\xEF\xBA\x8D\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\x8B\xEF\xBA\x87", "Start application", "Sound settings", "Touch swipe", "Menu design" }, // AR
  { "Wi-Fi \xEF\xBB\x95\xEF\xBA\xAE\xEF\xBA\x91", "\xEF\xBB\xAA\xEF\xBA\xA4\xEF\xBB\x94\xEF\xBA\xBB \xEF\xAF\xBD\xEF\xAF\xBE\xEF\xBA\x8E\xEF\xBB\xA8\xEF\xBA\xB7\xEF\xBB\xAD\xEF\xBA\xAD", "\xEF\xBB\xAA\xEF\xBA\xA4\xEF\xBB\x94\xEF\xBA\xBB \xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBB\xA7 \xEF\xBB\xA5\xEF\xBA\x8E\xEF\xBB\xA3\xEF\xBA\xAF", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\x9F \xEF\xBA\xB5\xEF\xBA\xAF\xEF\xBA\xAE\xEF\xBB\x9F", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\x9F \xEF\xBA\x96\xEF\xAF\xBF\xEF\xBA\xB3\xEF\xBA\x8E\xEF\xBA\xB4\xEF\xBA\xA3", "\xEF\xAE\x8A\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBA\xB7 \xEF\xBB\xA5\xEF\xBA\x8E\xEF\xAF\xBE\xEF\xBA\xAE\xEF\xBA\x9F", "\xEF\xBB\x95\xEF\xBA\xAE\xEF\xBA\x91 \xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xAF\xBF\xEF\xBB\x88\xEF\xBB\xA8\xEF\xBA\x97", "\xEF\xAF\xBC\xEF\xBA\xAD\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xAF\xBF\xEF\xBA\x91 \xEF\xBB\x81\xEF\xBA\xAE\xEF\xBA\xB7", "\xEF\xBB\x82\xEF\xBA\x91\xEF\xBA\x8D\xEF\xBA\xAD \xEF\xBB\xA5\xEF\xBA\x8E\xEF\xBA\x91\xEF\xBA\xAF", "\xEF\xBB\x82\xEF\xBA\x91\xEF\xBA\x8D\xEF\xBA\xAD \xEF\xAE\x8F\xEF\xBA\x92\xEF\xBA\xB3", "LoRa \xEF\xBA\xB2\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xAE\x90\xEF\xBA\xAE\xEF\xBB\x93", "CPU \xEF\xBA\xB2\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xAE\x90\xEF\xBA\xAE\xEF\xBB\x93", "\xEF\xBA\x96\xEF\xBB\x8B\xEF\xBA\x8E\xEF\xBA\xB3 \xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xAF\xBF\xEF\xBB\x88\xEF\xBB\xA8\xEF\xBA\x97", "Start application", "Sound settings", "Touch swipe", "Menu design" }, // FA
  { "Wi-Fi \xD7\x9C\xD7\x9E\xD7\xA9\xD7\x97", "\xD7\x9A\xD7\xA1\xD7\x9E \xD7\xAA\xD7\x95\xD7\xA8\xD7\x99\xD7\x94\xD7\x91", "\xD7\x94\xD7\xA8\xD7\x95\xD7\x90\xD7\xAA \xD7\x9F\xD7\x9E\xD7\x96", "\xD7\xA2\xD7\x92\xD7\x9E \xD7\x98\xD7\x98\xD7\xA8", "\xD7\xA2\xD7\x92\xD7\x9E \xD7\xAA\xD7\x95\xD7\xA9\xD7\x99\xD7\x92\xD7\xA8", "\xD7\x94\xD7\xA0\xD7\x99\xD7\xA2\xD7\x98 \xD7\x9D\xD7\xA8\xD7\x96", "\xD7\x9C\xD7\x9E\xD7\xA9\xD7\x97 \xD7\xAA\xD7\x95\xD7\xA8\xD7\x93\xD7\x92\xD7\x94", "\xD7\x94\xD7\x9E\xD7\x9B\xD7\xA9\xD7\x94 \xD7\x99\xD7\x90\xD7\xA0\xD7\xAA", "\xD7\xA7\xD7\xA9\xD7\x9E\xD7\x9E \xD7\xAA\xD7\xA4\xD7\xA9", "\xD7\xA7\xD7\xA9\xD7\x9E\xD7\x9E \xD7\x9F\xD7\x95\xD7\xA0\xD7\x92\xD7\xA1", "LoRa \xD7\xA8\xD7\x93\xD7\xAA", "CPU \xD7\xA8\xD7\x93\xD7\xAA", "\xD7\x9F\xD7\x95\xD7\xA2\xD7\xA9 \xD7\xAA\xD7\x95\xD7\xA8\xD7\x93\xD7\x92\xD7\x94", "Start application", "Sound settings", "Touch swipe", "Menu design" }, // HE
  { "Aliment. Wi-Fi", "Luminosit\xC3\xA9", "Dur\xC3\xA9""e \xC3\xA9""clairage", "Vibration tactile", "Sensibilit\xC3\xA9 tact.", "Courant charge", "Gestion \xC3\xA9nergie", "Condition r\xC3\xA9veil", "Langue interface", "Style interface", "Fr\xC3\xA9quence LoRa", "Fr\xC3\xA9quence CPU", "R\xC3\xA9glage horloge", "Appli d\xC3\xA9marrage", "Param. audio", "Glisser menu", "Design menu" }, // FR
  { "Wi-Fi Strom", "Display-Helligk.", "Display-Leuchtd.", "Touch-Vibration", "Touch-Empfindl.", "Ladestrom", "Energie-Einst.", "Weckbedingung", "Sprache", "Oberfl\xC3\xA4""chenstil", "LoRa-Frequenz", "CPU-Frequenz", "Uhreinstellungen", "Start-App", "Ton-Einstell.", "Wischgeste", "Men\xC3\xBC-Design" }, // DE
  { "Energia Wi-Fi", "Luminosit\xC3\xA0", "Tempo retroill.", "Vibrazione touch", "Sensibilit\xC3\xA0 touch", "Corrente carica", "Impost. energia", "Condiz. risveglio", "Lingua interf.", "Stile interf.", "Frequenza LoRa", "Frequenza CPU", "Impost. orologio", "App iniziale", "Impost. audio", "Scorri menu", "Design menu" }, // IT
  { "Energ\xC3\xAD""a Wi-Fi", "Brillo pantalla", "Tiempo de luz", "Vibraci\xC3\xB3n t\xC3\xA1""ctil", "Sensib. t\xC3\xA1""ctil", "Corriente carga", "Ajustes energ\xC3\xAD""a", "Cond. despertar", "Idioma interfaz", "Estilo interfaz", "Frecuencia LoRa", "Frecuencia CPU", "Ajustes reloj", "App de inicio", "Ajustes sonido", "Deslizar menu", "Dise\xC3\xB1o menu" }, // ES
  { "Zasilanie Wi-Fi", "Jasno\xC5\x9B\xC4\x87 ekranu", "Czas pod\xC5\x9Bwietl.", "Wibracja dotyku", "Czu\xC5\x82o\xC5\x9B\xC4\x87 dotyku", "Pr\xC4\x85""d \xC5\x82""adowania", "Zasilanie mod.", "Warunek wybudz.", "J\xC4\x99zyk interfejsu", "Styl interfejsu", "Cz\xC4\x99st. LoRa", "Cz\xC4\x99st. CPU", "Ustaw. zegara", "Aplik. startowa", "Ustaw. dzwieku", "Przesuw. menu", "Wygl\xC4\x85""d menu" }, // PL
};

const char* UI_LANG_NAMES[UI_LANG_COUNT][UI_LANG_COUNT] = {
  { "English", "Russian", "Chinese (Simp.)", "Arabic", "Persian", "Hebrew", "French", "German", "Italian", "Spanish", "Polish" }, // EN
  { "\xC0\xED\xE3\xEB\xE8\xE9\xF1\xEA\xE8\xE9", "\xD0\xF3\xF1\xF1\xEA\xE8\xE9", "\xCA\xE8\xF2\xE0\xE9\xF1\xEA\xE8\xE9 (\xF3\xEF\xF0.)", "\xC0\xF0\xE0\xE1\xF1\xEA\xE8\xE9", "\xD4\xE0\xF0\xF1\xE8", "\xC8\xE2\xF0\xE8\xF2", "\xD4\xF0\xE0\xED\xF6\xF3\xE7\xF1\xEA\xE8\xE9", "\xCD\xE5\xEC\xE5\xF6\xEA\xE8\xE9", "\xC8\xF2\xE0\xEB\xFC\xFF\xED\xF1\xEA\xE8\xE9", "\xC8\xF1\xEF\xE0\xED\xF1\xEA\xE8\xE9", "\xCF\xEE\xEB\xFC\xF1\xEA\xE8\xE9" }, // RU
  { "\xE8\x8B\xB1\xE8\xAF\xAD", "\xE4\xBF\x84\xE8\xAF\xAD", "\xE7\xAE\x80\xE4\xBD\x93\xE4\xB8\xAD\xE6\x96\x87", "\xE9\x98\xBF\xE6\x8B\x89\xE4\xBC\xAF\xE8\xAF\xAD", "\xE6\xB3\xA2\xE6\x96\xAF\xE8\xAF\xAD", "\xE5\xB8\x8C\xE4\xBC\xAF\xE6\x9D\xA5\xE8\xAF\xAD", "\xE6\xB3\x95\xE8\xAF\xAD", "\xE5\xBE\xB7\xE8\xAF\xAD", "\xE6\x84\x8F\xE5\xA4\xA7\xE5\x88\xA9\xE8\xAF\xAD", "\xE8\xA5\xBF\xE7\x8F\xAD\xE7\x89\x99\xE8\xAF\xAD", "\xE6\xB3\xA2\xE5\x85\xB0\xE8\xAF\xAD" }, // ZH
  { "\xEF\xBA\x94\xEF\xBB\xB3\xEF\xBA\xB0\xEF\xBB\xB4\xEF\xBB\xA0\xEF\xBA\xA0\xEF\xBB\xA7\xEF\xBB\xB9\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB3\xEF\xBB\xAD\xEF\xBA\xAE\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\x84\xEF\xBA\xB4\xEF\xBA\x92\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D \xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\xA8\xEF\xBB\xB4\xEF\xBA\xBC\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\x91\xEF\xBA\xAE\xEF\xBB\x8C\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB3\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\x94\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB3\xEF\xBA\xAE\xEF\xBA\x92\xEF\xBB\x8C\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBA\xB4\xEF\xBB\xA7\xEF\xBA\xAE\xEF\xBB\x94\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBB\xB7\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\x9F\xEF\xBA\x8E\xEF\xBB\x84\xEF\xBB\xB3\xEF\xBB\xB9\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB4\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xBA\x92\xEF\xBA\xB3\xEF\xBB\xB9\xEF\xBA\x8D", "\xEF\xBA\x94\xEF\xBB\xB3\xEF\xBA\xAA\xEF\xBB\xA8\xEF\xBB\x9F\xEF\xBB\xAE\xEF\xBA\x92\xEF\xBB\x9F\xEF\xBA\x8D" }, // AR
  { "\xEF\xAF\xBD\xEF\xBA\xB4\xEF\xAF\xBF\xEF\xBB\xA0\xEF\xAE\x95\xEF\xBB\xA7\xEF\xBA\x8D", "\xEF\xAF\xBD\xEF\xBA\xB3\xEF\xBB\xAD\xEF\xBA\xAD", "\xEF\xBB\xA9\xEF\xBA\xA9\xEF\xBA\x8E\xEF\xBA\xB3 \xEF\xAF\xBD\xEF\xBB\xA8\xEF\xAF\xBF\xEF\xAD\xBC", "\xEF\xAF\xBD\xEF\xBA\x91\xEF\xBA\xAE\xEF\xBB\x8B", "\xEF\xAF\xBD\xEF\xBA\xB3\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\x93", "\xEF\xAF\xBC\xEF\xBA\xAE\xEF\xBA\x92\xEF\xBB\x8B", "\xEF\xAF\xBC\xEF\xBB\xAE\xEF\xBA\xB4\xEF\xBB\xA7\xEF\xBA\x8D\xEF\xBA\xAE\xEF\xBB\x93", "\xEF\xAF\xBD\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x81", "\xEF\xAF\xBD\xEF\xAF\xBE\xEF\xBA\x8E\xEF\xAF\xBF\xEF\xBB\x9F\xEF\xBA\x8E\xEF\xBA\x98\xEF\xAF\xBE\xEF\xBA\x8D", "\xEF\xAF\xBD\xEF\xAF\xBE\xEF\xBA\x8E\xEF\xAF\xBF\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xAD\x99\xEF\xBA\xB3\xEF\xBA\x8D", "\xEF\xAF\xBD\xEF\xBB\xA7\xEF\xBA\x8E\xEF\xBA\x98\xEF\xBA\xB4\xEF\xBB\xAC\xEF\xBB\x9F" }, // FA
  { "\xD7\xAA\xD7\x99\xD7\x9C\xD7\x92\xD7\xA0\xD7\x90", "\xD7\xAA\xD7\x99\xD7\xA1\xD7\x95\xD7\xA8", "\xD7\x94\xD7\x98\xD7\x95\xD7\xA9\xD7\xA4 \xD7\xAA\xD7\x99\xD7\xA0\xD7\x99\xD7\xA1", "\xD7\xAA\xD7\x99\xD7\x91\xD7\xA8\xD7\xA2", "\xD7\xAA\xD7\x99\xD7\xA1\xD7\xA8\xD7\xA4", "\xD7\xAA\xD7\x99\xD7\xA8\xD7\x91\xD7\xA2", "\xD7\xAA\xD7\x99\xD7\xAA\xD7\xA4\xD7\xA8\xD7\xA6", "\xD7\xAA\xD7\x99\xD7\xA0\xD7\x9E\xD7\xA8\xD7\x92", "\xD7\xAA\xD7\x99\xD7\xA7\xD7\x9C\xD7\x98\xD7\x99\xD7\x90", "\xD7\xAA\xD7\x99\xD7\x93\xD7\xA8\xD7\xA4\xD7\xA1", "\xD7\xAA\xD7\x99\xD7\xA0\xD7\x9C\xD7\x95\xD7\xA4" }, // HE
  { "Anglais", "Russe", "Chinois (simp.)", "Arabe", "Persan", "H\xC3\xA9""breu", "Fran\xC3\xA7""ais", "Allemand", "Italien", "Espagnol", "Polonais" }, // FR
  { "Englisch", "Russisch", "Chinesisch", "Arabisch", "Persisch", "Hebr\xC3\xA4isch", "Franz\xC3\xB6sisch", "Deutsch", "Italienisch", "Spanisch", "Polnisch" }, // DE
  { "Inglese", "Russo", "Cinese (semp.)", "Arabo", "Persiano", "Ebraico", "Francese", "Tedesco", "Italiano", "Spagnolo", "Polacco" }, // IT
  { "Ingl\xC3\xA9s", "Ruso", "Chino (simp.)", "\xC3\x81rabe", "Persa", "Hebreo", "Franc\xC3\xA9s", "Alem\xC3\xA1n", "Italiano", "Espa\xC3\xB1ol", "Polaco" }, // ES
  { "Angielski", "Rosyjski", "Chi\xC5\x84ski (upr.)", "Arabski", "Perski", "Hebrajski", "Francuski", "Niemiecki", "W\xC5\x82oski", "Hiszpa\xC5\x84ski", "Polski" }, // PL
};

const char* UI_STYLE_NAMES[UI_LANG_COUNT][UI_STYLE_COUNT] = {
  { "Color", "Red", "Green", "Blue", "White", "Yellow", "Pink", "Cyan", "Orange", "White inverted", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corporation", "New Year theme" }, // EN
  { "\xD6\xE2\xE5\xF2\xED\xEE\xE9", "\xCA\xF0\xE0\xF1\xED\xFB\xE9", "\xC7\xE5\xEB\xE5\xED\xFB\xE9", "\xD1\xE8\xED\xE8\xE9", "\xC1\xE5\xEB\xFB\xE9", "\xC6\xE5\xEB\xF2\xFB\xE9", "\xD0\xEE\xE7\xEE\xE2\xFB\xE9", "\xC3\xEE\xEB\xF3\xE1\xEE\xE9", "\xCE\xF0\xE0\xED\xE6\xE5\xE2\xFB\xE9", "\xC1\xE5\xEB\xFB\xE9 \xE8\xED\xE2\xE5\xF0\xF2.", "\xCC\xE0\xF2\xF0\xE8\xF6\xE0", "\xCC\xE5\xF2\xF0\xEE 2033", "GTA (\xCC\xE0\xE9\xE0\xEC\xE8)", "Fallout (\xCF\xE8\xEF-\xC1\xEE\xE9)", "Umbrella Corporation", "\xCD\xEE\xE2\xEE\xE3\xEE\xE4\xED\xFF\xFF \xF2\xE5\xEC\xE0" }, // RU
  { "\xE5\xBD\xA9\xE8\x89\xB2", "\xE7\xBA\xA2\xE8\x89\xB2", "\xE7\xBB\xBF\xE8\x89\xB2", "\xE8\x93\x9D\xE8\x89\xB2", "\xE7\x99\xBD\xE8\x89\xB2", "\xE9\xBB\x84\xE8\x89\xB2", "\xE7\xB2\x89\xE8\x89\xB2", "\xE9\x9D\x92\xE8\x93\x9D\xE8\x89\xB2", "\xE6\xA9\x99\xE8\x89\xB2", "\xE5\x8F\x8D\xE8\x89\xB2\xE7\x99\xBD", "\xE9\xBB\x91\xE5\xAE\xA2\xE5\xB8\x9D\xE5\x9B\xBD", "\xE5\x9C\xB0\xE9\x93\x81 2033", "GTA (\xE8\xBF\x88\xE9\x98\xBF\xE5\xAF\x86)", "\xE8\xBE\x90\xE5\xB0\x84 (\xE5\x93\x94\xE5\x93\x94\xE5\xB0\x8F\xE5\xAD\x90)", "\xE4\xBF\x9D\xE6\x8A\xA4\xE4\xBC\x9E\xE5\x85\xAC\xE5\x8F\xB8", "\xE6\x96\xB0\xE5\xB9\xB4\xE4\xB8\xBB\xE9\xA2\x98" }, // ZH
  { "\xEF\xBB\xA5\xEF\xBB\xAE\xEF\xBB\xA0\xEF\xBB\xA3", "\xEF\xBA\xAE\xEF\xBB\xA4\xEF\xBA\xA3\xEF\xBA\x83", "\xEF\xBA\xAE\xEF\xBB\x80\xEF\xBA\xA7\xEF\xBA\x83", "\xEF\xBB\x95\xEF\xBA\xAD\xEF\xBA\xAF\xEF\xBA\x83", "\xEF\xBA\xBE\xEF\xBB\xB4\xEF\xBA\x91\xEF\xBA\x83", "\xEF\xBA\xAE\xEF\xBB\x94\xEF\xBA\xBB\xEF\xBA\x83", "\xEF\xBB\xB1\xEF\xBA\xA9\xEF\xBA\xAD\xEF\xBB\xAD", "\xEF\xBB\xB1\xEF\xBB\xAD\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xBA\xB3", "\xEF\xBB\xB2\xEF\xBB\x9F\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBA\x97\xEF\xBA\xAE\xEF\xBA\x91", "\xEF\xBA\xB1\xEF\xBB\xAE\xEF\xBB\x9C\xEF\xBB\x8C\xEF\xBB\xA3 \xEF\xBA\xBE\xEF\xBB\xB4\xEF\xBA\x91\xEF\xBA\x83", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "New Year" }, // AR
  { "\xEF\xAF\xBD\xEF\xAE\x95\xEF\xBB\xA7\xEF\xBA\xAD", "\xEF\xBA\xB0\xEF\xBB\xA3\xEF\xBA\xAE\xEF\xBB\x97", "\xEF\xBA\xB0\xEF\xBA\x92\xEF\xBA\xB3", "\xEF\xAF\xBD\xEF\xBA\x91\xEF\xBA\x81", "\xEF\xBA\xAA\xEF\xAF\xBF\xEF\xBB\x94\xEF\xBA\xB3", "\xEF\xBA\xA9\xEF\xBA\xAD\xEF\xBA\xAF", "\xEF\xAF\xBD\xEF\xBA\x97\xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBA\xBB", "\xEF\xAF\xBC\xEF\xBA\x8D\xEF\xBB\xA9\xEF\xBA\xAF\xEF\xBB\xAD\xEF\xBA\xAE\xEF\xAF\xBF\xEF\xBB\x93", "\xEF\xAF\xBD\xEF\xBA\xA0\xEF\xBB\xA7\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBB\xA7", "\xEF\xBA\xB1\xEF\xBB\xAE\xEF\xAE\x91\xEF\xBB\x8C\xEF\xBB\xA3 \xEF\xBA\xAA\xEF\xAF\xBF\xEF\xBB\x94\xEF\xBA\xB3", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "New Year" }, // FA
  { "\xD7\x99\xD7\xA0\xD7\x95\xD7\xA2\xD7\x91\xD7\xA6", "\xD7\x9D\xD7\x95\xD7\x93\xD7\x90", "\xD7\xA7\xD7\x95\xD7\xA8\xD7\x99", "\xD7\x9C\xD7\x95\xD7\x97\xD7\x9B", "\xD7\x9F\xD7\x91\xD7\x9C", "\xD7\x91\xD7\x95\xD7\x94\xD7\xA6", "\xD7\x93\xD7\x95\xD7\xA8\xD7\x95", "\xD7\x9F\xD7\x90\xD7\x99\xD7\xA6", "\xD7\x9D\xD7\x95\xD7\xAA\xD7\x9B", "\xD7\x9A\xD7\x95\xD7\xA4\xD7\x94 \xD7\x9F\xD7\x91\xD7\x9C", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "New Year" }, // HE
  { "Couleur", "Rouge", "Vert", "Bleu", "Blanc", "Jaune", "Rose", "Cyan", "Orange", "Blanc inv.", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "Nouvel An" }, // FR
  { "Farbig", "Rot", "Gr\xC3\xBCn", "Blau", "Wei\xC3\x9F", "Gelb", "Rosa", "Cyan", "Orange", "Wei\xC3\x9F inv.", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "Neujahrsthema" }, // DE
  { "Colore", "Rosso", "Verde", "Blu", "Bianco", "Giallo", "Rosa", "Ciano", "Arancio", "Bianco inv.", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "Capodanno" }, // IT
  { "Color", "Rojo", "Verde", "Azul", "Blanco", "Amarillo", "Rosa", "Cian", "Naranja", "Blanco inv.", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "A\xC3\xB1o Nuevo" }, // ES
  { "Kolor", "Czerwony", "Zielony", "Niebieski", "Bia\xC5\x82y", "\xC5\xBB\xC3\xB3\xC5\x82ty", "R\xC3\xB3\xC5\xBCowy", "B\xC5\x82\xC4\x99kitny", "Pomara\xC5\x84""cz.", "Bia\xC5\x82y odwr.", "Matrix", "Metro 2033", "GTA (Miami)", "Fallout (Pip-Boy)", "Umbrella Corp.", "Nowy Rok" }, // PL
};

enum UiStrId : uint8_t {
  UIS_OK = 0,
  UIS_CANCEL = 1,
  UIS_ON = 2,
  UIS_OFF = 3,
  UIS_ENABLED = 4,
  UIS_DISABLED = 5,
  UIS_NEVER_OFF = 6,
  UIS_SEC_UNIT = 7,
  UIS_WIFI_ENABLED = 8,
  UIS_WIFI_AUTO = 9,
  UIS_GLOBAL_RADIO_ON = 10,
  UIS_GLOBAL_RADIO_OFF = 11,
  UIS_AUTO_JOIN_ON = 12,
  UIS_AUTO_JOIN_OFF = 13,
  UIS_WAKE_GESTURE = 14,
  UIS_TAP2 = 15,
  UIS_TAP3 = 16,
  UIS_WAKE_TOUCH = 17,
  UIS_WAKE_BMA423 = 18,
  UIS_WAKE_BUTTON = 19,
  UIS_WAKE_MIN_ONE = 20,
  UIS_GPS_POWER = 21,
  UIS_LORA_POWER = 22,
  UIS_AXP_LIMIT = 23,
  UIS_AXP_RAILS = 24,
  UIS_TAP_SHORT = 25,
  UIS_CSI_WIFI_DISABLED = 26,
  UIS_CSI_ENABLE_HINT = 27,
  UIS_CSI_STILL = 28,
  UIS_CSI_MOTION = 29,
  UIS_CSI_TITLE = 30,
  UIS_CSI_BASELINE = 31,
  UIS_COUNT = 32
};

const char* UI_STR[UI_LANG_COUNT][UIS_COUNT] = {
  { "OK", "Cancel", "ON", "OFF", "ENABLED", "DISABLED", "NEVER OFF", "s", "Wi-Fi enabled", "Wi-Fi autoconnect", "Global radio ON", "Global radio OFF", "Auto-join ON", "Auto-join OFF", "Screen wake gesture:", "2x TAP", "3x TAP", "Touch", "BMA423", "Button", "Select at least 1 wake source", "GPS power", "LoRa power", "AXP2101 battery limit", "AXP2101 LDO rails", "tap", "Wi-Fi is disabled", "Enable in Settings -> Wi-Fi power", "STILL", "MOTION!", "CSI Motion", "Baseline" }, // EN
  { "OK", "\xCE\xF2\xEC\xE5\xED\xE0", "\xC2\xCA\xCB", "\xC2\xDB\xCA\xCB", "\xC2\xCA\xCB\xDE\xD7\xC5\xCD\xCE", "\xC2\xDB\xCA\xCB\xDE\xD7\xC5\xCD\xCE", "\xC2\xD1\xC5\xC3\xC4\xC0 \xC2\xCA\xCB", "\xF1", "Wi-Fi \xE2\xEA\xEB\xFE\xF7\xE5\xED", "\xC0\xE2\xF2\xEE\xEF\xEE\xE4\xEA\xEB\xFE\xF7\xE5\xED\xE8\xE5", "\xD0\xE0\xE4\xE8\xEE\xEC\xEE\xE4\xF3\xEB\xFC \xC2\xCA\xCB", "\xD0\xE0\xE4\xE8\xEE\xEC\xEE\xE4\xF3\xEB\xFC \xC2\xDB\xCA\xCB", "\xC0\xE2\xF2\xEE\xEF\xEE\xE4\xEA\xEB. \xC2\xCA\xCB", "\xC0\xE2\xF2\xEE\xEF\xEE\xE4\xEA\xEB. \xC2\xDB\xCA\xCB", "\xC6\xE5\xF1\xF2 \xEF\xF0\xEE\xE1\xF3\xE6\xE4\xE5\xED\xE8\xFF:", "2x \xD2\xC0\xCF", "3x \xD2\xC0\xCF", "\xD2\xE0\xF7\xF1\xEA\xF0\xE8\xED", "BMA423", "\xCA\xED\xEE\xEF\xEA\xE0", "\xC2\xFB\xE1\xE5\xF0\xE8\xF2\xE5 \xEC\xE8\xED. 1 \xE8\xF1\xF2\xEE\xF7\xED\xE8\xEA", "\xCF\xE8\xF2\xE0\xED\xE8\xE5 GPS", "\xCF\xE8\xF2\xE0\xED\xE8\xE5 LoRa", "\xCB\xE8\xEC\xE8\xF2 \xE1\xE0\xF2\xE0\xF0\xE5\xE8 AXP2101", "\xCB\xE8\xED\xE8\xE8 LDO AXP2101", "\xF2\xE0\xEF", "Wi-Fi \xE2\xFB\xEA\xEB\xFE\xF7\xE5\xED", "\xC2\xEA\xEB\xFE\xF7\xE8\xF2\xE5 \xE2 \xCD\xE0\xF1\xF2\xF0\xEE\xE9\xEA\xE0\xF5", "\xCF\xCE\xCA\xCE\xC9", "\xC4\xC2\xC8\xC6\xC5\xCD\xC8\xC5", "\xC4\xE2\xE8\xE6\xE5\xED\xE8\xE5 CSI", "\xC1\xE0\xE7\xE0" }, // RU
  { "\xE7\xA1\xAE\xE5\xAE\x9A", "\xE5\x8F\x96\xE6\xB6\x88", "\xE5\xBC\x80", "\xE5\x85\xB3", "\xE5\xB7\xB2\xE5\xBC\x80\xE5\x90\xAF", "\xE5\xB7\xB2\xE5\x85\xB3\xE9\x97\xAD", "\xE5\xB8\xB8\xE4\xBA\xAE", "\xE7\xA7\x92", "Wi-Fi \xE5\xBC\x80\xE5\x85\xB3", "\xE8\x87\xAA\xE5\x8A\xA8\xE8\xBF\x9E\xE6\x8E\xA5", "\xE6\x97\xA0\xE7\xBA\xBF\xE5\xB7\xB2\xE5\xBC\x80\xE5\x90\xAF", "\xE6\x97\xA0\xE7\xBA\xBF\xE5\xB7\xB2\xE5\x85\xB3\xE9\x97\xAD", "\xE8\x87\xAA\xE5\x8A\xA8\xE8\xBF\x9E\xE6\x8E\xA5\xE5\xBC\x80", "\xE8\x87\xAA\xE5\x8A\xA8\xE8\xBF\x9E\xE6\x8E\xA5\xE5\x85\xB3", "\xE5\x94\xA4\xE9\x86\x92\xE6\x89\x8B\xE5\x8A\xBF:", "\xE5\x8F\x8C\xE5\x87\xBB", "\xE4\xB8\x89\xE5\x87\xBB", "\xE8\xA7\xA6\xE6\x8E\xA7\xE5\xB1\x8F", "BMA423", "\xE6\x8C\x89\xE9\x94\xAE", "\xE8\x87\xB3\xE5\xB0\x91\xE9\x80\x89\xE6\x8B\xA9""1\xE9\xA1\xB9", "GPS \xE7\x94\xB5\xE6\xBA\x90", "LoRa \xE7\x94\xB5\xE6\xBA\x90", "AXP2101 \xE9\x99\x90\xE6\xB5\x81", "AXP2101 \xE4\xBE\x9B\xE7\x94\xB5", "\xE5\x87\xBB", "Wi-Fi \xE5\xB7\xB2\xE5\x85\xB3\xE9\x97\xAD", "\xE8\xAF\xB7\xE5\x9C\xA8\xE8\xAE\xBE\xE7\xBD\xAE\xE4\xB8\xAD\xE5\xBC\x80\xE5\x90\xAF", "\xE9\x9D\x99\xE6\xAD\xA2", "\xE7\xA7\xBB\xE5\x8A\xA8!", "CSI \xE7\xA7\xBB\xE5\x8A\xA8", "\xE6\xA0\xA1\xE5\x87\x86\xE5\x9F\xBA\xE5\x87\x86" }, // ZH
  { "\xEF\xBB\x96\xEF\xBB\x93\xEF\xBA\x8D\xEF\xBB\xAE\xEF\xBB\xA3", "\xEF\xBA\x80\xEF\xBA\x8E\xEF\xBB\x90\xEF\xBB\x9F\xEF\xBA\x87", "\xEF\xBB\x9E\xEF\xBB\xB4\xEF\xBB\x90\xEF\xBA\xB8\xEF\xBA\x97", "\xEF\xBB\x91\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xB3\xEF\xBA\x87", "\xEF\xBB\x9E\xEF\xBB\x8C\xEF\xBB\x94\xEF\xBB\xA3", "\xEF\xBB\x9E\xEF\xBB\x84\xEF\xBB\x8C\xEF\xBB\xA3", "\xEF\xBB\xA2\xEF\xBA\x8B\xEF\xBA\x8D\xEF\xBA\xA9", "\xEF\xBA\x99", "Wi-Fi \xEF\xBB\x9E\xEF\xBB\xB4\xEF\xBB\x8C\xEF\xBB\x94\xEF\xBA\x97", "\xEF\xBB\xB2\xEF\xBA\x8B\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xA0\xEF\xBA\x97 \xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBA\xBC\xEF\xBA\x97\xEF\xBA\x8D", "\xEF\xBB\x9E\xEF\xBB\xA4\xEF\xBB\x8C\xEF\xBB\xB3 \xEF\xBB\xB2\xEF\xBB\x9C\xEF\xBB\xA0\xEF\xBA\xB3\xEF\xBB\xBC\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x92\xEF\xBB\x97\xEF\xBB\xAE\xEF\xBA\x98\xEF\xBB\xA3 \xEF\xBB\xB2\xEF\xBB\x9C\xEF\xBB\xA0\xEF\xBA\xB3\xEF\xBB\xBC\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBB\x9E\xEF\xBB\xA4\xEF\xBB\x8C\xEF\xBB\xB3 \xEF\xBB\xB2\xEF\xBA\x8B\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xA0\xEF\xBA\x97", "\xEF\xBB\x92\xEF\xBB\x97\xEF\xBB\xAE\xEF\xBA\x98\xEF\xBB\xA3 \xEF\xBB\xB2\xEF\xBA\x8B\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xA0\xEF\xBA\x97", ":\xEF\xBB\x85\xEF\xBA\x8E\xEF\xBB\x98\xEF\xBB\xB3\xEF\xBB\xB9\xEF\xBA\x8D \xEF\xBA\x93\xEF\xBA\x80\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xBB\xB3\xEF\xBA\x87", "\xEF\xBB\xA5\xEF\xBA\x8E\xEF\xBA\x97\xEF\xBA\xAE\xEF\xBB\x98\xEF\xBB\xA7", "\xEF\xBA\x95\xEF\xBA\x8D\xEF\xBA\xAE\xEF\xBB\x98\xEF\xBB\xA7 3", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\xA0\xEF\xBB\x9F\xEF\xBA\x8D", "BMA423", "\xEF\xBA\xAD\xEF\xBA\xB0\xEF\xBB\x9F\xEF\xBA\x8D", "\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBA\xA3\xEF\xBA\x8D\xEF\xBB\xAD \xEF\xBA\x8D\xEF\xBA\xAD\xEF\xBA\xAA\xEF\xBA\xBC\xEF\xBB\xA3 \xEF\xBA\xAE\xEF\xBA\x98\xEF\xBA\xA7\xEF\xBA\x8D", "GPS \xEF\xBA\x94\xEF\xBB\x97\xEF\xBA\x8E\xEF\xBB\x83", "LoRa \xEF\xBA\x94\xEF\xBB\x97\xEF\xBA\x8E\xEF\xBB\x83", "AXP2101 \xEF\xBB\xA6\xEF\xBA\xA4\xEF\xBA\xB7 \xEF\xBA\xAA\xEF\xBA\xA3", "AXP2101 \xEF\xBA\x94\xEF\xBB\x97\xEF\xBA\x8E\xEF\xBB\x83", "\xEF\xBA\x93\xEF\xBA\xAE\xEF\xBB\x98\xEF\xBB\xA7", "\xEF\xBB\x92\xEF\xBB\x97\xEF\xBB\xAE\xEF\xBA\x98\xEF\xBB\xA3 Wi-Fi", "\xEF\xBA\x95\xEF\xBA\x8D\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBB\x8B\xEF\xBB\xB9\xEF\xBA\x8D \xEF\xBB\xA6\xEF\xBB\xA3 \xEF\xBB\x9E\xEF\xBB\x8C\xEF\xBB\x93", "\xEF\xBB\xA5\xEF\xBB\xAE\xEF\xBB\x9C\xEF\xBA\xB3", "!\xEF\xBA\x94\xEF\xBB\x9B\xEF\xBA\xAE\xEF\xBA\xA3", "CSI \xEF\xBA\x94\xEF\xBB\x9B\xEF\xBA\xAE\xEF\xBA\xA3", "\xEF\xBB\x8A\xEF\xBA\x9F\xEF\xBA\xAE\xEF\xBB\xA4\xEF\xBB\x9F\xEF\xBA\x8D" }, // AR
  { "\xEF\xBA\xAA\xEF\xAF\xBF\xEF\xAF\xBE\xEF\xBA\x8E\xEF\xBA\x97", "\xEF\xBB\xAE\xEF\xBB\x90\xEF\xBB\x9F", "\xEF\xBB\xA6\xEF\xBA\xB7\xEF\xBB\xAD\xEF\xBA\xAD", "\xEF\xBA\xB5\xEF\xBB\xAE\xEF\xBB\xA3\xEF\xBA\x8E\xEF\xBA\xA7", "\xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBB\x8C\xEF\xBB\x93", "\xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBB\x8C\xEF\xBB\x93\xEF\xBA\xAE\xEF\xAF\xBF\xEF\xBB\x8F", "\xEF\xBB\xA6\xEF\xBA\xB7\xEF\xBB\xAD\xEF\xBA\xAD \xEF\xBB\xAA\xEF\xBA\xB8\xEF\xAF\xBF\xEF\xBB\xA4\xEF\xBB\xAB", "\xEF\xBA\x99", "Wi-Fi \xEF\xAF\xBC\xEF\xBA\xAF\xEF\xBA\x8E\xEF\xBA\xB3\xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBB\x8C\xEF\xBB\x93", "\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xAE\x90\xEF\xBA\xA9\xEF\xBB\xAE\xEF\xBA\xA7 \xEF\xBB\x9D\xEF\xBA\x8E\xEF\xBA\xBC\xEF\xBA\x97\xEF\xBA\x8D", "\xEF\xBB\xA6\xEF\xBA\xB7\xEF\xBB\xAD\xEF\xBA\xAD \xEF\xBB\xAE\xEF\xAF\xBE\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAD", "\xEF\xBA\xB5\xEF\xBB\xAE\xEF\xBB\xA3\xEF\xBA\x8E\xEF\xBA\xA7 \xEF\xBB\xAE\xEF\xAF\xBE\xEF\xBA\xA9\xEF\xBA\x8D\xEF\xBA\xAD", "\xEF\xBB\xA6\xEF\xBA\xB7\xEF\xBB\xAD\xEF\xBA\xAD \xEF\xBA\xAD\xEF\xBA\x8E\xEF\xAE\x90\xEF\xBA\xA9\xEF\xBB\xAE\xEF\xBA\xA7", "\xEF\xBA\xB5\xEF\xBB\xAE\xEF\xBB\xA3\xEF\xBA\x8E\xEF\xBA\xA7 \xEF\xBA\xAD\xEF\xBA\x8E\xEF\xAE\x90\xEF\xBA\xA9\xEF\xBB\xAE\xEF\xBA\xA7", ":\xEF\xAF\xBC\xEF\xBA\xAD\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xAF\xBF\xEF\xBA\x91 \xEF\xBA\x96\xEF\xBA\xB3\xEF\xAE\x8A", "\xEF\xBB\xAA\xEF\xBA\x91\xEF\xBA\xAE\xEF\xBA\xBF \xDB\xB2", "\xEF\xBB\xAA\xEF\xBA\x91\xEF\xBA\xAE\xEF\xBA\xBF \xDB\xB3", "\xEF\xBA\xB2\xEF\xBB\xA4\xEF\xBB\x9F", "BMA423", "\xEF\xBB\xAA\xEF\xBB\xA4\xEF\xAE\x90\xEF\xBA\xA9", "\xEF\xBA\xA9\xEF\xBA\xAD\xEF\xBB\xAE\xEF\xBB\xA3 \xDB\xB1 \xEF\xBB\x9E\xEF\xBB\x97\xEF\xBA\x8D\xEF\xBA\xAA\xEF\xBA\xA3", "GPS \xEF\xBB\x95\xEF\xBA\xAE\xEF\xBA\x91", "LoRa \xEF\xBB\x95\xEF\xBA\xAE\xEF\xBA\x91", "AXP2101 \xEF\xAE\x8A\xEF\xBA\xAD\xEF\xBA\x8E\xEF\xBA\xB7 \xEF\xBA\xAA\xEF\xBA\xA3", "AXP2101 \xEF\xBB\x81\xEF\xBB\xAE\xEF\xBB\x84\xEF\xBA\xA7", "\xEF\xBB\xAA\xEF\xBA\x91\xEF\xBA\xAE\xEF\xBA\xBF", "\xEF\xBA\x96\xEF\xBA\xB3\xEF\xBA\x8D \xEF\xBA\xB5\xEF\xBB\xAE\xEF\xBB\xA3\xEF\xBA\x8E\xEF\xBA\xA7 Wi-Fi", "\xEF\xBA\xAA\xEF\xAF\xBF\xEF\xBB\xA8\xEF\xAE\x90 \xEF\xBB\xA6\xEF\xBA\xB7\xEF\xBB\xAD\xEF\xBA\xAD \xEF\xBA\x95\xEF\xBA\x8E\xEF\xBB\xA4\xEF\xAF\xBF\xEF\xBB\x88\xEF\xBB\xA8\xEF\xBA\x97 \xEF\xBA\xAD\xEF\xBA\xA9", "\xEF\xBA\x96\xEF\xBA\x91\xEF\xBA\x8E\xEF\xBA\x9B", "!\xEF\xBA\x96\xEF\xAE\x90\xEF\xBA\xAE\xEF\xBA\xA3", "CSI \xEF\xBA\x96\xEF\xAE\x90\xEF\xBA\xAE\xEF\xBA\xA3", "\xEF\xBB\x8A\xEF\xBA\x9F\xEF\xBA\xAE\xEF\xBB\xA3" }, // FA
  { "\xD7\xA8\xD7\x95\xD7\xA9\xD7\x99\xD7\x90", "\xD7\x9C\xD7\x95\xD7\x98\xD7\x99\xD7\x91", "\xD7\x9C\xD7\x99\xD7\xA2\xD7\xA4", "\xD7\x99\xD7\x95\xD7\x91\xD7\x9B", "\xD7\x9C\xD7\xA2\xD7\xA4\xD7\x95\xD7\x9E", "\xD7\xAA\xD7\x91\xD7\xA9\xD7\x95\xD7\x9E", "\xD7\xA7\xD7\x9C\xD7\x95\xD7\x93 \xD7\x93\xD7\x99\xD7\x9E\xD7\xAA", "\xD7\xA9", "Wi-Fi \xD7\xAA\xD7\x9C\xD7\xA2\xD7\xA4\xD7\x94", "\xD7\x99\xD7\x98\xD7\x9E\xD7\x95\xD7\x98\xD7\x95\xD7\x90 \xD7\xA8\xD7\x95\xD7\x91\xD7\x99\xD7\x97", "\xD7\x9C\xD7\x99\xD7\xA2\xD7\xA4 \xD7\x95\xD7\x99\xD7\x93\xD7\xA8", "\xD7\x99\xD7\x95\xD7\x91\xD7\x9B \xD7\x95\xD7\x99\xD7\x93\xD7\xA8", "\xD7\x9C\xD7\x99\xD7\xA2\xD7\xA4 \xD7\x99\xD7\x98\xD7\x9E\xD7\x95\xD7\x98\xD7\x95\xD7\x90", "\xD7\x99\xD7\x95\xD7\x91\xD7\x9B \xD7\x99\xD7\x98\xD7\x9E\xD7\x95\xD7\x98\xD7\x95\xD7\x90", ":\xD7\x94\xD7\x9E\xD7\x9B\xD7\xA9\xD7\x94 \xD7\xAA\xD7\x95\xD7\x95\xD7\x97\xD7\x9E", "\xD7\xAA\xD7\x95\xD7\xA9\xD7\xA7\xD7\x94 2", "\xD7\xAA\xD7\x95\xD7\xA9\xD7\xA7\xD7\x94 3", "\xD7\xA2\xD7\x92\xD7\x9E", "BMA423", "\xD7\xA8\xD7\x95\xD7\xAA\xD7\xA4\xD7\x9B", "1 \xD7\xA8\xD7\x95\xD7\xA7\xD7\x9E \xD7\xAA\xD7\x95\xD7\x97\xD7\xA4\xD7\x9C \xD7\xA8\xD7\x97\xD7\x91", "GPS \xD7\x9C\xD7\x9E\xD7\xA9\xD7\x97", "LoRa \xD7\x9C\xD7\x9E\xD7\xA9\xD7\x97", "AXP2101 \xD7\xAA\xD7\x9C\xD7\x91\xD7\x92\xD7\x9E", "AXP2101 \xD7\x99\xD7\x95\xD7\x95\xD7\xA7", "\xD7\x94\xD7\xA9\xD7\xA7\xD7\x94", "\xD7\x99\xD7\x95\xD7\x91\xD7\x9B Wi-Fi", "\xD7\xAA\xD7\x95\xD7\xA8\xD7\x93\xD7\x92\xD7\x94\xD7\x91 \xD7\x9C\xD7\xA2\xD7\xA4\xD7\x94", "\xD7\x94\xD7\x97\xD7\x95\xD7\xA0\xD7\x9E", "!\xD7\x94\xD7\xA2\xD7\x95\xD7\xA0\xD7\xAA", "CSI \xD7\xAA\xD7\xA2\xD7\x95\xD7\xA0\xD7\xAA", "\xD7\xA1\xD7\x99\xD7\xA1\xD7\x91" }, // HE
  { "OK", "Annuler", "OUI", "NON", "ACTIV\xC3\x89", "D\xC3\x89SACTIV\xC3\x89", "TOUJOURS", "s", "Wi-Fi activ\xC3\xA9", "Auto-connexion", "Radio activ\xC3\xA9""e", "Radio coup\xC3\xA9""e", "Auto-conn. OUI", "Auto-conn. NON", "Geste r\xC3\xA9veil:", "2x TAP", "3x TAP", "Tactile", "BMA423", "Bouton", "Min. 1 source requise", "Alim. GPS", "Alim. LoRa", "Limite batt. AXP2101", "Rails LDO AXP2101", "tap", "Wi-Fi d\xC3\xA9sactiv\xC3\xA9", "Activer dans Param\xC3\xA8tres", "CALME", "MOUVEMENT!", "Mouvement CSI", "Base" }, // FR
  { "OK", "Abbrechen", "EIN", "AUS", "AKTIV", "INAKTIV", "IMMER AN", "s", "Wi-Fi aktiv", "Auto-Verbind.", "Funk EIN", "Funk AUS", "Auto-Verb. EIN", "Auto-Verb. AUS", "Weckgeste:", "2x TIPP", "3x TIPP", "Touch", "BMA423", "Taste", "Mind. 1 Quelle w\xC3\xA4hlen", "GPS-Strom", "LoRa-Strom", "AXP2101 Akkulimit", "AXP2101 LDO-Leit.", "tipp", "Wi-Fi ist aus", "In Einstell. aktivieren", "RUHIG", "BEWEGUNG!", "CSI Bewegung", "Basis" }, // DE
  { "OK", "Annulla", "ON", "OFF", "ATTIVO", "DISATTIVO", "SEMPRE ON", "s", "Wi-Fi attivo", "Auto-conness.", "Radio ON", "Radio OFF", "Auto-conn. ON", "Auto-conn. OFF", "Gesto risveglio:", "2x TOCCO", "3x TOCCO", "Touch", "BMA423", "Tasto", "Seleziona alm. 1 fonte", "Alim. GPS", "Alim. LoRa", "Limite batt. AXP2101", "Linee LDO AXP2101", "toc", "Wi-Fi disattivo", "Attiva in Impostazioni", "FERMO", "MOVIMENTO!", "Moto CSI", "Base" }, // IT
  { "OK", "Cancelar", "ON", "OFF", "ACTIVADO", "DESACTIV.", "SIEMPRE", "s", "Wi-Fi activo", "Autoconexi\xC3\xB3n", "Radio ON", "Radio OFF", "Auto-con. ON", "Auto-con. OFF", "Gesto despertar:", "2x TOQUE", "3x TOQUE", "T\xC3\xA1""ctil", "BMA423", "Bot\xC3\xB3n", "Elija m\xC3\xADn. 1 fuente", "Energ\xC3\xAD""a GPS", "Energ\xC3\xAD""a LoRa", "L\xC3\xADmite bat. AXP2101", "L\xC3\xADneas LDO AXP2101", "toq", "Wi-Fi desactivado", "Activar en Ajustes", "QUIETO", "\xC2\xA1MOVIM.!", "Mov. CSI", "Base" }, // ES
  { "OK", "Anuluj", "W\xC5\x81", "WY\xC5\x81", "W\xC5\x81\xC4\x84""CZONE", "WY\xC5\x81\xC4\x84""CZONE", "ZAWSZE W\xC5\x81", "s", "Wi-Fi w\xC5\x82\xC4\x85""czone", "Auto-\xC5\x82\xC4\x85""czenie", "Radio W\xC5\x81", "Radio WY\xC5\x81", "Auto-po\xC5\x82. W\xC5\x81", "Auto-po\xC5\x82. WY\xC5\x81", "Gest wybudzania:", "2x STUK", "3x STUK", "Dotyk", "BMA423", "Przycisk", "Wybierz min. 1 \xC5\xBAr\xC3\xB3""d\xC5\x82o", "Zasilanie GPS", "Zasilanie LoRa", "Limit bat. AXP2101", "Linie LDO AXP2101", "stuk", "Wi-Fi wy\xC5\x82\xC4\x85""czone", "W\xC5\x82\xC4\x85""cz w Ustawieniach", "SPOK\xC3\x93J", "RUCH!", "Ruch CSI", "Baza" }, // PL
};

inline bool uiLangUses16pxGlyphs(uint8_t lang) {
  return (lang == UI_LANG_ZH || lang == UI_LANG_AR || lang == UI_LANG_FA || lang == UI_LANG_HE);
}

inline const char* uiStr(UiStrId id) {
  uint8_t l = (settingUiLang < UI_LANG_COUNT) ? settingUiLang : UI_LANG_EN;
  return UI_STR[l][(uint8_t)id];
}

// Boot splash and boot vibration durations (milliseconds)
#define BOOT_VIBRATION_MS 250UL
#define BOOT_SPLASH_MS    1000UL

// Color palette (RGB565)
#define COLOR_BG          0x0842  // Dark navy/slate background
#define COLOR_TOPBAR      0x10A4  // Top status bar background
#define COLOR_HEX_FILL    0x1926  // Inactive hexagon fill
#define COLOR_HEX_ACTIVE  0x1A6B  // Active hexagon fill
#define COLOR_HEX_BORDER  0x4C99  // Hexagon border outline
#define COLOR_ACCENT      0x07FF  // Cyan accent
#define COLOR_WARN        0xFD20  // Orange accent (edit mode)
#define COLOR_TEXT        0xFFFF  // White text
#define COLOR_SUBTEXT     0xAD55  // Light gray subtext
#define COLOR_GREEN       0x2689  // Green (battery indicator / GPS fix / IR send)
#define COLOR_RED         0xF986  // Red (close X button / reset / weekends)
#define COLOR_ORANGE      0xFD20  // Orange (BMA423 temperature trace)
#define COLOR_YELLOW      0xFFE0  // Yellow (AXP2101 temperature trace)

// Forward declaration for use in drawCalendarScreen()
uint8_t getDaysInMonth(uint8_t month, uint16_t year);

// ============================================================================
// 4. AXP2101 PMU, PCF8563 RTC, DRV2605L HAPTIC DRIVER, AND BMA423 I2C HELPERS
// ============================================================================

// Write a single byte to an I2C device register
void writeRegI2C(TwoWire &wire, uint8_t devAddr, uint8_t regAddr, uint8_t data) {
  wire.beginTransmission(devAddr);
  wire.write(regAddr);
  wire.write(data);
  wire.endTransmission();
}

// Read a single byte from an I2C device register
uint8_t readRegI2C(TwoWire &wire, uint8_t devAddr, uint8_t regAddr) {
  wire.beginTransmission(devAddr);
  wire.write(regAddr);
  if (wire.endTransmission(false) != 0) return 0;
  if (wire.requestFrom(devAddr, (uint8_t)1) != 1) return 0;
  return wire.read();
}

// Map charge current (100/200/300/400 mA) to AXP2101 ICC_CHG_SET register 0x62 bits [4:0]
uint8_t chargeCurrentToAxpReg(uint16_t ma) {
  switch (ma) {
    case 100: return 0x04;
    case 300: return 0x09;
    case 400: return 0x0A;
    case 200:
    default:  return 0x08;
  }
}

// AXP2101 LDO_ONOFF_CTRL0 (reg 0x90) rail bit definitions
#define AXP2101_LDO0_CORE_MASK        0x07  // ALDO1(0x01) | ALDO2(0x02) | ALDO3(0x04)
#define AXP2101_LDO0_ALDO4_LORA_MASK  0x08  // ALDO4 (bit 3): LoRa SX1262 VDD
#define AXP2101_LDO0_BLDO1_GPS_MASK   0x10  // BLDO1 (bit 4): GPS MIA-M10Q VDD
#define AXP2101_LDO0_BLDO2_MASK       0x20  // BLDO2 (bit 5): DRV2605L / AVDD
#define AXP2101_LDO0_DLDO1_SPK_MASK   0x80  // DLDO1 (bit 7): MAX98357A speaker amp SPK_VDD
#define AXP2101_LDO0_ACTIVE_BASE_MASK (AXP2101_LDO0_CORE_MASK | AXP2101_LDO0_BLDO2_MASK) // 0x27 (DLDO1 OFF by default)

// Forward declarations for Voice Recorder audio flags & shutdown (defined in app_voice_recorder.h)
extern volatile bool voiceRecorderRecording;
extern volatile bool voiceRecorderPlaying;
void stopVoiceRecorderAll();

// Gate MAX98357A speaker amplifier power (AXP2101 DLDO1, reg 0x90 bit 7) on demand
void setSpeakerAmpPower(bool enable) {
  uint8_t ldoEn = readRegI2C(Wire, AXP2101_ADDR, 0x90);
  if (enable) {
    ldoEn |= AXP2101_LDO0_DLDO1_SPK_MASK;
  } else {
    ldoEn &= (uint8_t)(~AXP2101_LDO0_DLDO1_SPK_MASK);
  }
  writeRegI2C(Wire, AXP2101_ADDR, 0x90, ldoEn);
  speakerAmpPowered = enable;
}

// Keep MAX98357A DLDO1 powered only while an audio playback engine is active
void updateSpeakerAmpPower() {
  bool needSpeaker = (sndGenPlaying || alertAudioPlaying || cwAudioPlaying ||
                      dtmfTablePlaying || gameSfxPlaying || voiceRecorderPlaying);
  if (needSpeaker != speakerAmpPowered) {
    setSpeakerAmpPower(needSpeaker);
  }
}

// GPS UART control (applyGpsUartState) extracted to app_gps.h

// Apply saved charge current (reg 0x62) and active LDO enables (reg 0x90: BLDO1/ALDO4/BLDO2, gated DLDO1)
void applyAxp2101PowerSettings() {
  uint8_t reg62 = readRegI2C(Wire, AXP2101_ADDR, 0x62);
  uint8_t iccCode = chargeCurrentToAxpReg(settingChargeCurrentMa);
  writeRegI2C(Wire, AXP2101_ADDR, 0x62, (uint8_t)((reg62 & 0xE0) | (iccCode & 0x1F)));

  uint8_t ldoEn = readRegI2C(Wire, AXP2101_ADDR, 0x90);
  // Active base rails: ALDO1(0x01), ALDO2(0x02), ALDO3(0x04), BLDO2(0x20) = 0x27
  // DLDO1(0x80) MAX98357A speaker amp is kept OFF unless an audio program is actively playing
  ldoEn = (uint8_t)(ldoEn | AXP2101_LDO0_ACTIVE_BASE_MASK);
  if (settingPowerGps)  ldoEn |= AXP2101_LDO0_BLDO1_GPS_MASK;  else ldoEn &= (uint8_t)(~AXP2101_LDO0_BLDO1_GPS_MASK);  // BLDO1 (bit 4): GPS
  if (settingPowerLora) ldoEn |= AXP2101_LDO0_ALDO4_LORA_MASK; else ldoEn &= (uint8_t)(~AXP2101_LDO0_ALDO4_LORA_MASK); // ALDO4 (bit 3): LoRa
  bool needSpeaker = (sndGenPlaying || alertAudioPlaying || cwAudioPlaying ||
                      dtmfTablePlaying || gameSfxPlaying || voiceRecorderPlaying);
  if (needSpeaker)      ldoEn |= AXP2101_LDO0_DLDO1_SPK_MASK;  else ldoEn &= (uint8_t)(~AXP2101_LDO0_DLDO1_SPK_MASK);  // DLDO1 (bit 7): Speaker
  speakerAmpPowered = needSpeaker;
  writeRegI2C(Wire, AXP2101_ADDR, 0x90, ldoEn);
}

// Apply AXP2101 LDO rails for BL_STATE_OFF Light Sleep:
// Turn OFF DLDO1 (speaker amp), ALDO4 (LoRa), and BLDO2 (haptic rail),
// while never disabling GPS (BLDO1) if GPS is enabled in Settings.
void applyAxp2101LightSleepRails() {
  uint8_t ldoEn = readRegI2C(Wire, AXP2101_ADDR, 0x90);
  ldoEn = (uint8_t)(ldoEn | AXP2101_LDO0_CORE_MASK);
  ldoEn &= (uint8_t)(~(AXP2101_LDO0_DLDO1_SPK_MASK | AXP2101_LDO0_ALDO4_LORA_MASK | AXP2101_LDO0_BLDO2_MASK));
  if (settingPowerGps) {
    ldoEn |= AXP2101_LDO0_BLDO1_GPS_MASK; // Preserve GPS BLDO1 during BL_STATE_OFF when enabled
  } else {
    ldoEn &= (uint8_t)(~AXP2101_LDO0_BLDO1_GPS_MASK);
  }
  speakerAmpPowered = false;
  writeRegI2C(Wire, AXP2101_ADDR, 0x90, ldoEn);
}

// Initialize AXP2101 PMU (configure voltages, charge current, active LDOs; DLDO1 speaker stays OFF until needed)
void initAXP2101() {
  writeRegI2C(Wire, AXP2101_ADDR, 0x92, 0x1C); // ALDO1: 3.3V (+3V3)
  writeRegI2C(Wire, AXP2101_ADDR, 0x93, 0x1C); // ALDO2: 3.3V (LCD_VDD backlight)
  writeRegI2C(Wire, AXP2101_ADDR, 0x94, 0x1C); // ALDO3: 3.3V (LDO3)
  writeRegI2C(Wire, AXP2101_ADDR, 0x95, 0x1C); // ALDO4: 3.3V (LoRa VDD)
  writeRegI2C(Wire, AXP2101_ADDR, 0x96, 0x1C); // BLDO1: 3.3V (GPS VDD)
  writeRegI2C(Wire, AXP2101_ADDR, 0x97, 0x1C); // BLDO2: 3.3V (LDO5 -> DRV2605L EN)
  writeRegI2C(Wire, AXP2101_ADDR, 0x99, 0x1C); // DLDO1: 3.3V (SPK_VDD, gated on demand)

  applyAxp2101PowerSettings();

  uint8_t ldoEn2 = readRegI2C(Wire, AXP2101_ADDR, 0x91);
  writeRegI2C(Wire, AXP2101_ADDR, 0x91, (uint8_t)(ldoEn2 | 0x01));

  writeRegI2C(Wire, AXP2101_ADDR, 0x30, 0xFF);

  delay(50);
}

// Configure DRV2605L registers silently in Standby (used after BLDO2 power-cycle on Light Sleep wake)
void reinitDRV2605LAfterSleep() {
  for (uint8_t attempt = 0; attempt < 5; attempt++) {
    Wire.beginTransmission(DRV2605_ADDR);
    if (Wire.endTransmission() == 0) break;
    delay(5);
  }
  writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x00); // Exit Standby
  writeRegI2C(Wire, DRV2605_ADDR, 0x02, 0x00); // RTP_INPUT = 0
  writeRegI2C(Wire, DRV2605_ADDR, 0x16, 0x8E); // RATED_VOLTAGE = 3.0 V
  writeRegI2C(Wire, DRV2605_ADDR, 0x17, 0xFF); // OD_CLAMP = max swing
  writeRegI2C(Wire, DRV2605_ADDR, 0x1A, 0x36); // ERM motor
  writeRegI2C(Wire, DRV2605_ADDR, 0x1B, 0x93); // STARTUP_BOOST = 1
  writeRegI2C(Wire, DRV2605_ADDR, 0x1C, 0xF5); // BIDIR_INPUT = 1
  writeRegI2C(Wire, DRV2605_ADDR, 0x1D, 0xB0); // ERM_OPEN_LOOP = 1
  writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x40); // Return to Standby
}

// Initialize DRV2605L haptic driver for 3.0V ERM 0827 motor (VC0827B005F) and buzz for 250 ms
void initDRV2605L() {
  // Wait for DRV2605L readiness on I2C bus after enabling BLDO2 rail
  for (uint8_t attempt = 0; attempt < 10; attempt++) {
    Wire.beginTransmission(DRV2605_ADDR);
    if (Wire.endTransmission() == 0) break;
    delay(15);
  }

  // Hardware reset and wait for DEV_RESET bit to clear
  writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x80);
  delay(15);
  for (uint8_t wait = 0; wait < 10; wait++) {
    if ((readRegI2C(Wire, DRV2605_ADDR, 0x01) & 0x80) == 0) break;
    delay(5);
  }

  // Exit Standby mode
  writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x00);
  delay(5);

  // ERM Open-Loop mode without voltage limiting or overdrive clamp compensation
  writeRegI2C(Wire, DRV2605_ADDR, 0x02, 0x00); // RTP_INPUT = 0
  writeRegI2C(Wire, DRV2605_ADDR, 0x16, 0x8E); // RATED_VOLTAGE = 3.0 V
  writeRegI2C(Wire, DRV2605_ADDR, 0x17, 0xFF); // OD_CLAMP = max swing for Open-Loop ERM
  writeRegI2C(Wire, DRV2605_ADDR, 0x1A, 0x36); // ERM motor (N_ERM_LRA = 0)
  writeRegI2C(Wire, DRV2605_ADDR, 0x1B, 0x93); // STARTUP_BOOST = 1
  writeRegI2C(Wire, DRV2605_ADDR, 0x1C, 0xF5); // Default BIDIR_INPUT = 1
  writeRegI2C(Wire, DRV2605_ADDR, 0x1D, 0xB0); // ERM_OPEN_LOOP = 1, SUPPLY_COMP_DIS = 1, signed RTP

  // Direct drive via Real-Time Playback (MODE = 5) at full amplitude 0x7F (+100%)
  writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x05); // MODE = 5 (RTP), STANDBY = 0
  delay(2);
  writeRegI2C(Wire, DRV2605_ADDR, 0x02, 0x7F); // +100% power to H-bridge
  delay(BOOT_VIBRATION_MS);                    // Buzz for 250 ms on power-on

  // Stop motor and enter Standby
  writeRegI2C(Wire, DRV2605_ADDR, 0x02, 0x00); // RTP_INPUT = 0
  writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x40); // STANDBY = 1
}

// Direct control of DRV2605L ERM haptic motor (used by continuous SOS signal)
void setMotorVibrate(bool on) {
  if (on) {
    writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x05); // MODE = 5 (RTP), STANDBY = 0
    writeRegI2C(Wire, DRV2605_ADDR, 0x02, 0x7F); // +100% drive to ERM motor
  } else {
    writeRegI2C(Wire, DRV2605_ADDR, 0x02, 0x00); // RTP_INPUT = 0
    writeRegI2C(Wire, DRV2605_ADDR, 0x01, 0x40); // STANDBY = 1
  }
}

// Immediately stop any active touch vibration pulse (e.g., before Wi-Fi/BLE scanning)
void stopTouchVibrationNow() {
  if (!sosActive) {
    setMotorVibrate(false);
  }
  touchVibActive = false;
}

extern bool nasaEpicLoading;
extern bool nasaEpicFetchPending;
extern bool osmLoading;
extern bool osmFetchPending;
extern bool testWatchVibActive;

// Start a short non-blocking haptic pulse on screen touch (DRV2605L RTP)
void triggerTouchVibration() {
  if (!settingTouchVibration || sosActive || testWatchVibActive) return;
  if (currentScreen == SCREEN_WIFI_CONNECT && wifiView == WIFI_VIEW_SCANNING) return;
  if (currentScreen == SCREEN_BT_SCAN && (btView == BT_VIEW_SCANNING || btScanPending || btScanRunning)) return;
  if (currentScreen == SCREEN_WEATHER && (weatherView == WEATHER_VIEW_LOADING || weatherFetchPending)) return;
  if (currentScreen == SCREEN_SUN_ACTIVITY && (sunView == SUN_VIEW_LOADING || sunFetchPending)) return;
  if (currentScreen == SCREEN_NASA_EPIC && (nasaEpicLoading || nasaEpicFetchPending)) return;
  if (currentScreen == SCREEN_OPENSTREETMAP && (osmLoading || osmFetchPending)) return;
  setMotorVibrate(true);
  touchVibActive = true;
  touchVibEndMs  = millis() + TOUCH_VIB_DURATION_MS;
}

// End touch vibration pulse after TOUCH_VIB_DURATION_MS
void updateTouchVibration() {
  if (sosActive || testWatchVibActive) return;
  if (touchVibActive && (int32_t)(millis() - touchVibEndMs) >= 0) {
    setMotorVibrate(false);
    touchVibActive = false;
  }
}

// Configure BMA423 INT1 (GPIO14) interrupt routing according to Wake-up condition settings
void configureBma423WakeInterrupt() {
  if (!bma423Ready) return;
  // Disable advanced power save briefly while modifying interrupt registers
  writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x00);
  delay(2);
  // INT_LATCH (0x55) = 0x00 (non-latched pulse so Light Sleep does not re-trigger continuously)
  writeRegI2C(Wire, bma423Addr, BMA423_REG_INT_LATCH, 0x00);
  if (settingWakeOnBma423) {
    // INT1_IO_CTRL (0x53): output_en=1 (bit 3), push-pull (bit 2=0), active-LOW (bit 1=0), level (bit 0=0) -> 0x08
    writeRegI2C(Wire, bma423Addr, BMA423_REG_INT1_IO_CTRL, 0x08);
    // INT_MAP_1 (0x56): route tilt (0x08), wakeup/double-tap (0x10), any-motion (0x20) to INT1 (do not wake screen on step_cntr)
    writeRegI2C(Wire, bma423Addr, BMA423_REG_INT_MAP_1, bma423HwPedometerReady ? 0x38 : 0x00);
  } else {
    writeRegI2C(Wire, bma423Addr, BMA423_REG_INT_MAP_1, 0x00);
    writeRegI2C(Wire, bma423Addr, BMA423_REG_INT1_IO_CTRL, 0x00);
  }
  // Clear any pending interrupt flags
  (void)readRegI2C(Wire, bma423Addr, BMA423_REG_INT_STATUS_0);
  // Re-enable BMA423 advanced low-power duty cycling + FIFO self-wakeup (0x03)
  writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x03);
}

// BMA423 hardware step counter helpers extracted to app_step_counter.h

// Initialize and configure BMA423 accelerometer and built-in hardware step counter
void initBMA423() {
  uint8_t candidates[2] = {BMA423_ADDR_LOW, BMA423_ADDR_HIGH};
  bma423Ready = false;
  bma423HwPedometerReady = false;

  for (uint8_t i = 0; i < 2; i++) {
    uint8_t chipId = readRegI2C(Wire, candidates[i], 0x00);
    if (chipId == 0x13) {
      bma423Addr = candidates[i];
      bma423Ready = true;
      break;
    }
  }

  if (!bma423Ready) {
    return;
  }

#if HAS_SENSORLIB_BMA423
  // Load official Bosch BMA423 config stream via SensorLib and enable built-in hardware pedometer
  if (bma423Sensor.begin(Wire, bma423Addr, I2C_SDA_PIN, I2C_SCL_PIN)) {
    bma423Sensor.configAccelerometer(
      SensorBMA423::RANGE_4G,
      SensorBMA423::ODR_50HZ,
      SensorBMA423::BW_NORMAL_AVG4,
      SensorBMA423::PERF_CONTINUOUS_MODE
    );
    bma423Sensor.enableAccelerometer();
    bma423Sensor.enableFeature(SensorBMA423::FEATURE_STEP_CNTR, true);
    bma423Sensor.enablePedometer(true);
    bma423Sensor.resetPedometer();
    delay(5);
    uint8_t internalStatus = readRegI2C(Wire, bma423Addr, BMA423_REG_INTERNAL_STATUS);
    if ((internalStatus & 0x0F) == 0x01) {
      bma423HwPedometerReady = true;
    }
  }
#endif

  if (!bma423HwPedometerReady) {
    // Check if BMA423 ASIC feature engine is already initialized in RAM across warm reset
    uint8_t internalStatus = readRegI2C(Wire, bma423Addr, BMA423_REG_INTERNAL_STATUS);
    if ((internalStatus & 0x0F) == 0x01) {
      bma423HwPedometerReady = true;
    } else {
      // Soft-reset and configure low-power 50 Hz accelerometer mode (FIFO used in Light Sleep)
      writeRegI2C(Wire, bma423Addr, BMA423_REG_CMD, 0xB6);
      delay(20);
      writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x00);
      delay(2);
      writeRegI2C(Wire, bma423Addr, 0x40, 0xA7);
      writeRegI2C(Wire, bma423Addr, 0x41, 0x01);
      writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CTRL, 0x04);
      delay(5);
    }
  } else {
    // Keep SensorLib's ASIC-compatible 50 Hz duty-cycled accelerometer config intact
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CONF, 0x00);
    delay(2);
    writeRegI2C(Wire, bma423Addr, 0x40, 0x27); // 50 Hz ODR, normal avg4, duty-cycled for adv_power_save
    writeRegI2C(Wire, bma423Addr, 0x41, 0x01); // +/-4g
    writeRegI2C(Wire, bma423Addr, BMA423_REG_PWR_CTRL, 0x04); // acc_en = 1
    delay(5);
  }

  bma423LastHwSteps = bma423HwPedometerReady ? readBma423HardwareSteps() : 0;
  configureBma423WakeInterrupt();
}

// Read internal BMA423 temperature sensor (register 0x22: int8_t + 23 C, 0x80 = invalid)
bool readBma423TempC(float &outTempC) {
  if (!bma423Ready) return false;
  Wire.beginTransmission(bma423Addr);
  Wire.write(0x22);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(bma423Addr, (uint8_t)1) != 1) return false;
  uint8_t rawByte = Wire.read();
  if (rawByte == 0x80) return false;
  outTempC = 23.0f + (float)(int8_t)rawByte;
  return true;
}

// recordAccelSample() extracted to app_accel_sensor.h

// Step counter update (updateStepCounter) extracted to app_step_counter.h

// Read battery charge percentage from AXP2101 built-in Fuel Gauge
uint8_t readBatteryPercent() {
  uint8_t pct = readRegI2C(Wire, AXP2101_ADDR, 0xA4);
  if (pct > 100) {
    pct = 100;
  }
  return pct;
}

// Detect active battery charging state from AXP2101 status registers (0x00, 0x01)
bool readBatteryCharging() {
  uint8_t st1 = readRegI2C(Wire, AXP2101_ADDR, 0x00);
  uint8_t st2 = readRegI2C(Wire, AXP2101_ADDR, 0x01);
  bool vbusGood = ((st1 & 0x20) != 0);
  uint8_t chgDir = (uint8_t)((st2 >> 5) & 0x03); // 1 = Charging
  uint8_t chgState = (uint8_t)(st2 & 0x07);      // 0..4 = Tri/Pre/CC/CV/Done on USB VBUS
  return vbusGood && (chgDir == 1 || chgState <= 4);
}

// Read 14-bit AXP2101 PMU ADC channel (1 mV/LSB)
uint16_t readAxp2101Adc14(uint8_t regHigh) {
  uint8_t hi = readRegI2C(Wire, AXP2101_ADDR, regHigh);
  uint8_t lo = readRegI2C(Wire, AXP2101_ADDR, (uint8_t)(regHigh + 1));
  return (uint16_t)(((uint16_t)(hi & 0x3F) << 8) | lo);
}

// Read complete battery and power rail telemetry from AXP2101
void readAxp2101PowerInfo(Axp2101PowerInfo &info) {
  uint8_t st1 = readRegI2C(Wire, AXP2101_ADDR, 0x00);
  uint8_t st2 = readRegI2C(Wire, AXP2101_ADDR, 0x01);

  info.vbusGood     = ((st1 & 0x20) != 0);
  info.batPresent   = ((st1 & 0x08) != 0);
  info.chgDirection = (uint8_t)((st2 >> 5) & 0x03);
  info.chgState     = (uint8_t)(st2 & 0x07);

  info.batPercent    = readBatteryPercent();
  info.batVoltageMv  = readAxp2101Adc14(0x34);
  info.vbusVoltageMv = readAxp2101Adc14(0x38);
  info.vsysVoltageMv = readAxp2101Adc14(0x3A);

  uint16_t rawTemp = readAxp2101Adc14(0x3C);
  float tDie = 22.0f + (7274.0f - (float)rawTemp) / 20.0f;
  if (tDie < -40.0f || tDie > 125.0f) tDie = 0.0f;
  info.dieTempC = tDie;

  info.dcdcMask    = readRegI2C(Wire, AXP2101_ADDR, 0x80);
  info.ldoMask0    = readRegI2C(Wire, AXP2101_ADDR, 0x90);
  info.ldoMask1    = readRegI2C(Wire, AXP2101_ADDR, 0x91);
  info.reg15Vindpm = readRegI2C(Wire, AXP2101_ADDR, 0x15);
  info.reg16IinLim = readRegI2C(Wire, AXP2101_ADDR, 0x16);
  info.reg62IccChg = readRegI2C(Wire, AXP2101_ADDR, 0x62);
}

// Decode AXP2101 reg 0x15 (Input voltage limit control / VINDPM) in mV: 3880 + (bits[3:0] * 80)
uint16_t decodeAxp2101VindpmMv(uint8_t reg15) {
  return (uint16_t)(3880U + (uint16_t)(reg15 & 0x0F) * 80U);
}

// Decode AXP2101 reg 0x16 (Input current limit control / IINLIM) in mA (-1 = reserved)
int16_t decodeAxp2101IinLimMa(uint8_t reg16) {
  static const int16_t TABLE[8] = {100, 500, 900, 1000, 1500, 2000, -1, -1};
  return TABLE[reg16 & 0x07];
}

// Decode AXP2101 reg 0x62 (Charge current limit / ICC_CHG_SET) in mA (-1 = reserved)
int16_t decodeAxp2101ChgCurrentMa(uint8_t reg62) {
  static const int16_t TABLE[17] = {
    0, -1, -1, -1, 100, 125, 150, 175, 200, 300, 400, 500, 600, 700, 800, 900, 1000
  };
  uint8_t code = (uint8_t)(reg62 & 0x1F);
  return (code < 17) ? TABLE[code] : -1;
}

// Read AXP2101 PMU internal die temperature in deg C (14-bit ADC reg 0x3C/0x3D)
bool readAxp2101TempC(float &outTempC) {
  uint16_t rawTemp = readAxp2101Adc14(0x3C);
  if (rawTemp == 0 || rawTemp == 0x3FFF) return false;
  float tDie = 22.0f + (7274.0f - (float)rawTemp) / 20.0f;
  if (tDie < -40.0f || tDie > 125.0f) return false;
  outTempC = tDie;
  return true;
}

// BCD <-> DEC conversion for PCF8563 real-time clock
uint8_t bcdToDec(uint8_t val) { return ((val / 16) * 10) + (val % 16); }
uint8_t decToBcd(uint8_t val) { return ((val / 10) * 16) + (val % 10); }

// Read current time and date from PCF8563 RTC
void readRTC(DateTimeRTC &dt) {
  Wire.beginTransmission(PCF8563_ADDR);
  Wire.write(0x02);
  if (Wire.endTransmission(false) != 0) return;

  if (Wire.requestFrom((uint8_t)PCF8563_ADDR, (uint8_t)7) == 7) {
    dt.second    = bcdToDec(Wire.read() & 0x7F);
    dt.minute    = bcdToDec(Wire.read() & 0x7F);
    dt.hour      = bcdToDec(Wire.read() & 0x3F);
    dt.day       = bcdToDec(Wire.read() & 0x3F);
    dt.dayOfWeek = bcdToDec(Wire.read() & 0x07);
    uint8_t rawM = Wire.read();
    dt.month     = bcdToDec(rawM & 0x1F);
    dt.year      = 2000 + bcdToDec(Wire.read());

    if (dt.month < 1 || dt.month > 12) dt.month = 1;
    if (dt.day < 1 || dt.day > 31)     dt.day = 1;
    if (dt.hour > 23)                  dt.hour = 0;
    if (dt.minute > 59)                dt.minute = 0;
    if (dt.second > 59)                dt.second = 0;
    if (dt.dayOfWeek > 6)              dt.dayOfWeek = 0;
  }
}

// Write edited time and date to PCF8563 RTC
void writeRTC(const DateTimeRTC &dt) {
  Wire.beginTransmission(PCF8563_ADDR);
  Wire.write(0x02);
  Wire.write(decToBcd(dt.second));
  Wire.write(decToBcd(dt.minute));
  Wire.write(decToBcd(dt.hour));
  Wire.write(decToBcd(dt.day));
  Wire.write(decToBcd(dt.dayOfWeek));
  Wire.write(decToBcd(dt.month));
  Wire.write(decToBcd(dt.year % 100));
  Wire.endTransmission();
}

// ============================================================================
// 5. FT6236 / FT6336U TOUCHSCREEN AND IR TRANSMITTER (NEC / RC-5 / RC-6)
// ============================================================================

// Clamp touchscreen sensitivity directly to FT6236 / FT6336U register 0x80 (THGROUP: 30..80, default 50)
uint8_t touchSensitivityToThGroup(uint8_t sensVal) {
  if (sensVal < TOUCH_SENS_MIN_VAL) sensVal = TOUCH_SENS_MIN_VAL;
  if (sensVal > TOUCH_SENS_MAX_VAL) sensVal = TOUCH_SENS_MAX_VAL;
  return sensVal;
}

// Put FT6336U into full-rate Active Mode using saved sensitivity from Flash
void setTouchActiveMode() {
  uint8_t thGroup = touchSensitivityToThGroup(settingTouchSensitivity);
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_PMODE, FT6336_PMODE_ACTIVE); // PMODE (0xA5): Active Mode
  delay(2);
  writeRegI2C(Wire1, FT6336_ADDR, 0x80, thGroup);                         // THGROUP (0x80): sensitivity (30..80)
  writeRegI2C(Wire1, FT6336_ADDR, 0x85, 0xA0);                            // THDIFF: touch point jitter filter
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_CTRL, 0x00);                 // CTRL (0x86): stay in active mode
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_PERIODACTIVE, 0x06);         // PERIODACTIVE (0x88): 60 Hz scan
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_G_MODE, 0x00);               // G_MODE (0xA4): level trigger on TOUCH_INT
  touchInMonitorMode = false;
}

// Put FT6336U into low-power Monitor Mode while preserving TOUCH_INT_PIN pulses for 2x/3x tap wake
void setTouchMonitorMode() {
  uint8_t thGroup = touchSensitivityToThGroup(settingTouchSensitivity);
  writeRegI2C(Wire1, FT6336_ADDR, 0x80, thGroup);
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_G_MODE, 0x00);               // G_MODE (0xA4): LOW while finger touches
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_TIMEENTERMONITOR, 0x01);     // Enter monitor after 1 s idle
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_PERIODMONITOR, 0x19);        // Monitor scan period (low power, ~40 Hz)
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_CTRL, 0x01);                 // CTRL (0x86): allow switch to monitor
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_PMODE, FT6336_PMODE_MONITOR);// PMODE (0xA5): Monitor Mode (0x01)
  touchInMonitorMode = true;
}

// Put FT6336U into deepest Hibernate Mode when touch wake-up is disabled in Settings
void setTouchHibernateMode() {
  writeRegI2C(Wire1, FT6336_ADDR, FT6336_REG_PMODE, FT6336_PMODE_HIBERNATE); // PMODE (0xA5): Hibernate (0x03)
  touchInMonitorMode = true;
}

// Initialize FT6236 / FT6336U touchscreen controller using saved sensitivity from Flash
void initTouchScreen() {
  setTouchActiveMode();
}

// Detect 2 or 3 consecutive taps via TOUCH_INT_PIN (IO16) while FT6336U is in Monitor Mode
bool detectMultiTapOnTouchInt(uint8_t requiredTaps) {
  if (requiredTaps != 3) requiredTaps = 2;
  uint8_t tapCount = 1; // First tap already triggered the GPIO wakeup (TOUCH_INT_PIN == LOW)

  while (tapCount < requiredTaps) {
    // 1. Wait for current tap finger release (TOUCH_INT_PIN -> HIGH)
    uint32_t pressStart = millis();
    while (digitalRead(TOUCH_INT_PIN) == LOW) {
      if (millis() - pressStart > DOUBLE_TAP_MAX_MS) {
        return false; // Long press / pocket contact is not a tap
      }
      delay(4);
    }
    // Release debounce
    delay(20);

    // 2. Wait for next tap press edge (TOUCH_INT_PIN -> LOW) within DOUBLE_TAP_MAX_MS
    uint32_t gapStart = millis();
    bool gotNextTap = false;
    while (millis() - gapStart <= DOUBLE_TAP_MAX_MS) {
      if (digitalRead(TOUCH_INT_PIN) == LOW) {
        // Confirm stable touch pulse (>= 10 ms)
        delay(10);
        if (digitalRead(TOUCH_INT_PIN) == LOW) {
          gotNextTap = true;
          break;
        }
      }
      delay(4);
    }
    if (!gotNextTap) {
      return false;
    }
    tapCount++;
  }

  return true;
}

bool getTouchPoint(int16_t &tx, int16_t &ty) {
  Wire1.beginTransmission(FT6336_ADDR);
  Wire1.write(0x02);
  if (Wire1.endTransmission(false) != 0) return false;

  if (Wire1.requestFrom((uint8_t)FT6336_ADDR, (uint8_t)5) != 5) return false;

  uint8_t touches = Wire1.read() & 0x0F;
  if (touches == 0 || touches > 2) return false;

  uint8_t xh = Wire1.read();
  uint8_t xl = Wire1.read();
  uint8_t yh = Wire1.read();
  uint8_t yl = Wire1.read();

  int16_t rawX = ((int16_t)(xh & 0x0F) << 8) | xl;
  int16_t rawY = ((int16_t)(yh & 0x0F) << 8) | yl;

  tx = constrain(rawX, (int16_t)0, (int16_t)239);
  ty = constrain(rawY, (int16_t)0, (int16_t)239);
  return true;
}

// IR LEDC & NEC/RC5/RC6 transmit helpers extracted to app_ir.h

// ============================================================================
// 6. GEOMETRY RENDERING: ROUNDED HEXAGONS AND VECTOR ICONS
// ============================================================================

// Draw filled rounded hexagon with border outline
void drawRoundedHexagon(int16_t cx, int16_t cy, int16_t radius, int16_t cornerR, uint16_t fillColor, uint16_t borderColor) {
  int16_t innerR = radius - cornerR;
  float vx[6], vy[6];

  for (int8_t i = 0; i < 6; i++) {
    float angle = (i * 60.0f - 90.0f) * DEG_TO_RAD;
    vx[i] = cx + innerR * cosf(angle);
    vy[i] = cy + innerR * sinf(angle);
  }

  for (int8_t i = 0; i < 6; i++) {
    int8_t next = (i + 1) % 6;
    canvas.fillTriangle(cx, cy, (int16_t)vx[i], (int16_t)vy[i], (int16_t)vx[next], (int16_t)vy[next], fillColor);
  }

  for (int8_t i = 0; i < 6; i++) {
    int8_t next = (i + 1) % 6;
    canvas.fillCircle((int16_t)vx[i], (int16_t)vy[i], cornerR, fillColor);

    float dx = vx[next] - vx[i];
    float dy = vy[next] - vy[i];
    float len = sqrtf(dx * dx + dy * dy);
    float nx = (dy / len) * cornerR;
    float ny = (-dx / len) * cornerR;

    int16_t x1 = (int16_t)(vx[i] + nx),    y1 = (int16_t)(vy[i] + ny);
    int16_t x2 = (int16_t)(vx[next] + nx), y2 = (int16_t)(vy[next] + ny);
    int16_t x3 = (int16_t)vx[next],        y3 = (int16_t)vy[next];
    int16_t x4 = (int16_t)vx[i],           y4 = (int16_t)vy[i];

    canvas.fillTriangle(x1, y1, x2, y2, x3, y3, fillColor);
    canvas.fillTriangle(x1, y1, x3, y3, x4, y4, fillColor);
    canvas.drawLine(x1, y1, x2, y2, borderColor);
  }

  for (int8_t i = 0; i < 6; i++) {
    float startAngle = i * 60.0f - 120.0f;
    for (int16_t a = 0; a <= 60; a += 6) {
      float rad1 = (startAngle + a) * DEG_TO_RAD;
      float rad2 = (startAngle + a + 6) * DEG_TO_RAD;
      int16_t ax1 = (int16_t)(vx[i] + cornerR * cosf(rad1));
      int16_t ay1 = (int16_t)(vy[i] + cornerR * sinf(rad1));
      int16_t ax2 = (int16_t)(vx[i] + cornerR * cosf(rad2));
      int16_t ay2 = (int16_t)(vy[i] + cornerR * sinf(rad2));
      canvas.drawLine(ax1, ay1, ax2, ay2, borderColor);
    }
  }
}

// Draw 9 unique vector icons for main menu page 1
void drawMenuIconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // Calendar: calendar sheet with header bar, rings, and date grid
      canvas.drawRoundRect(cx - 11, cy - 10, 22, 22, 3, COLOR_TEXT);
      canvas.fillRect(cx - 10, cy - 9, 20, 6, COLOR_RED);
      canvas.fillRect(cx - 7, cy - 13, 3, 5, COLOR_SUBTEXT);
      canvas.fillRect(cx + 4, cy - 13, 3, 5, COLOR_SUBTEXT);
      for (int8_t r = 0; r < 2; r++) {
        for (int8_t c = 0; c < 3; c++) {
          uint16_t dotCol = (r == 0 && c == 1) ? COLOR_ACCENT : COLOR_SUBTEXT;
          canvas.fillRect(cx - 7 + c * 6, cy + r * 5, 3, 3, dotCol);
        }
      }
      break;
    }
    case 1: { // Calc
      canvas.drawRoundRect(cx - 10, cy - 13, 20, 26, 3, COLOR_TEXT);
      canvas.fillRect(cx - 7, cy - 10, 14, 5, COLOR_ACCENT);
      for (int8_t r = 0; r < 2; r++) {
        for (int8_t c = 0; c < 2; c++) {
          canvas.fillRect(cx - 6 + c * 8, cy - 2 + r * 6, 4, 4, COLOR_SUBTEXT);
        }
      }
      break;
    }
    case 2: { // Clock
      canvas.drawCircle(cx, cy, 12, COLOR_ACCENT);
      canvas.drawCircle(cx, cy, 11, COLOR_ACCENT);
      canvas.drawLine(cx, cy, cx, cy - 7, COLOR_TEXT);
      canvas.drawLine(cx, cy, cx + 6, cy + 2, COLOR_WARN);
      canvas.fillCircle(cx, cy, 2, COLOR_TEXT);
      break;
    }
    case 3: { // GPS
      canvas.drawCircle(cx, cy - 3, 7, COLOR_GREEN);
      canvas.fillCircle(cx, cy - 3, 3, COLOR_TEXT);
      canvas.fillTriangle(cx - 6, cy, cx + 6, cy, cx, cy + 12, COLOR_GREEN);
      canvas.fillCircle(cx, cy - 3, 2, COLOR_BG);
      break;
    }
    case 4: { // IR (Infrared)
      canvas.fillRoundRect(cx - 9, cy - 5, 8, 10, 3, COLOR_RED);
      canvas.drawLine(cx - 12, cy - 2, cx - 9, cy - 2, COLOR_SUBTEXT);
      canvas.drawLine(cx - 12, cy + 2, cx - 9, cy + 2, COLOR_SUBTEXT);
      canvas.drawArc(cx - 2, cy, 7, 6, 315, 45, COLOR_WARN);
      canvas.drawArc(cx - 2, cy, 12, 11, 315, 45, COLOR_WARN);
      break;
    }
    case 5: { // Step counter
      canvas.fillEllipse(cx - 5, cy - 4, 3, 6, COLOR_ACCENT);
      canvas.fillCircle(cx - 5, cy + 5, 2, COLOR_ACCENT);
      canvas.fillEllipse(cx + 5, cy + 1, 3, 6, COLOR_GREEN);
      canvas.fillCircle(cx + 5, cy + 10, 2, COLOR_GREEN);
      break;
    }
    case 6: { // Inclinometer: level gauge and tilted artificial horizon with bubble
      canvas.drawCircle(cx, cy, 12, COLOR_ACCENT);
      canvas.drawLine(cx, cy - 12, cx, cy - 9, COLOR_TEXT);
      canvas.drawLine(cx - 12, cy, cx - 9, cy, COLOR_SUBTEXT);
      canvas.drawLine(cx + 9, cy, cx + 12, cy, COLOR_SUBTEXT);
      canvas.drawLine(cx - 9, cy + 4, cx + 9, cy - 4, COLOR_WARN);
      canvas.drawLine(cx - 9, cy + 5, cx + 9, cy - 3, COLOR_WARN);
      canvas.fillCircle(cx + 2, cy - 1, 2, COLOR_GREEN);
      break;
    }
    case 7: { // Planet Earth
      canvas.drawCircle(cx, cy, 12, COLOR_ACCENT);
      canvas.drawEllipse(cx, cy, 6, 12, COLOR_ACCENT);
      canvas.drawLine(cx - 12, cy, cx + 12, cy, COLOR_ACCENT);
      canvas.drawLine(cx - 10, cy - 6, cx + 10, cy - 6, COLOR_GREEN);
      canvas.drawLine(cx - 10, cy + 6, cx + 10, cy + 6, COLOR_GREEN);
      break;
    }
    case 8: { // Settings
      for (int8_t i = 0; i < 8; i++) {
        float ang = i * 45.0f * DEG_TO_RAD;
        int16_t tx = cx + (int16_t)(10.0f * cosf(ang));
        int16_t ty = cy + (int16_t)(10.0f * sinf(ang));
        canvas.fillCircle(tx, ty, 3, COLOR_SUBTEXT);
      }
      canvas.fillCircle(cx, cy, 9, COLOR_SUBTEXT);
      canvas.fillCircle(cx, cy, 4, COLOR_HEX_FILL);
      break;
    }
  }
}

// Draw 9 unique vector icons for main menu page 2
void drawMenuPage2IconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // Wi-Fi connect: Wi-Fi arcs and green connection checkmark
      canvas.fillCircle(cx - 2, cy + 7, 2, COLOR_ACCENT);
      canvas.drawArc(cx - 2, cy + 7, 7, 6, 225, 315, COLOR_ACCENT);
      canvas.drawArc(cx - 2, cy + 7, 12, 11, 225, 315, COLOR_ACCENT);
      canvas.drawLine(cx + 4, cy + 5, cx + 7, cy + 8, COLOR_GREEN);
      canvas.drawLine(cx + 7, cy + 8, cx + 12, cy + 1, COLOR_GREEN);
      canvas.drawLine(cx + 7, cy + 9, cx + 12, cy + 2, COLOR_GREEN);
      break;
    }
    case 1: { // Wi-Fi list: Wi-Fi symbol and network list
      canvas.fillCircle(cx - 7, cy + 4, 1, COLOR_ACCENT);
      canvas.drawArc(cx - 7, cy + 4, 5, 4, 225, 315, COLOR_ACCENT);
      canvas.drawArc(cx - 7, cy + 4, 9, 8, 225, 315, COLOR_ACCENT);
      canvas.fillRect(cx + 1, cy - 8, 10, 2, COLOR_TEXT);
      canvas.fillRect(cx + 1, cy - 2, 10, 2, COLOR_TEXT);
      canvas.fillRect(cx + 1, cy + 4, 10, 2, COLOR_SUBTEXT);
      canvas.fillRect(cx + 1, cy + 9, 7,  2, COLOR_SUBTEXT);
      break;
    }
    case 2: { // Wi-Fi analyzer: bar chart channel analyzer
      canvas.drawLine(cx - 12, cy + 10, cx + 12, cy + 10, COLOR_SUBTEXT);
      canvas.fillRect(cx - 10, cy + 2,  4, 8,  COLOR_ACCENT);
      canvas.fillRect(cx - 4,  cy - 8,  4, 18, COLOR_GREEN);
      canvas.fillRect(cx + 2,  cy - 2,  4, 12, COLOR_WARN);
      canvas.fillRect(cx + 8,  cy + 4,  4, 6,  COLOR_ACCENT);
      break;
    }
    case 3: { // Wi-Fi info: Wi-Fi arcs and info badge "i"
      canvas.fillCircle(cx - 5, cy + 6, 1, COLOR_ACCENT);
      canvas.drawArc(cx - 5, cy + 6, 5, 4, 225, 315, COLOR_ACCENT);
      canvas.drawArc(cx - 5, cy + 6, 9, 8, 225, 315, COLOR_ACCENT);
      canvas.drawCircle(cx + 6, cy + 1, 6, COLOR_GREEN);
      canvas.fillRect(cx + 5, cy - 2, 2, 2, COLOR_TEXT);
      canvas.fillRect(cx + 5, cy + 1, 2, 4, COLOR_TEXT);
      break;
    }
    case 4: { // Wi-Fi jam detect: alert triangle and interference indicator
      canvas.drawTriangle(cx, cy - 12, cx - 12, cy + 10, cx + 12, cy + 10, COLOR_WARN);
      canvas.fillRect(cx - 1, cy - 5, 2, 8, COLOR_RED);
      canvas.fillRect(cx - 1, cy + 5, 2, 2, COLOR_RED);
      break;
    }
    case 5: { // Hosts scan: network hub and 3 connected hosts
      canvas.drawLine(cx, cy - 4, cx - 9, cy + 5, COLOR_SUBTEXT);
      canvas.drawLine(cx, cy - 4, cx,     cy + 5, COLOR_SUBTEXT);
      canvas.drawLine(cx, cy - 4, cx + 9, cy + 5, COLOR_SUBTEXT);
      canvas.drawRoundRect(cx - 5, cy - 10, 10, 6, 2, COLOR_ACCENT);
      canvas.fillCircle(cx, cy - 7, 1, COLOR_GREEN);
      canvas.fillRoundRect(cx - 12, cy + 5, 6, 5, 1, COLOR_GREEN);
      canvas.fillRoundRect(cx - 3,  cy + 5, 6, 5, 1, COLOR_ACCENT);
      canvas.fillRoundRect(cx + 6,  cy + 5, 6, 5, 1, COLOR_WARN);
      break;
    }
    case 6: { // Bluetooth scan: Bluetooth rune symbol
      canvas.drawLine(cx, cy - 11, cx, cy + 11, COLOR_ACCENT);
      canvas.drawLine(cx, cy - 11, cx + 7, cy - 5, COLOR_ACCENT);
      canvas.drawLine(cx + 7, cy - 5, cx - 6, cy + 5, COLOR_ACCENT);
      canvas.drawLine(cx - 6, cy - 5, cx + 7, cy + 5, COLOR_ACCENT);
      canvas.drawLine(cx + 7, cy + 5, cx, cy + 11, COLOR_ACCENT);
      break;
    }
    case 7: { // Sound spectrometer: audio equalizer spectrum bars
      canvas.fillRect(cx - 11, cy + 1,  3, 9,  COLOR_ACCENT);
      canvas.fillRect(cx - 6,  cy - 7,  3, 17, COLOR_GREEN);
      canvas.fillRect(cx - 1,  cy - 11, 3, 21, COLOR_WARN);
      canvas.fillRect(cx + 4,  cy - 5,  3, 15, COLOR_GREEN);
      canvas.fillRect(cx + 9,  cy + 3,  3, 7,  COLOR_ACCENT);
      break;
    }
    case 8: { // Sound generator: speaker and sine wave
      canvas.fillRect(cx - 12, cy - 3, 4, 6, COLOR_TEXT);
      canvas.fillTriangle(cx - 8, cy - 3, cx - 8, cy + 3, cx - 3, cy - 8, COLOR_TEXT);
      canvas.fillTriangle(cx - 8, cy + 3, cx - 3, cy - 8, cx - 3, cy + 8, COLOR_TEXT);
      canvas.drawLine(cx,     cy,     cx + 3, cy - 7, COLOR_ACCENT);
      canvas.drawLine(cx + 3, cy - 7, cx + 6, cy,     COLOR_ACCENT);
      canvas.drawLine(cx + 6, cy,     cx + 9, cy + 7, COLOR_GREEN);
      canvas.drawLine(cx + 9, cy + 7, cx + 12, cy,    COLOR_GREEN);
      break;
    }
  }
}

// Draw 9 unique vector icons for main menu page 3
void drawMenuPage3IconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // ASCII table: grid card with letter A and hex code 41
      canvas.drawRoundRect(cx - 12, cy - 10, 24, 20, 2, COLOR_ACCENT);
      canvas.drawLine(cx - 12, cy - 3, cx + 12, cy - 3, COLOR_HEX_BORDER);
      canvas.drawLine(cx, cy - 10, cx, cy + 10, COLOR_HEX_BORDER);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
      canvas.drawString("A", cx - 6, cy + 3);
      canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
      canvas.drawString("41", cx + 6, cy + 3);
      break;
    }
    case 1: { // Periodic table: Mendeleev cell grid (H/He, s/d/p blocks and f-row)
      int16_t x0 = cx - 13;
      int16_t y0 = cy - 11;
      // Period 1: H (left) and He (right)
      canvas.fillRect(x0 + 0 * 4, y0, 3, 3, COLOR_ACCENT);
      canvas.fillRect(x0 + 6 * 4, y0, 3, 3, COLOR_WARN);
      // Period 2: s-block (2 cells) + gap + p-block (3 cells)
      canvas.fillRect(x0 + 0 * 4, y0 + 4, 3, 3, COLOR_RED);
      canvas.fillRect(x0 + 1 * 4, y0 + 4, 3, 3, COLOR_WARN);
      canvas.fillRect(x0 + 4 * 4, y0 + 4, 3, 3, COLOR_ACCENT);
      canvas.fillRect(x0 + 5 * 4, y0 + 4, 3, 3, COLOR_ACCENT);
      canvas.fillRect(x0 + 6 * 4, y0 + 4, 3, 3, COLOR_WARN);
      // Periods 3 and 4: full cell rows (s + d + p blocks with dividers)
      for (int8_t r = 2; r <= 3; r++) {
        int16_t ry = y0 + r * 4;
        canvas.fillRect(x0 + 0 * 4, ry, 3, 3, COLOR_RED);
        canvas.fillRect(x0 + 1 * 4, ry, 3, 3, COLOR_WARN);
        canvas.fillRect(x0 + 2 * 4, ry, 3, 3, COLOR_GREEN);
        canvas.fillRect(x0 + 3 * 4, ry, 3, 3, COLOR_GREEN);
        canvas.fillRect(x0 + 4 * 4, ry, 3, 3, COLOR_GREEN);
        canvas.fillRect(x0 + 5 * 4, ry, 3, 3, COLOR_ACCENT);
        canvas.fillRect(x0 + 6 * 4, ry, 3, 3, COLOR_WARN);
      }
      // Bottom separated lanthanide / actinide strip (f-block)
      for (int8_t c = 1; c <= 5; c++) {
        canvas.fillRect(x0 + c * 4, y0 + 18, 3, 2, (c % 2 == 0) ? 0xF81F : COLOR_SUBTEXT);
      }
      break;
    }
    case 2: { // Food e-additives: badge circle and letter E
      canvas.drawCircle(cx, cy, 11, COLOR_GREEN);
      canvas.drawCircle(cx, cy, 10, COLOR_GREEN);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
      canvas.drawString("E", cx, cy + 1);
      break;
    }
    case 3: { // Temp. sensor: thermometer with red mercury column
      canvas.drawRoundRect(cx - 3, cy - 12, 6, 17, 3, COLOR_TEXT);
      canvas.fillCircle(cx, cy + 7, 5, COLOR_RED);
      canvas.fillRect(cx - 1, cy - 4, 2, 10, COLOR_RED);
      canvas.drawLine(cx + 5, cy - 8, cx + 9, cy - 8, COLOR_SUBTEXT);
      canvas.drawLine(cx + 5, cy - 3, cx + 8, cy - 3, COLOR_SUBTEXT);
      canvas.drawLine(cx + 5, cy + 2, cx + 9, cy + 2, COLOR_SUBTEXT);
      break;
    }
    case 4: { // Accel. sensor: axes and vibration peak waveform
      canvas.drawLine(cx - 11, cy - 10, cx - 11, cy + 9, COLOR_SUBTEXT);
      canvas.drawLine(cx - 11, cy + 9,  cx + 11, cy + 9, COLOR_SUBTEXT);
      canvas.drawLine(cx - 10, cy + 6,  cx - 6,  cy + 6, COLOR_ACCENT);
      canvas.drawLine(cx - 6,  cy + 6,  cx - 3,  cy - 8, COLOR_WARN);
      canvas.drawLine(cx - 3,  cy - 8,  cx + 1,  cy + 7, COLOR_WARN);
      canvas.drawLine(cx + 1,  cy + 7,  cx + 5,  cy - 3, COLOR_GREEN);
      canvas.drawLine(cx + 5,  cy - 3,  cx + 9,  cy + 6, COLOR_ACCENT);
      break;
    }
    case 5: { // Sun activity: sun disc with rays
      canvas.fillCircle(cx, cy, 6, 0xFFE0);
      canvas.drawCircle(cx, cy, 7, COLOR_WARN);
      for (int8_t i = 0; i < 8; i++) {
        float ang = i * 45.0f * DEG_TO_RAD;
        int16_t x1 = cx + (int16_t)(9.0f * cosf(ang));
        int16_t y1 = cy + (int16_t)(9.0f * sinf(ang));
        int16_t x2 = cx + (int16_t)(12.0f * cosf(ang));
        int16_t y2 = cy + (int16_t)(12.0f * sinf(ang));
        canvas.drawLine(x1, y1, x2, y2, COLOR_WARN);
      }
      break;
    }
    case 6: { // Weather: sun, cloud, and raindrops
      canvas.fillCircle(cx - 5, cy - 5, 5, 0xFFE0);
      canvas.fillCircle(cx - 3, cy + 1, 5, COLOR_TEXT);
      canvas.fillCircle(cx + 3, cy - 1, 6, COLOR_TEXT);
      canvas.fillCircle(cx + 8, cy + 2, 4, COLOR_TEXT);
      canvas.fillRect(cx - 4, cy + 1, 13, 5, COLOR_TEXT);
      canvas.drawLine(cx - 4, cy + 8, cx - 6, cy + 11, COLOR_ACCENT);
      canvas.drawLine(cx + 2, cy + 8, cx,     cy + 11, COLOR_ACCENT);
      canvas.drawLine(cx + 8, cy + 8, cx + 6, cy + 11, COLOR_ACCENT);
      break;
    }
    case 7: { // System info: ESP32 IC package with pins
      canvas.drawRoundRect(cx - 7, cy - 7, 14, 14, 2, COLOR_ACCENT);
      canvas.fillRect(cx - 3, cy - 3, 6, 6, COLOR_GREEN);
      for (int8_t p = -4; p <= 4; p += 4) {
        canvas.drawLine(cx - 11, cy + p, cx - 8, cy + p, COLOR_SUBTEXT);
        canvas.drawLine(cx + 8,  cy + p, cx + 11, cy + p, COLOR_SUBTEXT);
        canvas.drawLine(cx + p, cy - 11, cx + p, cy - 8, COLOR_SUBTEXT);
        canvas.drawLine(cx + p, cy + 8,  cx + p, cy + 11, COLOR_SUBTEXT);
      }
      break;
    }
    case 8: { // About firmware: info circle with "i" symbol
      canvas.drawCircle(cx, cy, 11, COLOR_ACCENT);
      canvas.drawCircle(cx, cy, 10, COLOR_ACCENT);
      canvas.fillRect(cx - 1, cy - 6, 3, 3, COLOR_TEXT);
      canvas.fillRect(cx - 1, cy - 1, 3, 8, COLOR_TEXT);
      break;
    }
  }
}

// Vector icons for 9 items on main menu page 4
void drawMenuPage4IconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // Alarm: alarm clock with twin bells
      canvas.drawCircle(cx, cy + 1, 9, COLOR_ACCENT);
      canvas.fillCircle(cx - 7, cy - 8, 3, COLOR_WARN);
      canvas.fillCircle(cx + 7, cy - 8, 3, COLOR_WARN);
      canvas.drawLine(cx - 6, cy + 10, cx - 9, cy + 12, COLOR_SUBTEXT);
      canvas.drawLine(cx + 6, cy + 10, cx + 9, cy + 12, COLOR_SUBTEXT);
      canvas.drawLine(cx, cy + 1, cx, cy - 4, COLOR_TEXT);
      canvas.drawLine(cx, cy + 1, cx + 4, cy + 3, COLOR_WARN);
      canvas.fillCircle(cx, cy + 1, 1, COLOR_TEXT);
      break;
    }
    case 1: { // Stopwatch: stopwatch with top crown and side pusher
      canvas.fillRect(cx - 3, cy - 12, 6, 2, COLOR_ACCENT);
      canvas.drawLine(cx, cy - 10, cx, cy - 8, COLOR_ACCENT);
      canvas.drawLine(cx + 7, cy - 6, cx + 10, cy - 9, COLOR_WARN);
      canvas.drawCircle(cx, cy + 2, 9, COLOR_TEXT);
      canvas.drawLine(cx, cy + 2, cx + 5, cy - 3, COLOR_GREEN);
      canvas.fillCircle(cx, cy + 2, 2, COLOR_ACCENT);
      break;
    }
    case 2: { // Timer: hourglass
      canvas.fillRect(cx - 8, cy - 10, 16, 2, COLOR_ACCENT);
      canvas.fillRect(cx - 8, cy + 9, 16, 2, COLOR_ACCENT);
      canvas.drawLine(cx - 7, cy - 8, cx + 7, cy - 8, COLOR_TEXT);
      canvas.drawLine(cx - 7, cy - 8, cx, cy, COLOR_TEXT);
      canvas.drawLine(cx + 7, cy - 8, cx, cy, COLOR_TEXT);
      canvas.drawLine(cx, cy, cx - 7, cy + 8, COLOR_TEXT);
      canvas.drawLine(cx, cy, cx + 7, cy + 8, COLOR_TEXT);
      canvas.drawLine(cx - 7, cy + 8, cx + 7, cy + 8, COLOR_TEXT);
      canvas.fillTriangle(cx - 4, cy - 6, cx + 4, cy - 6, cx, cy - 1, COLOR_WARN);
      canvas.fillTriangle(cx, cy + 3, cx - 5, cy + 7, cx + 5, cy + 7, COLOR_WARN);
      break;
    }
    case 3: { // Flashlight: flashlight with upward light beams
      canvas.fillRect(cx - 3, cy, 6, 11, COLOR_SUBTEXT);
      canvas.fillTriangle(cx - 6, cy - 4, cx + 6, cy - 4, cx + 3, cy + 1, COLOR_ACCENT);
      canvas.fillTriangle(cx - 6, cy - 4, cx + 3, cy + 1, cx - 3, cy + 1, COLOR_ACCENT);
      canvas.fillRect(cx - 1, cy + 3, 2, 3, COLOR_WARN);
      canvas.drawLine(cx, cy - 6, cx, cy - 12, 0xFFE0);
      canvas.drawLine(cx - 4, cy - 6, cx - 8, cy - 11, 0xFFE0);
      canvas.drawLine(cx + 4, cy - 6, cx + 8, cy - 11, 0xFFE0);
      break;
    }
    case 4: { // SOS signal: red beacon with SOS label and radio waves
      canvas.fillRoundRect(cx - 11, cy - 6, 22, 13, 4, COLOR_RED);
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_TEXT, COLOR_RED);
      canvas.drawString("SOS", cx, cy + 1);
      canvas.drawArc(cx, cy, 13, 12, 220, 320, COLOR_WARN);
      canvas.drawArc(cx, cy, 13, 12, 40, 140, COLOR_WARN);
      break;
    }
    case 5: { // Morse code: telegraph dots and dashes
      canvas.fillCircle(cx - 8, cy - 4, 2, COLOR_ACCENT);
      canvas.fillRoundRect(cx - 3, cy - 6, 8, 4, 1, COLOR_WARN);
      canvas.fillCircle(cx + 8, cy - 4, 2, COLOR_ACCENT);
      canvas.fillRoundRect(cx - 10, cy + 3, 7, 4, 1, COLOR_GREEN);
      canvas.fillCircle(cx, cy + 5, 2, COLOR_TEXT);
      canvas.fillRoundRect(cx + 4, cy + 3, 7, 4, 1, COLOR_GREEN);
      break;
    }
    case 6: { // Test watch: smartwatch diagnostic body with green check + RGB bar
      // Straps
      canvas.fillRect(cx - 5, cy - 12, 10, 4, COLOR_SUBTEXT);
      canvas.fillRect(cx - 5, cy + 8, 10, 4, COLOR_SUBTEXT);
      // Watch case
      canvas.fillRoundRect(cx - 9, cy - 8, 18, 16, 3, COLOR_BG);
      canvas.drawRoundRect(cx - 9, cy - 8, 18, 16, 3, COLOR_ACCENT);
      // Side crown
      canvas.fillRect(cx + 9, cy - 3, 2, 6, COLOR_TEXT);
      // Green diagnostic checkmark inside display
      canvas.drawLine(cx - 5, cy, cx - 1, cy + 4, COLOR_GREEN);
      canvas.drawLine(cx - 1, cy + 4, cx + 6, cy - 4, COLOR_GREEN);
      canvas.drawLine(cx - 5, cy + 1, cx - 1, cy + 5, COLOR_GREEN);
      canvas.drawLine(cx - 1, cy + 5, cx + 6, cy - 3, COLOR_GREEN);
      // Mini RGB bar at bottom of watch face
      canvas.fillRect(cx - 6, cy + 5, 4, 2, TFT_RED);
      canvas.fillRect(cx - 2, cy + 5, 4, 2, TFT_GREEN);
      canvas.fillRect(cx + 2, cy + 5, 4, 2, TFT_BLUE);
      break;
    }
    case 7: { // Paint: artist palette with paint dots and brush
      canvas.drawCircle(cx - 1, cy + 1, 10, COLOR_TEXT);
      canvas.fillCircle(cx - 5, cy - 3, 2, COLOR_RED);
      canvas.fillCircle(cx + 1, cy - 5, 2, 0xFFE0);
      canvas.fillCircle(cx + 5, cy - 1, 2, COLOR_GREEN);
      canvas.fillCircle(cx - 5, cy + 4, 2, COLOR_ACCENT);
      canvas.fillCircle(cx + 3, cy + 5, 2, COLOR_BG);
      canvas.drawLine(cx + 3, cy + 2, cx + 11, cy - 9, COLOR_WARN);
      break;
    }
    case 8: { // Accel. spectrometer: vibration spectrum bars + acceleration wave
      int16_t bars[5] = {6, 12, 16, 10, 7};
      uint16_t cols[5] = {COLOR_ACCENT, COLOR_GREEN, COLOR_WARN, COLOR_GREEN, COLOR_ACCENT};
      for (int8_t b = 0; b < 5; b++) {
        int16_t bx = cx - 10 + b * 4;
        canvas.fillRect(bx, cy + 9 - bars[b], 3, bars[b], cols[b]);
      }
      canvas.drawLine(cx - 10, cy - 7, cx - 5, cy - 10, COLOR_RED);
      canvas.drawLine(cx - 5, cy - 10, cx, cy - 5, COLOR_RED);
      canvas.drawLine(cx, cy - 5, cx + 5, cy - 10, COLOR_RED);
      canvas.drawLine(cx + 5, cy - 10, cx + 10, cy - 7, COLOR_RED);
      break;
    }
  }
}

// Draw icon symbols for main menu page 5 (Bluetooth keyboard, Bluetooth mouse, Bluetooth presenter)
void drawMenuPage5IconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // Bluetooth keyboard: compact keyboard chassis + keys + Bluetooth rune
      canvas.drawRoundRect(cx - 12, cy - 2, 24, 13, 2, COLOR_TEXT);
      for (int8_t k = 0; k < 5; k++) {
        canvas.fillRect(cx - 10 + k * 4, cy + 1, 3, 2, COLOR_ACCENT);
        canvas.fillRect(cx - 10 + k * 4, cy + 4, 3, 2, COLOR_SUBTEXT);
      }
      canvas.fillRect(cx - 6, cy + 8, 12, 2, COLOR_TEXT);
      // Mini Bluetooth rune above keyboard
      int16_t bx = cx;
      int16_t by = cy - 8;
      canvas.drawLine(bx, by - 4, bx, by + 4, COLOR_ACCENT);
      canvas.drawLine(bx, by - 4, bx + 3, by - 2, COLOR_ACCENT);
      canvas.drawLine(bx + 3, by - 2, bx - 3, by + 2, COLOR_ACCENT);
      canvas.drawLine(bx - 3, by - 2, bx + 3, by + 2, COLOR_ACCENT);
      canvas.drawLine(bx + 3, by + 2, bx, by + 4, COLOR_ACCENT);
      break;
    }
    case 1: { // Bluetooth mouse: rounded mouse shell + scroll wheel + Bluetooth rune
      canvas.drawRoundRect(cx - 7, cy - 5, 14, 17, 6, COLOR_TEXT);
      canvas.drawLine(cx - 6, cy + 1, cx + 6, cy + 1, COLOR_SUBTEXT);
      canvas.drawLine(cx, cy - 5, cx, cy + 1, COLOR_SUBTEXT);
      canvas.fillRect(cx - 1, cy - 3, 2, 3, COLOR_ACCENT);
      // Mini Bluetooth rune above mouse
      int16_t bx = cx;
      int16_t by = cy - 10;
      canvas.drawLine(bx, by - 3, bx, by + 3, COLOR_ACCENT);
      canvas.drawLine(bx, by - 3, bx + 3, by - 1, COLOR_ACCENT);
      canvas.drawLine(bx + 3, by - 1, bx - 2, by + 2, COLOR_ACCENT);
      canvas.drawLine(bx - 2, by - 1, bx + 3, by + 2, COLOR_ACCENT);
      canvas.drawLine(bx + 3, by + 2, bx, by + 3, COLOR_ACCENT);
      break;
    }
    case 2: { // Bluetooth presenter: handheld slide clicker + laser emitter + Bluetooth rune
      canvas.drawRoundRect(cx - 5, cy - 4, 10, 17, 4, COLOR_TEXT);
      // Red laser emitter dot & beam at top of clicker
      canvas.fillCircle(cx, cy - 4, 1, COLOR_RED);
      canvas.drawLine(cx, cy - 6, cx, cy - 11, COLOR_RED);
      canvas.drawLine(cx - 3, cy - 9, cx - 1, cy - 7, COLOR_WARN);
      canvas.drawLine(cx + 3, cy - 9, cx + 1, cy - 7, COLOR_WARN);
      // Slide prev/next buttons on presenter body
      canvas.fillRect(cx - 3, cy, 2, 3, COLOR_ACCENT);
      canvas.fillRect(cx + 1, cy, 2, 3, COLOR_ACCENT);
      canvas.fillCircle(cx, cy + 7, 1, COLOR_GREEN);
      // Mini Bluetooth rune to the right
      int16_t bx = cx + 9;
      int16_t by = cy - 6;
      canvas.drawLine(bx, by - 3, bx, by + 3, COLOR_ACCENT);
      canvas.drawLine(bx, by - 3, bx + 2, by - 1, COLOR_ACCENT);
      canvas.drawLine(bx + 2, by - 1, bx - 2, by + 1, COLOR_ACCENT);
      canvas.drawLine(bx - 2, by - 1, bx + 2, by + 1, COLOR_ACCENT);
      canvas.drawLine(bx + 2, by + 1, bx, by + 3, COLOR_ACCENT);
      break;
    }
    case 3: { // Color table: 3x2 vibrant RGB/CMYK swatch palette grid
      canvas.drawRoundRect(cx - 12, cy - 9, 24, 18, 3, COLOR_TEXT);
      canvas.fillRect(cx - 10, cy - 7, 6, 6, 0xF800); // Red
      canvas.fillRect(cx - 3,  cy - 7, 6, 6, 0x07E0); // Green
      canvas.fillRect(cx + 4,  cy - 7, 6, 6, 0x001F); // Blue
      canvas.fillRect(cx - 10, cy + 1, 6, 6, 0x07FF); // Cyan
      canvas.fillRect(cx - 3,  cy + 1, 6, 6, 0xF81F); // Magenta
      canvas.fillRect(cx + 4,  cy + 1, 6, 6, 0xFFE0); // Yellow
      break;
    }
    case 4: { // Resistor table: axial resistor body with metallic leads and 4 color bands
      canvas.drawFastHLine(cx - 14, cy, 5, COLOR_SUBTEXT);
      canvas.drawFastHLine(cx - 14, cy + 1, 5, COLOR_SUBTEXT);
      canvas.drawFastHLine(cx + 9, cy, 5, COLOR_SUBTEXT);
      canvas.drawFastHLine(cx + 9, cy + 1, 5, COLOR_SUBTEXT);
      canvas.fillRoundRect(cx - 9, cy - 5, 18, 11, 3, 0xD5B1); // Tan ceramic body
      canvas.drawRoundRect(cx - 9, cy - 5, 18, 11, 3, COLOR_TEXT);
      canvas.fillRect(cx - 6, cy - 4, 2, 9, 0xF800); // Band 1: Red
      canvas.fillRect(cx - 2, cy - 4, 2, 9, 0x981F); // Band 2: Violet
      canvas.fillRect(cx + 2, cy - 4, 2, 9, 0xFD20); // Multiplier: Orange
      canvas.fillRect(cx + 6, cy - 4, 2, 9, 0xFEA0); // Tolerance: Gold
      break;
    }
    case 5: { // Voltage divider: Vin -> R1 -> Vout tap -> R2 -> GND schematic symbol
      // Top Vin dot and lead
      canvas.fillCircle(cx - 3, cy - 11, 2, COLOR_WARN);
      canvas.drawFastVLine(cx - 3, cy - 9, 3, COLOR_TEXT);
      // Top resistor R1
      canvas.drawRect(cx - 6, cy - 6, 6, 5, COLOR_ACCENT);
      // Middle junction & Vout tap arrow right
      canvas.drawFastVLine(cx - 3, cy - 1, 3, COLOR_TEXT);
      canvas.fillCircle(cx - 3, cy, 2, COLOR_GREEN);
      canvas.drawFastHLine(cx - 1, cy, 9, COLOR_GREEN);
      canvas.fillCircle(cx + 8, cy, 2, COLOR_GREEN);
      // Bottom resistor R2
      canvas.drawRect(cx - 6, cy + 2, 6, 5, COLOR_ACCENT);
      // Ground bars
      canvas.drawFastVLine(cx - 3, cy + 7, 3, COLOR_TEXT);
      canvas.drawFastHLine(cx - 7, cy + 10, 9, COLOR_SUBTEXT);
      canvas.drawFastHLine(cx - 5, cy + 12, 5, COLOR_SUBTEXT);
      break;
    }
    case 6: { // Note chart: beamed musical eighth note symbol
      // Two note heads
      canvas.fillCircle(cx - 6, cy + 7, 4, COLOR_ACCENT);
      canvas.fillCircle(cx + 6, cy + 5, 4, COLOR_WARN);
      // Stems
      canvas.drawFastVLine(cx - 2, cy - 8, 15, COLOR_TEXT);
      canvas.drawFastVLine(cx - 3, cy - 8, 15, COLOR_TEXT);
      canvas.drawFastVLine(cx + 10, cy - 10, 15, COLOR_TEXT);
      canvas.drawFastVLine(cx + 9, cy - 10, 15, COLOR_TEXT);
      // Slanted beam connecting stems
      canvas.drawLine(cx - 3, cy - 8, cx + 10, cy - 10, COLOR_ACCENT);
      canvas.drawLine(cx - 3, cy - 7, cx + 10, cy - 9, COLOR_ACCENT);
      canvas.drawLine(cx - 3, cy - 6, cx + 10, cy - 8, COLOR_ACCENT);
      // Mini staff lines behind note
      canvas.drawFastHLine(cx - 12, cy - 1, 7, COLOR_SUBTEXT);
      canvas.drawFastHLine(cx - 12, cy + 2, 5, COLOR_SUBTEXT);
      break;
    }
    case 7: { // PCB trace width: routed copper trace with gold via pads and caliper arrows
      // Green PCB substrate outline
      canvas.drawRoundRect(cx - 13, cy - 10, 26, 20, 3, COLOR_GREEN);
      // Routed copper trace (horizontal -> 45 deg -> horizontal)
      canvas.fillRect(cx - 9, cy + 3, 7, 3, COLOR_WARN);
      canvas.drawLine(cx - 2, cy + 4, cx + 3, cy - 4, COLOR_WARN);
      canvas.drawLine(cx - 1, cy + 4, cx + 4, cy - 4, COLOR_WARN);
      canvas.drawLine(cx - 2, cy + 5, cx + 3, cy - 3, COLOR_WARN);
      canvas.fillRect(cx + 3, cy - 5, 6, 3, COLOR_WARN);
      // Via pads with drill holes
      canvas.fillCircle(cx - 9, cy + 4, 3, COLOR_ACCENT);
      canvas.fillCircle(cx - 9, cy + 4, 1, COLOR_BG);
      canvas.fillCircle(cx + 9, cy - 4, 3, COLOR_ACCENT);
      canvas.fillCircle(cx + 9, cy - 4, 1, COLOR_BG);
      // Width caliper arrows top-left
      canvas.drawFastVLine(cx - 6, cy - 7, 6, COLOR_TEXT);
      canvas.drawFastHLine(cx - 9, cy - 7, 7, COLOR_TEXT);
      canvas.drawFastHLine(cx - 9, cy - 2, 7, COLOR_TEXT);
      break;
    }
    case 8: { // Wi-Fi SDR: 2.4 GHz RF spectrum peaks + waterfall bars + antenna mast
      // Antenna mast left
      canvas.drawFastVLine(cx - 9, cy - 9, 19, COLOR_TEXT);
      canvas.drawLine(cx - 12, cy - 6, cx - 9, cy - 10, COLOR_ACCENT);
      canvas.drawLine(cx - 6, cy - 6, cx - 9, cy - 10, COLOR_ACCENT);
      canvas.fillCircle(cx - 9, cy - 10, 1, COLOR_RED);
      // Spectrum peaks
      canvas.drawLine(cx - 4, cy + 1, cx - 1, cy - 6, COLOR_ACCENT);
      canvas.drawLine(cx - 1, cy - 6, cx + 2, cy + 1, COLOR_ACCENT);
      canvas.drawLine(cx + 2, cy + 1, cx + 5, cy - 9, COLOR_WARN);
      canvas.drawLine(cx + 5, cy - 9, cx + 8, cy + 1, COLOR_WARN);
      canvas.drawLine(cx + 8, cy + 1, cx + 11, cy - 4, COLOR_GREEN);
      // Mini waterfall rows below
      canvas.fillRect(cx - 4, cy + 4, 16, 2, COLOR_ACCENT);
      canvas.fillRect(cx - 4, cy + 7, 16, 2, COLOR_GREEN);
      canvas.fillRect(cx + 3, cy + 4, 5, 5, COLOR_RED);
      break;
    }
  }
}

// Draw minimalist vector icons inside rounded hexagons for main menu page 6 (Wi-Fi CSI)
void drawMenuPage6IconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // Wi-Fi CSI: wireless multipath arcs + motion sensing waveform & figure
      // Left emitter dot + 2 CSI radio wave arcs
      canvas.fillCircle(cx - 10, cy + 2, 2, COLOR_ACCENT);
      canvas.drawArc(cx - 10, cy + 2, 6, 5, 315, 45, COLOR_ACCENT);
      canvas.drawArc(cx - 10, cy + 2, 11, 10, 315, 45, COLOR_GREEN);
      // Right moving silhouette (head + body + stride)
      canvas.fillCircle(cx + 7, cy - 7, 2, COLOR_WARN);
      canvas.drawLine(cx + 7, cy - 4, cx + 6, cy + 3, COLOR_TEXT);
      canvas.drawLine(cx + 7, cy - 2, cx + 11, cy + 1, COLOR_TEXT);
      canvas.drawLine(cx + 7, cy - 2, cx + 3, cy + 1, COLOR_TEXT);
      canvas.drawLine(cx + 6, cy + 3, cx + 10, cy + 9, COLOR_WARN);
      canvas.drawLine(cx + 6, cy + 3, cx + 3, cy + 9, COLOR_WARN);
      // Baseline CSI pulse strip at bottom
      canvas.drawLine(cx - 11, cy + 10, cx - 5, cy + 10, COLOR_SUBTEXT);
      canvas.drawLine(cx - 5, cy + 10, cx - 3, cy + 6, COLOR_RED);
      canvas.drawLine(cx - 3, cy + 6, cx - 1, cy + 12, COLOR_RED);
      canvas.drawLine(cx - 1, cy + 12, cx + 1, cy + 10, COLOR_SUBTEXT);
      break;
    }
    case 1: { // Wi-Fi AP: hotspot antenna mast + symmetric broadcast arcs + node base
      canvas.drawLine(cx, cy - 3, cx, cy + 10, COLOR_TEXT);
      canvas.drawLine(cx - 6, cy + 10, cx + 6, cy + 10, COLOR_ACCENT);
      canvas.fillCircle(cx, cy - 4, 2, COLOR_GREEN);
      canvas.drawArc(cx, cy - 4, 6, 5, 135, 225, COLOR_ACCENT);
      canvas.drawArc(cx, cy - 4, 11, 10, 140, 220, COLOR_GREEN);
      canvas.drawArc(cx, cy - 4, 6, 5, 315, 45, COLOR_ACCENT);
      canvas.drawArc(cx, cy - 4, 11, 10, 320, 40, COLOR_GREEN);
      break;
    }
    case 2: { // NASA EPIC photo: full-disk Earth in space + atmospheric limb + DSCOVR glint
      canvas.fillCircle(cx, cy + 1, 10, 0x02B5);
      canvas.drawCircle(cx, cy + 1, 11, COLOR_ACCENT);
      // Continents & cloud swirls
      canvas.fillCircle(cx - 3, cy - 2, 3, COLOR_GREEN);
      canvas.fillCircle(cx + 3, cy + 2, 3, COLOR_GREEN);
      canvas.fillCircle(cx - 1, cy + 5, 2, COLOR_GREEN);
      canvas.drawLine(cx - 6, cy + 1, cx + 2, cy - 1, COLOR_TEXT);
      canvas.drawLine(cx - 2, cy - 5, cx + 5, cy - 4, COLOR_TEXT);
      // DSCOVR satellite glint at top-right
      canvas.fillCircle(cx + 11, cy - 10, 2, COLOR_WARN);
      canvas.drawLine(cx + 8, cy - 10, cx + 14, cy - 10, COLOR_WARN);
      break;
    }
    case 3: { // GPS SDR: GNSS satellite icon + L1 spectrum bars + waterfall strip
      uint16_t satCol = settingPowerGps ? COLOR_ACCENT : COLOR_SUBTEXT;
      uint16_t barCol = settingPowerGps ? COLOR_GREEN  : COLOR_SUBTEXT;
      uint16_t pkCol  = settingPowerGps ? COLOR_WARN   : COLOR_SUBTEXT;
      // Compact satellite top-left
      canvas.fillRect(cx - 11, cy - 11, 5, 4, satCol);
      canvas.fillRect(cx - 2, cy - 11, 5, 4, satCol);
      canvas.fillRect(cx - 6, cy - 10, 4, 4, COLOR_TEXT);
      // L1 RF spectrum bars
      canvas.fillRect(cx - 11, cy + 2, 3, 5, barCol);
      canvas.fillRect(cx - 7,  cy - 1, 3, 8, barCol);
      canvas.fillRect(cx - 3,  cy - 4, 3, 11, pkCol);
      canvas.fillRect(cx + 1,  cy - 2, 3, 9, barCol);
      canvas.fillRect(cx + 5,  cy + 1, 3, 6, barCol);
      canvas.fillRect(cx + 9,  cy + 3, 3, 4, satCol);
      // Bottom waterfall stripe
      canvas.fillRect(cx - 11, cy + 9, 23, 3, settingPowerGps ? COLOR_RED : COLOR_HEX_BORDER);
      break;
    }
    case 4: { // Lora SDR: sub-GHz antenna + chirp waves + spectrum bars
      uint16_t antCol = settingPowerLora ? COLOR_ACCENT : COLOR_SUBTEXT;
      uint16_t barCol = settingPowerLora ? COLOR_WARN   : COLOR_SUBTEXT;
      uint16_t hiCol  = settingPowerLora ? COLOR_RED    : COLOR_SUBTEXT;
      // Left sub-GHz antenna mast & RF arc
      canvas.drawLine(cx - 9, cy - 8, cx - 9, cy + 6, COLOR_TEXT);
      canvas.fillCircle(cx - 9, cy - 9, 2, antCol);
      canvas.drawArc(cx - 9, cy - 8, 5, 4, 315, 45, antCol);
      // Sub-GHz chirp spectrum peaks
      canvas.fillRect(cx - 3, cy + 1, 3, 6, antCol);
      canvas.fillRect(cx + 1, cy - 6, 3, 13, hiCol);
      canvas.fillRect(cx + 5, cy - 2, 3, 9, barCol);
      canvas.fillRect(cx + 9, cy + 2, 3, 5, antCol);
      // Bottom waterfall stripe
      canvas.fillRect(cx - 11, cy + 9, 23, 3, settingPowerLora ? COLOR_GREEN : COLOR_HEX_BORDER);
      break;
    }
    case 5: { // DTMF table: 3x3 keypad dots + right A-D column accent + bottom dual-tone bar
      for (int8_t r = 0; r < 4; r++) {
        for (int8_t c = 0; c < 4; c++) {
          int16_t kx = (int16_t)(cx - 9 + c * 6);
          int16_t ky = (int16_t)(cy - 9 + r * 5);
          uint16_t kCol = (c == 3) ? COLOR_WARN : ((r == 3 && (c == 0 || c == 2)) ? 0xF81F : COLOR_ACCENT);
          canvas.fillRect(kx, ky, 4, 3, kCol);
        }
      }
      canvas.drawLine(cx - 10, cy + 12, cx + 10, cy + 12, COLOR_GREEN);
      break;
    }
    case 6: { // DTMF decoder: microphone capsule left + dual-tone waves + # key right
      canvas.fillRoundRect(cx - 11, cy - 9, 7, 12, 3, COLOR_ACCENT);
      canvas.drawArc(cx - 8, cy + 1, 6, 5, 0, 180, COLOR_TEXT);
      canvas.drawLine(cx - 8, cy + 7, cx - 8, cy + 11, COLOR_TEXT);
      canvas.drawLine(cx - 11, cy + 11, cx - 5, cy + 11, COLOR_TEXT);
      // Right '#' DTMF glyph
      canvas.drawLine(cx + 3, cy - 8, cx + 1, cy + 8, COLOR_WARN);
      canvas.drawLine(cx + 9, cy - 8, cx + 7, cy + 8, COLOR_WARN);
      canvas.drawLine(cx - 1, cy - 3, cx + 11, cy - 3, COLOR_GREEN);
      canvas.drawLine(cx - 2, cy + 3, cx + 10, cy + 3, COLOR_GREEN);
      break;
    }
    case 7: { // Morze decoder: microphone capsule + CW dot-dash sequence + EN/RU accent
      canvas.fillRoundRect(cx - 11, cy - 9, 7, 11, 3, COLOR_GREEN);
      canvas.drawArc(cx - 8, cy, 6, 5, 0, 180, COLOR_TEXT);
      canvas.drawLine(cx - 8, cy + 6, cx - 8, cy + 10, COLOR_TEXT);
      canvas.drawLine(cx - 11, cy + 10, cx - 5, cy + 10, COLOR_TEXT);
      // CW dot-dash rows on the right
      canvas.fillCircle(cx + 2, cy - 6, 2, COLOR_ACCENT);
      canvas.fillRoundRect(cx + 6, cy - 8, 7, 4, 1, COLOR_WARN);
      canvas.fillRoundRect(cx + 1, cy - 1, 7, 4, 1, COLOR_WARN);
      canvas.fillCircle(cx + 11, cy + 1, 2, COLOR_ACCENT);
      canvas.fillCircle(cx + 2, cy + 7, 2, COLOR_TEXT);
      canvas.fillCircle(cx + 7, cy + 7, 2, COLOR_TEXT);
      canvas.fillCircle(cx + 12, cy + 7, 2, COLOR_TEXT);
      break;
    }
    case 8: { // Standard Model: iconic 5x4 color-coded particle grid (6 Quarks, 6 Leptons, 4 Gauge, 1 Higgs)
      const int16_t gx0 = cx - 12;
      const int16_t gy0 = cy - 9;
      for (uint8_t r = 0; r < 4; r++) {
        for (uint8_t c = 0; c < 5; c++) {
          if (c == 4 && r > 0) continue; // Only Higgs boson sits in column 4 row 0
          uint16_t col = 0xC9FF;
          if (c < 3 && r >= 2) col = COLOR_GREEN;
          else if (c == 3) col = COLOR_RED;
          else if (c == 4) col = COLOR_WARN;
          canvas.fillRect(gx0 + c * 5, gy0 + r * 5, 4, 4, col);
        }
      }
      break;
    }
  }
}

// Draw page 7 menu icons: Chess (#0), Checkers (#1)
void drawMenuPage7IconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // Chess: checkered mini board + crisp King silhouette
      // 4x2 checkered plinth at bottom
      for (int8_t c = 0; c < 4; c++) {
        uint16_t sqCol = (c & 1) ? 0x6249 : 0xDEBA;
        canvas.fillRect(cx - 12 + c * 6, cy + 7, 6, 5, sqCol);
      }
      canvas.drawRect(cx - 12, cy + 7, 24, 5, COLOR_SUBTEXT);
      // Chess King piece (gold cross + ivory body)
      canvas.drawFastVLine(cx, cy - 13, 6, COLOR_WARN);
      canvas.drawFastHLine(cx - 3, cy - 11, 7, COLOR_WARN);
      canvas.fillTriangle(cx - 6, cy - 5, cx + 6, cy - 5, cx, cy - 8, 0xF7BE);
      canvas.fillRoundRect(cx - 5, cy - 6, 11, 5, 2, 0xF7BE);
      canvas.fillTriangle(cx - 6, cy + 5, cx + 6, cy + 5, cx, cy - 4, 0xF7BE);
      canvas.fillRoundRect(cx - 8, cy + 3, 17, 4, 2, 0xFFE0);
      canvas.drawRoundRect(cx - 8, cy + 3, 17, 4, 2, COLOR_WARN);
      break;
    }
    case 1: { // Checkers: mini 2x2 draughts board + red & white stacked discs with crown
      int16_t bx = cx - 12;
      int16_t by = cy - 11;
      for (int8_t r = 0; r < 2; r++) {
        for (int8_t c = 0; c < 2; c++) {
          uint16_t sqCol = ((r + c) & 1) ? 0x5229 : 0xDEBA;
          canvas.fillRect(bx + c * 12, by + r * 11, 12, 11, sqCol);
        }
      }
      canvas.drawRect(bx, by, 24, 22, COLOR_SUBTEXT);
      // Red/crimson disc (top-right dark square)
      canvas.fillCircle(cx + 6, cy - 5, 5, 0xC8A5);
      canvas.drawCircle(cx + 6, cy - 5, 5, 0xFBE4);
      canvas.drawCircle(cx + 6, cy - 5, 3, 0x7802);
      // Ivory king disc (bottom-left dark square) with gold crown dot
      canvas.fillCircle(cx - 6, cy + 6, 5, 0xF7BE);
      canvas.drawCircle(cx - 6, cy + 6, 5, 0x8C71);
      canvas.fillCircle(cx - 6, cy + 6, 2, COLOR_WARN);
      break;
    }
    case 2: { // Pac-Man: yellow chomping arcade hero + pellets + mini ghost
      int16_t px = cx - 4;
      int16_t py = cy;
      canvas.fillCircle(px, py, 9, 0xFFE0);
      canvas.fillTriangle(px, py, px + 10, py - 6, px + 10, py + 6, COLOR_HEX_FILL);
      canvas.fillCircle(px - 1, py - 4, 1, 0x0000);
      // Two glowing pellets
      canvas.fillCircle(cx + 6, cy, 2, 0xFED6);
      canvas.fillCircle(cx + 12, cy, 2, 0xFED6);
      // Mini cyan ghost perched above-right
      int16_t gx = cx + 9;
      int16_t gy = cy - 8;
      canvas.fillCircle(gx, gy, 3, 0x07FF);
      canvas.fillRect(gx - 3, gy, 7, 3, 0x07FF);
      canvas.drawPixel(gx - 1, gy, 0xFFFF);
      canvas.drawPixel(gx + 1, gy, 0xFFFF);
      break;
    }
    case 3: { // Arkanoid: 3 colorful brick rows + silver/red Vaus paddle + glowing ball
      const uint16_t rowCols[3] = { 0xF800, 0xFD20, 0x07E0 };
      for (int8_t r = 0; r < 3; r++) {
        for (int8_t c = 0; c < 3; c++) {
          canvas.fillRect(cx - 12 + c * 8, cy - 11 + r * 5, 7, 4, rowCols[r]);
        }
      }
      // Ball mid-flight
      canvas.fillCircle(cx + 3, cy + 4, 2, 0xFFFF);
      // Vaus paddle at bottom
      canvas.fillRoundRect(cx - 11, cy + 8, 22, 4, 2, 0xCE79);
      canvas.fillRect(cx - 11, cy + 8, 4, 4, 0xF800);
      canvas.fillRect(cx + 7, cy + 8, 4, 4, 0xF800);
      break;
    }
    case 4: { // Flappy Bird: green pipe + golden flapping bird
      // Green pipe stub on right side
      canvas.fillRect(cx + 4, cy + 3, 7, 10, 0x1644);
      canvas.fillRect(cx + 3, cy + 1, 9, 3, 0x2705);
      canvas.fillRect(cx + 4, cy - 13, 7, 5, 0x1644);
      canvas.fillRect(cx + 3, cy - 9, 9, 3, 0x2705);
      // Golden bird body
      canvas.fillCircle(cx - 4, cy - 1, 6, 0xFFE0);
      canvas.drawCircle(cx - 4, cy - 1, 6, 0x8200);
      // White wing
      canvas.fillRoundRect(cx - 9, cy - 1, 6, 3, 1, 0xFFFF);
      // Eye + pupil
      canvas.fillCircle(cx - 2, cy - 3, 2, 0xFFFF);
      canvas.drawPixel(cx - 1, cy - 3, 0x0000);
      // Orange beak
      canvas.fillTriangle(cx + 1, cy - 2, cx + 6, cy, cx + 1, cy + 2, 0xFB20);
      break;
    }
    case 5: { // Space Invaders: pixel crab invader + laser bolt + cannon
      uint16_t invCol = 0x07FF;
      // Antennae
      canvas.fillRect(cx - 6, cy - 11, 2, 2, invCol);
      canvas.fillRect(cx + 4, cy - 11, 2, 2, invCol);
      // Alien body + eyes
      canvas.fillRect(cx - 7, cy - 9, 14, 6, invCol);
      canvas.fillRect(cx - 4, cy - 7, 2, 2, COLOR_HEX_FILL);
      canvas.fillRect(cx + 2, cy - 7, 2, 2, COLOR_HEX_FILL);
      // Arms & legs
      canvas.fillRect(cx - 9, cy - 7, 2, 4, invCol);
      canvas.fillRect(cx + 7, cy - 7, 2, 4, invCol);
      canvas.fillRect(cx - 5, cy - 3, 2, 3, invCol);
      canvas.fillRect(cx + 3, cy - 3, 2, 3, invCol);
      // Yellow laser bolt
      canvas.fillRect(cx - 1, cy + 1, 2, 5, 0xFFE0);
      // Mini green cannon at bottom
      canvas.fillRect(cx - 7, cy + 9, 14, 3, 0x07E0);
      canvas.fillRect(cx - 2, cy + 7, 4, 2, 0x07E0);
      break;
    }
    case 6: { // Tetris: multicolored tetromino blocks
      canvas.fillRect(cx - 9, cy + 4, 5, 5, COLOR_ACCENT);
      canvas.fillRect(cx - 3, cy + 4, 5, 5, COLOR_ACCENT);
      canvas.fillRect(cx + 3, cy + 4, 5, 5, COLOR_WARN);
      canvas.fillRect(cx + 3, cy - 2, 5, 5, COLOR_WARN);
      canvas.fillRect(cx - 9, cy - 2, 5, 5, COLOR_GREEN);
      canvas.fillRect(cx - 3, cy - 2, 5, 5, 0xF81F);
      canvas.fillRect(cx - 3, cy - 8, 5, 5, 0xF81F);
      canvas.fillRect(cx + 3, cy - 8, 5, 5, 0xFFE0);
      break;
    }
    case 7: { // Wastelad: Pip-Boy phosphor green CRT frame + RPG hero with blade & shield
      uint16_t crtBg = 0x0142;
      uint16_t crtFg = 0x1FE8;
      canvas.fillRoundRect(cx - 12, cy - 11, 24, 22, 3, crtBg);
      canvas.drawRoundRect(cx - 12, cy - 11, 24, 22, 3, crtFg);
      // Hero head + hair tuft
      canvas.fillCircle(cx - 1, cy - 4, 4, crtFg);
      canvas.drawLine(cx - 4, cy - 8, cx + 2, cy - 9, 0xFEA0);
      // Hero torso & boots
      canvas.fillRect(cx - 4, cy + 1, 6, 6, crtFg);
      canvas.fillRect(cx - 4, cy + 7, 2, 2, crtFg);
      canvas.fillRect(cx, cy + 7, 2, 2, crtFg);
      // Shield on left, blade on right
      canvas.fillRoundRect(cx - 9, cy, 4, 6, 1, 0x0589);
      canvas.drawLine(cx + 4, cy + 3, cx + 9, cy - 5, 0xFEA0);
      canvas.drawLine(cx + 5, cy + 3, cx + 10, cy - 5, 0xFEA0);
      break;
    }
    case 8: { // Atomic Command: Pip-Boy radar sky + incoming ICBM trails + airburst & dome
      uint16_t crtBg = 0x0142;
      uint16_t crtFg = 0x1FE8;
      canvas.fillRoundRect(cx - 12, cy - 11, 24, 22, 3, crtBg);
      canvas.drawRoundRect(cx - 12, cy - 11, 24, 22, 3, crtFg);
      // Incoming missile trails
      canvas.drawLine(cx - 9, cy - 9, cx - 2, cy - 2, 0xF9A6);
      canvas.drawLine(cx + 8, cy - 9, cx + 3, cy - 1, 0xFEA0);
      // Airburst intercept blast
      canvas.drawCircle(cx - 1, cy - 2, 4, crtFg);
      canvas.fillCircle(cx - 1, cy - 2, 2, 0xFEA0);
      // Horizon + Vault battery + monuments
      canvas.drawFastHLine(cx - 10, cy + 7, 20, crtFg);
      canvas.fillRect(cx - 9, cy + 3, 3, 4, crtFg);
      canvas.fillRect(cx + 6, cy + 2, 3, 5, crtFg);
      canvas.fillTriangle(cx - 4, cy + 7, cx + 4, cy + 7, cx, cy + 2, crtFg);
      break;
    }
  }
}

// Draw page-8 icons (Zeta Invaders, Grognak & the Ruby Ruins, Automatron, Nuka Tapper)
void drawMenuPage8IconSymbol(int8_t index, int16_t cx, int16_t cy) {
  switch (index) {
    case 0: { // Zeta Invaders: Pip-Boy CRT frame + Zetan saucer & laser bolt
      uint16_t crtBg = 0x0142;
      uint16_t crtFg = 0x1FE8;
      canvas.fillRoundRect(cx - 12, cy - 11, 24, 22, 3, crtBg);
      canvas.drawRoundRect(cx - 12, cy - 11, 24, 22, 3, crtFg);
      // Zetan UFO saucer
      canvas.fillRoundRect(cx - 5, cy - 7, 10, 4, 2, 0xFEA0);
      canvas.fillRoundRect(cx - 9, cy - 4, 18, 4, 2, crtFg);
      canvas.fillRect(cx - 5, cy - 3, 2, 2, crtBg);
      canvas.fillRect(cx - 1, cy - 3, 2, 2, 0xFB2C);
      canvas.fillRect(cx + 3, cy - 3, 2, 2, crtBg);
      // Laser bolt & cannon
      canvas.fillRect(cx - 1, cy + 1, 2, 4, 0xFEA0);
      canvas.fillRect(cx - 5, cy + 6, 10, 3, crtFg);
      canvas.fillRect(cx - 2, cy + 4, 4, 2, crtFg);
      break;
    }
    case 1: { // Grognak & the Ruby Ruins: Pip-Boy CRT frame + battle axe & glowing ruby
      uint16_t crtBg = 0x0142;
      uint16_t crtFg = 0x1FE8;
      canvas.fillRoundRect(cx - 12, cy - 11, 24, 22, 3, crtBg);
      canvas.drawRoundRect(cx - 12, cy - 11, 24, 22, 3, crtFg);
      // Double-headed barbarian battle axe
      canvas.drawLine(cx - 6, cy + 8, cx + 6, cy - 7, 0xFEA0);
      canvas.drawLine(cx - 5, cy + 8, cx + 7, cy - 7, 0xFEA0);
      canvas.fillTriangle(cx + 1, cy - 4, cx + 8, cy - 9, cx + 9, cy - 1, crtFg);
      canvas.fillTriangle(cx + 1, cy - 4, cx - 4, cy - 9, cx - 2, cy - 1, crtFg);
      // Glowing Ruby gem
      canvas.fillTriangle(cx - 5, cy + 1, cx - 9, cy + 5, cx - 1, cy + 5, 0xFB2C);
      canvas.fillTriangle(cx - 5, cy + 9, cx - 9, cy + 5, cx - 1, cy + 5, 0xFEA0);
      break;
    }
    case 2: { // Automatron: Pip-Boy CRT frame + Mechanist robot dome & laser eye
      uint16_t crtBg = 0x0142;
      uint16_t crtFg = 0x1FE8;
      canvas.fillRoundRect(cx - 12, cy - 11, 24, 22, 3, crtBg);
      canvas.drawRoundRect(cx - 12, cy - 11, 24, 22, 3, crtFg);
      // Antenna
      canvas.drawFastVLine(cx, cy - 9, 4, 0xFEA0);
      canvas.fillCircle(cx, cy - 9, 1, 0xFB2C);
      // Robot head & visor
      canvas.fillRoundRect(cx - 6, cy - 5, 12, 8, 2, crtFg);
      canvas.fillRect(cx - 4, cy - 3, 8, 3, crtBg);
      canvas.fillRect(cx - 2, cy - 2, 4, 2, 0xFB2C);
      // Torso & twin claws
      canvas.fillRect(cx - 5, cy + 4, 10, 4, 0xFEA0);
      canvas.drawFastHLine(cx - 9, cy + 5, 4, crtFg);
      canvas.drawFastHLine(cx + 5, cy + 5, 4, crtFg);
      break;
    }
    case 3: { // Nuka Tapper: Pip-Boy CRT frame + Nuka-Cola rocket bottle & bar counter
      uint16_t crtBg = 0x0142;
      uint16_t crtFg = 0x1FE8;
      canvas.fillRoundRect(cx - 12, cy - 11, 24, 22, 3, crtBg);
      canvas.drawRoundRect(cx - 12, cy - 11, 24, 22, 3, crtFg);
      // Nuka-Cola bottle silhouette
      canvas.fillRect(cx - 2, cy - 8, 4, 3, 0xFFFF);
      canvas.fillRoundRect(cx - 4, cy - 5, 8, 9, 2, 0xFEA0);
      canvas.fillRect(cx - 3, cy - 2, 6, 3, 0xFB2C);
      // Fins + bar counter
      canvas.drawPixel(cx - 5, cy + 3, crtFg);
      canvas.drawPixel(cx + 4, cy + 3, crtFg);
      canvas.fillRect(cx - 9, cy + 5, 18, 3, crtFg);
      break;
    }
    case 4: { // OpenStreetMap: folded street map + roads + red location pin
      // Three-panel folded paper map
      canvas.fillRect(cx - 12, cy - 8, 8, 17, 0xDF1B);
      canvas.fillRect(cx - 4,  cy - 6, 8, 17, 0xCE79);
      canvas.fillRect(cx + 4,  cy - 8, 8, 17, 0xDF1B);
      canvas.drawRect(cx - 12, cy - 8, 8, 17, 0x4A69);
      canvas.drawRect(cx - 4,  cy - 6, 8, 17, 0x4A69);
      canvas.drawRect(cx + 4,  cy - 8, 8, 17, 0x4A69);
      // Park patch & river/road strokes
      canvas.fillRect(cx - 10, cy - 5, 5, 6, 0x5E6B);
      canvas.drawLine(cx - 11, cy + 4, cx + 11, cy - 3, 0xFD60);
      canvas.drawLine(cx - 4, cy + 8, cx + 6, cy - 6, 0x05BF);
      // Red location pin at center-top
      canvas.fillCircle(cx + 1, cy - 5, 4, COLOR_RED);
      canvas.fillTriangle(cx - 2, cy - 3, cx + 4, cy - 3, cx + 1, cy + 3, COLOR_RED);
      canvas.fillCircle(cx + 1, cy - 5, 1, TFT_WHITE);
      break;
    }
    case 5: { // TV Out: retro CRT television with rabbit-ear antennas, scanlines & yellow RCA jack
      // Rabbit-ear V antennas
      canvas.drawLine(cx - 2, cy - 8, cx - 8, cy - 13, COLOR_SUBTEXT);
      canvas.drawLine(cx + 2, cy - 8, cx + 8, cy - 13, COLOR_SUBTEXT);
      canvas.fillCircle(cx - 8, cy - 13, 1, COLOR_ACCENT);
      canvas.fillCircle(cx + 8, cy - 13, 1, COLOR_ACCENT);
      // CRT cabinet body
      canvas.fillRoundRect(cx - 12, cy - 8, 24, 18, 3, 0x39E7);
      canvas.drawRoundRect(cx - 12, cy - 8, 24, 18, 3, COLOR_TEXT);
      // Monochrome composite screen with scanlines
      canvas.fillRoundRect(cx - 9, cy - 5, 14, 12, 2, 0x0841);
      canvas.drawFastHLine(cx - 8, cy - 2, 12, COLOR_GREEN);
      canvas.drawFastHLine(cx - 8, cy + 1, 10, COLOR_ACCENT);
      canvas.drawFastHLine(cx - 8, cy + 4, 12, COLOR_GREEN);
      // Right-side yellow RCA composite video dot & tuning dial
      canvas.fillCircle(cx + 8, cy - 2, 2, 0xFFE0);
      canvas.fillCircle(cx + 8, cy + 4, 2, COLOR_SUBTEXT);
      // Stand feet
      canvas.fillRect(cx - 8, cy + 10, 4, 2, COLOR_SUBTEXT);
      canvas.fillRect(cx + 4, cy + 10, 4, 2, COLOR_SUBTEXT);
      break;
    }
    case 6: { // Voice recorder: studio condenser microphone with grille, cradle, stand & red REC dot
      // Microphone capsule
      canvas.fillRoundRect(cx - 4, cy - 12, 9, 14, 4, COLOR_ACCENT);
      canvas.drawRoundRect(cx - 4, cy - 12, 9, 14, 4, COLOR_TEXT);
      // Capsule grille lines
      canvas.drawFastHLine(cx - 3, cy - 8, 7, COLOR_BG);
      canvas.drawFastHLine(cx - 3, cy - 5, 7, COLOR_BG);
      canvas.drawFastHLine(cx - 3, cy - 2, 7, COLOR_BG);
      // U-shaped cradle around lower capsule
      canvas.drawFastVLine(cx - 7, cy - 4, 6, COLOR_TEXT);
      canvas.drawFastVLine(cx + 7, cy - 4, 6, COLOR_TEXT);
      canvas.drawFastHLine(cx - 7, cy + 2, 15, COLOR_TEXT);
      canvas.drawFastHLine(cx - 6, cy + 3, 13, COLOR_SUBTEXT);
      // Stand stem & base
      canvas.fillRect(cx - 1, cy + 3, 3, 6, COLOR_TEXT);
      canvas.fillRoundRect(cx - 6, cy + 9, 13, 3, 1, COLOR_TEXT);
      // Acoustic wave accents on left & right
      canvas.drawFastVLine(cx - 11, cy - 9, 7, COLOR_SUBTEXT);
      canvas.drawFastVLine(cx + 11, cy - 9, 7, COLOR_SUBTEXT);
      // Red REC indicator dot at top-right
      canvas.fillCircle(cx + 9, cy - 11, 2, COLOR_RED);
      break;
    }
  }
}

// ============================================================================
// 7. COMMON UI ELEMENTS AND SCREEN RENDERING
// ============================================================================

// Forward declarations for TV Out state & charging interlock (defined in app_tv_out.h)
extern volatile bool tvOutEnabled;
void stopTvOutMode();
void enforceTvOutChargingSafety();

// Top status bar: Wi-Fi, USB/TV port mode icon, HH:MM, ESP32 temp, and battery icon with % inside
void drawTopStatusBar() {
  canvas.fillRect(0, 0, 240, 28, COLOR_TOPBAR);

  // 1. Wi-Fi status icon (x = 40..54, green = connected, gray crossed with red = disconnected)
  bool wifiConnected = (WiFi.status() == WL_CONNECTED);
  uint16_t wifiCol = wifiConnected ? COLOR_GREEN : COLOR_SUBTEXT;
  int16_t wx = 47;
  int16_t wy = 20;
  canvas.fillCircle(wx, wy, 1, wifiCol);
  canvas.drawArc(wx, wy, 4, 3, 225, 315, wifiCol);
  canvas.drawArc(wx, wy, 7, 6, 225, 315, wifiCol);
  canvas.drawArc(wx, wy, 10, 9, 225, 315, wifiCol);
  if (!wifiConnected) {
    canvas.drawLine(wx - 7, wy - 10, wx + 7, wy + 1, COLOR_RED);
    canvas.drawLine(wx - 6, wy - 10, wx + 8, wy + 1, COLOR_RED);
  }

  // 2. USB Serial / TV Out mode indicator icon (x = 57..80, y = 6..21)
  if (tvOutEnabled) {
    // Mini CRT TV icon with V-antennas + "TV" label
    canvas.drawLine(69, 6, 65, 2, COLOR_GREEN);
    canvas.drawLine(69, 6, 73, 2, COLOR_GREEN);
    canvas.fillRoundRect(57, 6, 24, 16, 3, 0x0A43);
    canvas.drawRoundRect(57, 6, 24, 16, 3, COLOR_GREEN);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(COLOR_GREEN, 0x0A43);
    canvas.drawString("TV", 69, 14);
  } else {
    // Mini USB plug icon with top prongs + "USB" label
    canvas.fillRect(64, 4, 3, 2, COLOR_ACCENT);
    canvas.fillRect(71, 4, 3, 2, COLOR_ACCENT);
    canvas.fillRoundRect(57, 6, 24, 16, 3, COLOR_HEX_FILL);
    canvas.drawRoundRect(57, 6, 24, 16, 3, COLOR_ACCENT);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString("USB", 69, 14);
  }

  // 3. Current RTC time HH:MM (center x = 103, spans ~84..122)
  char timeBuf[8];
  snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u", rtcTime.hour, rtcTime.minute);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
  canvas.drawString(timeBuf, 103, 14);

  // 4. ESP32 internal die temperature (center x = 141, spans ~126..155)
  int espTempInt = (int)lroundf(currentTempC);
  if (espTempInt < -40) espTempInt = -40;
  if (espTempInt > 150) espTempInt = 150;
  uint16_t tempCol = (espTempInt >= 65) ? COLOR_RED
                   : ((espTempInt >= 48) ? COLOR_WARN : COLOR_ACCENT);
  char tNumBuf[8];
  snprintf(tNumBuf, sizeof(tNumBuf), "%d", espTempInt);
  int16_t numW   = (int16_t)(strlen(tNumBuf) * 6);
  int16_t totalW = (int16_t)(numW + 4 + 6);
  int16_t tx     = (int16_t)(141 - (totalW / 2));
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(tempCol, COLOR_TOPBAR);
  canvas.drawString(tNumBuf, tx, 14);
  canvas.drawCircle(tx + numW + 1, 11, 1, tempCol);
  canvas.drawString("C", tx + numW + 4, 14);

  // 5. Battery icon with charge % displayed inside (x = 160..195, y = 6..21)
  int16_t bx = 160, by = 6;
  uint16_t batFrameCol = batteryCharging ? 0xFFE0 : COLOR_SUBTEXT;
  canvas.fillRect(bx + 1, by + 1, 31, 14, COLOR_BG);
  canvas.drawRect(bx, by, 33, 16, batFrameCol);
  canvas.fillRect(bx + 33, by + 4, 3, 8, batFrameCol);

  int16_t fillW = (int16_t)(((int16_t)batteryPercent * 29) / 100);
  uint16_t batFillCol = batteryCharging
                        ? 0x04A2
                        : ((batteryPercent > 20) ? 0x04A2 : 0x9000);
  if (fillW > 0) {
    canvas.fillRect(bx + 2, by + 2, fillW, 12, batFillCol);
  }

  // Percentage label centered inside the battery icon (transparent text background)
  char batPctBuf[8];
  snprintf(batPctBuf, sizeof(batPctBuf), "%u%%", (unsigned)batteryPercent);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString(batPctBuf, bx + 16, by + 8);

  // Compact charging lightning bolt on left edge of battery icon while charging
  if (batteryCharging) {
    int16_t lx = bx;
    int16_t ly = by + 8;
    canvas.drawLine(lx + 2, ly - 6, lx - 2, ly, COLOR_BG);
    canvas.drawLine(lx - 2, ly, lx + 2, ly, COLOR_BG);
    canvas.drawLine(lx + 2, ly, lx - 2, ly + 6, COLOR_BG);
    canvas.fillTriangle(lx + 1, ly - 5, lx - 3, ly + 1, lx + 1, ly + 1, 0xFFE0);
    canvas.fillTriangle(lx - 1, ly - 1, lx + 3, ly - 1, lx - 1, ly + 5, 0xFFE0);
  }
}

// Left arrow button in top-left corner of main menu
void drawTopLeftArrowIcon() {
  canvas.fillRoundRect(4, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(4, 2, 32, 24, 6, COLOR_ACCENT);
  canvas.fillTriangle(12, 14, 25, 7, 25, 21, COLOR_ACCENT);
}

// Right arrow button in top-right corner of main menu
void drawTopRightArrowIcon() {
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, COLOR_ACCENT);
  canvas.fillTriangle(228, 14, 215, 7, 215, 21, COLOR_ACCENT);
}

// Close X icon in top-left corner to exit to main menu
void drawTopLeftCloseIcon() {
  canvas.fillRoundRect(4, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(4, 2, 32, 24, 6, COLOR_RED);
  canvas.drawLine(14, 8, 26, 20, COLOR_RED);
  canvas.drawLine(15, 8, 26, 19, COLOR_RED);
  canvas.drawLine(26, 8, 14, 20, COLOR_RED);
  canvas.drawLine(25, 8, 14, 19, COLOR_RED);
}

// Gear icon in top-right corner (Clock and IR)
void drawTopRightGearIcon(bool active) {
  uint16_t borderCol = active ? COLOR_WARN : COLOR_ACCENT;
  uint16_t gearCol   = active ? COLOR_WARN : COLOR_TEXT;

  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, borderCol);

  int16_t cx = 220, cy = 14;
  for (int8_t i = 0; i < 8; i++) {
    float a = i * 45.0f * DEG_TO_RAD;
    int16_t gx = cx + (int16_t)(7.0f * cosf(a));
    int16_t gy = cy + (int16_t)(7.0f * sinf(a));
    canvas.fillCircle(gx, gy, 2, gearCol);
  }
  canvas.fillCircle(cx, cy, 6, gearCol);
  canvas.fillCircle(cx, cy, 3, COLOR_HEX_FILL);
}

// drawTopRightFuncIcon (app_calc.h), drawTopRightSatIcon (app_earth_sat.h),
// drawTopRightZeroIcon (app_step_counter.h) & drawTopRightGpsPageIcon (app_gps.h) extracted

// Get center coordinates of a hexagon in the 3x3 grid by index (0..8)
void getHexGridCenter(int8_t index, int16_t &cx, int16_t &cy) {
  int8_t col = index % 3;
  int8_t row = index / 3;
  cx = 44 + col * 76;  // 44, 120, 196
  cy = 62 + row * 68;  // 62, 130, 198
}

// Draw label below a hexagon (1 or 2 lines for longer titles)
void drawMenuLabel(const char* text, int16_t cx, int16_t y, uint16_t textColor) {
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(textColor, COLOR_BG);

  size_t len = strlen(text);
  const char* bestSp = NULL;
  if (len > 10) {
    size_t mid = len / 2;
    size_t bestDist = len;
    for (const char* p = text; *p != '\0'; p++) {
      if (*p == ' ') {
        size_t pos = (size_t)(p - text);
        size_t dist = (pos > mid) ? (pos - mid) : (mid - pos);
        if (dist < bestDist) {
          bestDist = dist;
          bestSp = p;
        }
      }
    }
  }

  if (settingUiLang == UI_LANG_ZH || settingUiLang == UI_LANG_AR) {
    drawUiText(text, cx, y - 2, textColor, COLOR_BG, 1, 1, 0);
  } else if (bestSp != NULL) {
    char line1[24];
    uint8_t len1 = (uint8_t)(bestSp - text);
    if (len1 >= sizeof(line1)) len1 = (uint8_t)(sizeof(line1) - 1);
    memcpy(line1, text, len1);
    line1[len1] = '\0';

    if (settingUiLang == UI_LANG_RU) {
      drawUiText(line1, cx, y - 1, textColor, COLOR_BG, 1, 1, 0);
      drawUiText(bestSp + 1, cx, y + 7, textColor, COLOR_BG, 1, 1, 0);
    } else {
      canvas.drawString(line1, cx, y - 1);
      canvas.drawString(bestSp + 1, cx, y + 7);
    }
  } else {
    if (settingUiLang == UI_LANG_RU) {
      drawUiText(text, cx, y + 1, textColor, COLOR_BG, 1, 1, 0);
    } else {
      canvas.drawString(text, cx, y + 1);
    }
  }
}

// Check whether a main menu tile is currently active based on GPS, LoRa, and Wi-Fi power settings
bool isMainMenuIconEnabled(uint8_t page, int8_t idx) {
  if (idx < 0 || idx >= 9) return false;
  if (page == 0) {
    if (idx == 3) return settingPowerGps; // GPS requires GPS power enabled
    return true;
  }
  if (page == 1) {
    // Wi-Fi connect, Wi-Fi list, Wi-Fi analyzer, Wi-Fi info, Wi-Fi jam, Hosts scan
    if (idx <= 5) return settingWifiEnabled;
    return true;
  }
  if (page == 2) {
    // Sun activity (#5), Weather (#6)
    if (idx == 5 || idx == 6) return settingWifiEnabled;
    return true;
  }
  if (page == 3) {
    return true;
  }
  if (page == 4) {
    // Wi-Fi SDR (#8)
    if (idx == 8) return settingWifiEnabled;
    return true;
  }
  if (page == 5) {
    // Wi-Fi CSI (#0), Wi-Fi AP (#1), NASA EPIC photo (#2)
    if (idx == 0 || idx == 1 || idx == 2) return settingWifiEnabled;
    if (idx == 3) return settingPowerGps;  // GPS SDR
    if (idx == 4) return settingPowerLora; // Lora SDR
    if (idx >= 5 && idx <= 8) return true; // DTMF table, DTMF decoder, Morze decoder, Standard Model
    return false;
  }
  if (page == 6) {
    if (idx >= 0 && idx <= 8) return true; // Chess, Checkers, Pac-Man, Arkanoid, Flappy Bird, Space Invaders, Tetris, Wastelad, Atomic Command
    return false;
  }
  if (page == 7) {
    if (idx >= 0 && idx <= 3) return true; // Zeta Invaders, Grognak & the Ruby Ruins, Automatron, Nuka Tapper
    if (idx == 4) return settingWifiEnabled; // OpenStreetMap requires Wi-Fi
    if (idx == 5) return !batteryCharging;   // TV Out disabled while battery is charging
    if (idx == 6) return true;               // Voice recorder (local PDM mic + MAX98357A + LittleFS/PSRAM)
    return false;
  }
  return false;
}

const char* PIPBOY_PAGE_TABS[MAIN_MENU_PAGE_COUNT] = {
  "STAT", "NET", "DATA", "TOOLS", "RADIO", "SPEC", "GAMES", "HOLOS"
};

#define PIPBOY_VISIBLE_ROWS 5
#define PIPBOY_ROW_Y0       52
#define PIPBOY_ROW_PITCH    32
#define PIPBOY_ROW_H        29

uint8_t getPipBoyPageItemCount(uint8_t pageIdx) {
  if (pageIdx >= MAIN_MENU_PAGE_COUNT) return 0;
  uint8_t curLang = (settingUiLang < UI_LANG_COUNT) ? settingUiLang : UI_LANG_EN;
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < 9; i++) {
    if (UI_MENU_LABELS[curLang][pageIdx][i][0] != '\0') cnt++;
  }
  return cnt;
}

uint8_t getPipBoyMaxScroll(uint8_t pageIdx) {
  uint8_t cnt = getPipBoyPageItemCount(pageIdx);
  return (cnt > PIPBOY_VISIBLE_ROWS) ? (uint8_t)(cnt - PIPBOY_VISIBLE_ROWS) : 0;
}

// Draw single Pip-Boy Main Menu page shifted horizontally by xOffset (supports smooth swipe transitions)
void drawMainMenuPipBoyPageContent(uint8_t pageIdx, int16_t xOffset, uint8_t scrollOff) {
  if (xOffset <= -240 || xOffset >= 240) return;

  const uint16_t PB_BG       = 0x0060; // Deep CRT phosphor black-green (#030E05)
  const uint16_t PB_PANEL    = 0x00E1; // Terminal row background (#071D0C)
  const uint16_t PB_BORDER   = 0x1B87; // Phosphor border (#1A7038)
  const uint16_t PB_DIM      = 0x1326; // Disabled dim green (#166534)
  const uint16_t PB_BRIGHT   = 0x46EC; // Bright Pip-Boy phosphor (#4ADE80)
  const uint16_t PB_GLOW     = 0x8775; // Highlight glow (#86EFAC)
  const uint16_t PB_AMBER    = 0xFE62; // Vault-Tec amber accent (#FACC15)

  uint8_t curLang = (settingUiLang < UI_LANG_COUNT) ? settingUiLang : UI_LANG_EN;
  if (pageIdx >= MAIN_MENU_PAGE_COUNT) pageIdx = (uint8_t)(MAIN_MENU_PAGE_COUNT - 1);
  uint8_t prevPg  = (uint8_t)((pageIdx + MAIN_MENU_PAGE_COUNT - 1) % MAIN_MENU_PAGE_COUNT);
  uint8_t nextPg  = (uint8_t)((pageIdx + 1) % MAIN_MENU_PAGE_COUNT);

  uint8_t totalItems = getPipBoyPageItemCount(pageIdx);
  uint8_t maxScroll  = getPipBoyMaxScroll(pageIdx);
  if (scrollOff > maxScroll) scrollOff = maxScroll;

  canvas.setClipRect(0, 26, 240, 214);

  // Pip-Boy category tab header bar (y = 26..48)
  canvas.fillRect(4 + xOffset, 26, 232, 22, PB_PANEL);
  canvas.drawFastHLine(4 + xOffset, 48, 232, PB_BRIGHT);
  canvas.drawFastVLine(4 + xOffset, 26, 22, PB_BRIGHT);
  canvas.drawFastVLine(235 + xOffset, 26, 22, PB_BRIGHT);

  // Active center tab bracket
  canvas.fillRect(72 + xOffset, 26, 96, 22, 0x0A43);
  canvas.drawRect(72 + xOffset, 26, 96, 22, PB_BRIGHT);
  canvas.drawFastHLine(73 + xOffset, 48, 94, PB_BG); // Open bottom tab notch

  char tabBuf[24];
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(PB_DIM, PB_PANEL);
  snprintf(tabBuf, sizeof(tabBuf), "<%s", PIPBOY_PAGE_TABS[prevPg]);
  canvas.drawString(tabBuf, 10 + xOffset, 37);

  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(PB_GLOW, 0x0A43);
  snprintf(tabBuf, sizeof(tabBuf), "%u:%s", (unsigned)(pageIdx + 1), PIPBOY_PAGE_TABS[pageIdx]);
  canvas.drawString(tabBuf, 120 + xOffset, 37);

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(PB_DIM, PB_PANEL);
  snprintf(tabBuf, sizeof(tabBuf), "%s>", PIPBOY_PAGE_TABS[nextPg]);
  canvas.drawString(tabBuf, 230 + xOffset, 37);

  // 5 large readable Pip-Boy terminal rows (y = 52..212, 32px pitch, 29px row height)
  bool isEn = (curLang == UI_LANG_EN);
  bool isUtf816Lang = (curLang == UI_LANG_ZH || curLang == UI_LANG_AR ||
                       curLang == UI_LANG_FA || curLang == UI_LANG_HE);
  for (uint8_t row = 0; row < PIPBOY_VISIBLE_ROWS; row++) {
    uint8_t idx = (uint8_t)(scrollOff + row);
    if (idx >= 9) break;
    const char* labelText = UI_MENU_LABELS[curLang][pageIdx][idx];
    if (labelText[0] == '\0') continue;

    int16_t ry = (int16_t)(PIPBOY_ROW_Y0 + (int16_t)row * PIPBOY_ROW_PITCH);
    bool isEnabled = isMainMenuIconEnabled(pageIdx, (int8_t)idx);
    uint16_t rowBorder = isEnabled ? PB_BORDER : PB_DIM;
    uint16_t rowText   = isEnabled ? PB_BRIGHT : PB_DIM;

    canvas.fillRect(6 + xOffset, ry, 190, PIPBOY_ROW_H, PB_PANEL);
    canvas.drawRect(6 + xOffset, ry, 190, PIPBOY_ROW_H, rowBorder);
    canvas.fillRect(6 + xOffset, ry, 4, PIPBOY_ROW_H, isEnabled ? PB_BRIGHT : PB_DIM);

    char numBuf[6];
    snprintf(numBuf, sizeof(numBuf), "%02u", (unsigned)(idx + 1));
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(middle_left);
    canvas.setTextColor(isEnabled ? PB_AMBER : PB_DIM, PB_PANEL);
    canvas.drawString(numBuf, 13 + xOffset, ry + 15);

    int16_t clipX0 = (int16_t)(36 + xOffset);
    int16_t clipX1 = (int16_t)(clipX0 + (isEnabled ? 156 : 124));
    if (clipX0 < 0) clipX0 = 0;
    if (clipX1 > 240) clipX1 = 240;
    if (clipX1 > clipX0) {
      canvas.setClipRect(clipX0, ry + 1, (int16_t)(clipX1 - clipX0), PIPBOY_ROW_H - 2);
      if (!isEn) {
        drawUiText(labelText, 36 + xOffset, ry + 14, rowText, PB_PANEL, isUtf816Lang ? 1 : 2, 0, 1);
      } else {
        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(middle_left);
        canvas.setTextColor(rowText, PB_PANEL);
        canvas.drawString(labelText, 36 + xOffset, ry + 15);
      }
      canvas.setClipRect(0, 26, 240, 214);
    }

    if (!isEnabled) {
      canvas.setFont(&fonts::Font0);
      canvas.setTextDatum(middle_right);
      canvas.setTextColor(PB_DIM, PB_PANEL);
      canvas.drawString("OFF", 192 + xOffset, ry + 15);
    }
  }

  // Right-side Pip-Boy vertical scroll buttons & position track (x = 200..234, y = 52..209)
  bool canUp   = (scrollOff > 0);
  bool canDown = (scrollOff < maxScroll);

  canvas.fillRoundRect(200 + xOffset, 52, 34, 46, 5, PB_PANEL);
  canvas.drawRoundRect(200 + xOffset, 52, 34, 46, 5, canUp ? PB_BRIGHT : PB_DIM);
  canvas.fillTriangle(217 + xOffset, 65, 207 + xOffset, 83, 227 + xOffset, 83, canUp ? PB_GLOW : PB_DIM);

  uint8_t firstVis = (totalItems > 0) ? (uint8_t)(scrollOff + 1) : 0;
  uint8_t lastVis  = (uint8_t)(scrollOff + PIPBOY_VISIBLE_ROWS);
  if (lastVis > totalItems) lastVis = totalItems;
  char rngBuf[12];
  snprintf(rngBuf, sizeof(rngBuf), "%u-%u", (unsigned)firstVis, (unsigned)lastVis);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(PB_AMBER, PB_BG);
  canvas.drawString(rngBuf, 217 + xOffset, 111);

  canvas.drawRect(212 + xOffset, 121, 10, 34, PB_BORDER);
  if (maxScroll > 0) {
    int16_t thumbH = 12;
    int16_t travel = 32 - thumbH;
    int16_t thumbY = (int16_t)(122 + ((int32_t)scrollOff * travel) / (int32_t)maxScroll);
    canvas.fillRect(214 + xOffset, thumbY, 6, thumbH, PB_BRIGHT);
  } else {
    canvas.fillRect(214 + xOffset, 122, 6, 32, PB_DIM);
  }

  canvas.fillRoundRect(200 + xOffset, 163, 34, 46, 5, PB_PANEL);
  canvas.drawRoundRect(200 + xOffset, 163, 34, 46, 5, canDown ? PB_BRIGHT : PB_DIM);
  canvas.fillTriangle(217 + xOffset, 196, 207 + xOffset, 178, 227 + xOffset, 178, canDown ? PB_GLOW : PB_DIM);

  // Bottom Vault-Tec status footer (y = 218..238)
  canvas.drawFastHLine(4 + xOffset, 218, 232, PB_BRIGHT);
  canvas.drawFastVLine(4 + xOffset, 218, 18, PB_BRIGHT);
  canvas.drawFastVLine(235 + xOffset, 218, 18, PB_BRIGHT);
  canvas.fillRect(5 + xOffset, 219, 230, 17, PB_PANEL);

  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  canvas.setTextColor(PB_BRIGHT, PB_PANEL);
  canvas.drawString("PIP-BOY 3000", 10 + xOffset, 228);

  canvas.setTextDatum(middle_center);
  canvas.setTextColor(PB_AMBER, PB_PANEL);
  snprintf(tabBuf, sizeof(tabBuf), "PG %u/%u", (unsigned)(pageIdx + 1), (unsigned)MAIN_MENU_PAGE_COUNT);
  canvas.drawString(tabBuf, 132 + xOffset, 228);

  canvas.setTextDatum(middle_right);
  canvas.setTextColor(settingTouchSwipe ? PB_GLOW : PB_DIM, PB_PANEL);
  canvas.drawString(settingTouchSwipe ? "SWP:ON" : "SWP:OFF", 230 + xOffset, 228);

  canvas.clearClipRect();
}

// Draw Fallout Pip-Boy 3000 style Main Menu (with smooth horizontal swipe transition support)
void drawMainMenuPipBoyScreen() {
  const uint16_t PB_BG       = 0x0060; // Deep CRT phosphor black-green (#030E05)
  const uint16_t PB_SCAN     = 0x00C1; // Subtle scanline tint (#061A0A)
  const uint16_t PB_PANEL    = 0x00E1; // Terminal row background (#071D0C)
  const uint16_t PB_BRIGHT   = 0x46EC; // Bright Pip-Boy phosphor (#4ADE80)

  canvas.fillScreen(PB_BG);
  for (int16_t sy = 26; sy < 240; sy += 4) {
    canvas.drawFastHLine(0, sy, 240, PB_SCAN);
  }

  drawTopStatusBar();

  // Top-left & top-right Pip-Boy page arrows (steady chrome above swipe viewport)
  canvas.fillRoundRect(4, 3, 28, 20, 4, PB_PANEL);
  canvas.drawRoundRect(4, 3, 28, 20, 4, PB_BRIGHT);
  canvas.fillTriangle(12, 13, 22, 8, 22, 18, PB_BRIGHT);

  canvas.fillRoundRect(208, 3, 28, 20, 4, PB_PANEL);
  canvas.drawRoundRect(208, 3, 28, 20, 4, PB_BRIGHT);
  canvas.fillTriangle(228, 13, 218, 8, 218, 18, PB_BRIGHT);

  uint8_t basePage = mainMenuSwipeAnimActive ? mainMenuSwipeAnimFromPage : mainMenuPage;
  if (basePage >= MAIN_MENU_PAGE_COUNT) basePage = (uint8_t)(MAIN_MENU_PAGE_COUNT - 1);
  int16_t offX = (mainMenuSwipeDragging || mainMenuSwipeAnimActive) ? mainMenuSwipeOffsetX : 0;

  if (offX == 0) {
    drawMainMenuPipBoyPageContent(basePage, 0, pipBoyMenuScroll);
  } else {
    uint8_t neighborPage = (offX < 0)
                             ? (uint8_t)((basePage + 1) % MAIN_MENU_PAGE_COUNT)
                             : (uint8_t)((basePage + MAIN_MENU_PAGE_COUNT - 1) % MAIN_MENU_PAGE_COUNT);
    if (mainMenuSwipeAnimActive && mainMenuSwipeAnimToPage != basePage) {
      neighborPage = mainMenuSwipeAnimToPage;
    }
    int16_t neighborOffX = (offX < 0) ? (int16_t)(offX + 240) : (int16_t)(offX - 240);
    drawMainMenuPipBoyPageContent(basePage, offX, pipBoyMenuScroll);
    drawMainMenuPipBoyPageContent(neighborPage, neighborOffX, 0);
  }
}

bool isMainMenuItemHit(uint8_t pageIdx, int8_t idx, int16_t x, int16_t y) {
  if (idx < 0 || idx >= 9) return false;
  uint8_t curLang = (settingUiLang < UI_LANG_COUNT) ? settingUiLang : UI_LANG_EN;
  if (UI_MENU_LABELS[curLang][pageIdx][idx][0] == '\0') return false;

  if (settingMenuDesign == MENU_DESIGN_PIPBOY) {
    int8_t visRow = (int8_t)(idx - (int8_t)pipBoyMenuScroll);
    if (visRow < 0 || visRow >= PIPBOY_VISIBLE_ROWS) return false;
    int16_t ry = (int16_t)(PIPBOY_ROW_Y0 + (int16_t)visRow * PIPBOY_ROW_PITCH);
    return (x >= 6 && x <= 196 && y >= ry && y < ry + PIPBOY_ROW_PITCH);
  }

  int16_t cx, cy;
  getHexGridCenter(idx, cx, cy);
  if (pageIdx >= 6) {
    return (abs(x - cx) <= 32 && abs(y - (cy - 2)) <= 30);
  }
  int32_t dx = x - cx;
  int32_t dy = y - (cy - 4);
  return ((dx * dx + dy * dy) <= (28 * 28));
}

// Draw single Icons Main Menu page shifted horizontally by xOffset (supports smooth swipe transitions)
void drawMainMenuIconsPageContent(uint8_t pageIdx, int16_t xOffset) {
  if (xOffset <= -240 || xOffset >= 240) return;
  uint8_t curLang = (settingUiLang < UI_LANG_COUNT) ? settingUiLang : UI_LANG_EN;
  if (pageIdx >= MAIN_MENU_PAGE_COUNT) pageIdx = (uint8_t)(MAIN_MENU_PAGE_COUNT - 1);

  canvas.setClipRect(0, 28, 240, 212);
  for (int8_t i = 0; i < 9; i++) {
    const char* labelText = UI_MENU_LABELS[curLang][pageIdx][i];
    if (labelText[0] == '\0') continue;

    int16_t cx, cy;
    getHexGridCenter(i, cx, cy);
    cx = (int16_t)(cx + xOffset);
    if (cx < -44 || cx > 284) continue;

    bool isEnabled     = isMainMenuIconEnabled(pageIdx, i);
    uint16_t fillCol   = isEnabled ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
    uint16_t borderCol = isEnabled ? COLOR_ACCENT     : COLOR_HEX_BORDER;

    drawRoundedHexagon(cx, cy - 4, 25, 5, fillCol, borderCol);

    if (pageIdx == 0) {
      drawMenuIconSymbol(i, cx, cy - 4);
    } else if (pageIdx == 1) {
      drawMenuPage2IconSymbol(i, cx, cy - 4);
    } else if (pageIdx == 2) {
      drawMenuPage3IconSymbol(i, cx, cy - 4);
    } else if (pageIdx == 3) {
      drawMenuPage4IconSymbol(i, cx, cy - 4);
    } else if (pageIdx == 4) {
      drawMenuPage5IconSymbol(i, cx, cy - 4);
    } else if (pageIdx == 5) {
      drawMenuPage6IconSymbol(i, cx, cy - 4);
    } else if (pageIdx == 6) {
      drawMenuPage7IconSymbol(i, cx, cy - 4);
    } else {
      drawMenuPage8IconSymbol(i, cx, cy - 4);
    }

    drawMenuLabel(labelText, cx, cy + 22, isEnabled ? COLOR_TEXT : COLOR_SUBTEXT);
  }
  canvas.clearClipRect();
}

// Forward declaration required before Main Menu swipe animation helpers and app modules
void renderCurrentScreen();

// Start smooth horizontal ease-out swipe transition between Main Menu pages
void startMainMenuSwipeAnim(uint8_t fromPage, uint8_t toPage, int16_t startOff, int16_t targetOff) {
  mainMenuSwipeDragging       = false;
  mainMenuSwipeAnimActive     = true;
  mainMenuSwipeAnimFromPage   = fromPage;
  mainMenuSwipeAnimToPage     = toPage;
  mainMenuSwipeAnimStartOff   = startOff;
  mainMenuSwipeAnimTargetOff  = targetOff;
  mainMenuSwipeOffsetX        = startOff;
  mainMenuSwipeAnimStartMs    = millis();
  mainMenuSwipeLastDrawMs     = 0;
  renderCurrentScreen();
}

// Step smooth Main Menu swipe animation (cubic ease-out) from loop()
void updateMainMenuSwipeAnim() {
  if (!mainMenuSwipeAnimActive) return;
  if (currentScreen != SCREEN_MAIN_MENU || blState == BL_STATE_OFF) {
    mainMenuPage = mainMenuSwipeAnimToPage;
    mainMenuSwipeAnimActive = false;
    mainMenuSwipeOffsetX = 0;
    return;
  }

  uint32_t now = millis();
  uint32_t elapsed = now - mainMenuSwipeAnimStartMs;
  if (elapsed >= MAIN_MENU_SWIPE_ANIM_MS) {
    if (mainMenuSwipeAnimToPage != mainMenuSwipeAnimFromPage) {
      mainMenuPage = mainMenuSwipeAnimToPage;
      pipBoyMenuScroll = 0;
    }
    mainMenuSwipeAnimActive = false;
    mainMenuSwipeOffsetX = 0;
    renderCurrentScreen();
    return;
  }

  if (mainMenuSwipeLastDrawMs != 0 && (now - mainMenuSwipeLastDrawMs) < 16UL) return;
  mainMenuSwipeLastDrawMs = now;

  // Integer cubic ease-out: 1 - (1 - t)^3 in fixed-point [0..1024]
  uint32_t t1024 = (elapsed * 1024UL) / MAIN_MENU_SWIPE_ANIM_MS;
  uint32_t inv   = 1024UL - t1024;
  uint32_t inv3  = (((inv * inv) >> 10) * inv) >> 10;
  uint32_t ease  = 1024UL - inv3;
  int32_t delta  = (int32_t)mainMenuSwipeAnimTargetOff - (int32_t)mainMenuSwipeAnimStartOff;
  int16_t nextOff = (int16_t)(mainMenuSwipeAnimStartOff + (delta * (int32_t)ease) / 1024L);
  if (nextOff != mainMenuSwipeOffsetX) {
    mainMenuSwipeOffsetX = nextOff;
    renderCurrentScreen();
  }
}

// Draw main menu (Icons hex grid or Fallout Pip-Boy terminal across 8 pages with smooth swipe)
void drawMainMenuScreen() {
  if (settingMenuDesign == MENU_DESIGN_PIPBOY) {
    drawMainMenuPipBoyScreen();
    return;
  }

  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftArrowIcon();  // Left arrow for switching main menu pages
  drawTopRightArrowIcon(); // Right arrow for switching main menu pages

  uint8_t basePage = mainMenuSwipeAnimActive ? mainMenuSwipeAnimFromPage : mainMenuPage;
  if (basePage >= MAIN_MENU_PAGE_COUNT) basePage = (uint8_t)(MAIN_MENU_PAGE_COUNT - 1);
  int16_t offX = (mainMenuSwipeDragging || mainMenuSwipeAnimActive) ? mainMenuSwipeOffsetX : 0;

  if (offX == 0) {
    drawMainMenuIconsPageContent(basePage, 0);
  } else {
    uint8_t neighborPage = (offX < 0)
                             ? (uint8_t)((basePage + 1) % MAIN_MENU_PAGE_COUNT)
                             : (uint8_t)((basePage + MAIN_MENU_PAGE_COUNT - 1) % MAIN_MENU_PAGE_COUNT);
    if (mainMenuSwipeAnimActive && mainMenuSwipeAnimToPage != basePage) {
      neighborPage = mainMenuSwipeAnimToPage;
    }
    int16_t neighborOffX = (offX < 0) ? (int16_t)(offX + 240) : (int16_t)(offX - 240);
    drawMainMenuIconsPageContent(basePage, offX);
    drawMainMenuIconsPageContent(neighborPage, neighborOffX);
  }
}

// Forward declarations required by extracted app modules
void releaseBleRadioForWifi();
void stopTouchVibrationNow();
void drawTopRightModeBadge(const char* label, uint16_t borderCol);
void formatShortDateWithDow(const char* isoDate, char* outBuf, size_t outSize);
bool httpsGetPayload(const char* url, String& outPayload, size_t maxBytes, bool keepTail, int* outCode);
bool jsonExtractString(const String& src, const char* key, int fromPos, int limitPos, char* outBuf, size_t outSize, int* nextPos);
bool jsonExtractFloat(const String& src, const char* key, int fromPos, int limitPos, float* outVal, int* nextPos);
void loadWatchSettings();
void saveWatchSettings();
void applyCpuFrequencySetting();
uint8_t getBrightnessPwmFromPercent(uint8_t pct);
uint8_t getFullBrightnessPwm();
uint8_t getHalfBrightnessPwm();
uint8_t findDisplayTimeOptionIdx(uint16_t sec);
void applyUtcOffsetToDateTime(uint16_t year, uint8_t month, uint8_t day,
                              uint8_t hour, uint8_t minute, uint8_t second,
                              int8_t offsetHours, DateTimeRTC &out);
bool syncClockFromGPS();
bool syncClockFromNTP();
void adjustClockField(int8_t delta);
void drawClockSettingsScreen();
void handleClockSettingsScreenTap(int16_t x, int16_t y);
void updateClockScreen();
void drawClockScreen();
void handleClockScreenTap(int16_t x, int16_t y);
void drawSettingsScreen();
void handleSettingsScreenTap(int16_t x, int16_t y);
void weatherFreePsramBuffers();
void requestWeatherFetch();
void fetchWeatherDataNow();
void drawWeatherScreen();
void handleWeatherScreenTap(int16_t x, int16_t y);
bool startGpsSdr();
void stopGpsSdr();
void updateGpsSdr();
void drawGpsSdrScreen();
void handleGpsSdrScreenTap(int16_t x, int16_t y);
bool startLoraSdr();
void stopLoraSdr();
void updateLoraSdr();
void drawLoraSdrScreen();
void handleLoraSdrScreenTap(int16_t x, int16_t y);
void updateInclinometerTilt(float gx, float gy, float gz);
void drawInclinometerScreen();
void updateInclinometerScreen(uint32_t now);
void handleInclinometerScreenTap(int16_t x, int16_t y);
void drawTopRightSatIcon(bool active);
void drawEarthScreen();
void handleEarthScreenTap(int16_t x, int16_t y);
void handleEarthScreenDrag(int16_t tx, int16_t ty);
void handleEarthScreenRelease();
void sunFreePsramBuffers();
void requestSunActivityFetch();
void fetchSunActivityNow();
void drawSunActivityScreen();
void handleSunActivityScreenTap(int16_t x, int16_t y);
void stopSoundGenerator(void);
void stopSoundSpectrometer();
void drawDtmfTableScreen();
void handleDtmfTableScreenTap(int16_t x, int16_t y);
void drawDtmfDecoderScreen();
void handleDtmfDecoderScreenTap(int16_t x, int16_t y);
void drawMorseDecoderScreen();
void handleMorseDecoderScreenTap(int16_t x, int16_t y);
void saveWifiCredentialLIFO(const char* ssid, const char* pass);
void deleteSavedWifiCredential(uint8_t index);
void releaseBleRadioForWifi();
const char* lookupOuiVendor(const uint8_t bssid[6]);
void drawTopRightRescanIcon();
void scanWifiNetworks();
void startWifiConnectAttempt();
void updateWifiConnectState(uint32_t now);
void drawWifiConnectScreen();
void handleWifiConnectScreenTap(int16_t x, int16_t y);
void startWifiListConnectAttempt();
void updateWifiListConnectState(uint32_t now);
void drawWifiListScreen();
void handleWifiListScreenTap(int16_t x, int16_t y);
void startWifiAnalyzerScan();
void updateWifiAnalyzerScan(uint32_t now);
void drawWifiAnalyzerScreen();
void handleWifiAnalyzerScreenTap(int16_t x, int16_t y);
void refreshWifiInfoData();
void drawWifiInfoScreen();
void handleWifiInfoScreenTap(int16_t x, int16_t y);
void startWifiJamDetect();
void stopWifiJamDetect();
void updateWifiJamDetect(uint32_t now);
void drawWifiJamDetectScreen();
void handleWifiJamScreenTap(int16_t x, int16_t y);
void stopHostsScan();
void startHostsScan();
void updateHostsScan();
void drawHostsScanScreen();
void handleHostsScanScreenTap(int16_t x, int16_t y);
void computeRadix2Fft(float* re, float* im, uint16_t n);
void recordEsp32TempSample();
float convertTempFromC(float tempC, TempDisplayUnit unit);
void drawTempSensorScreen();
void handleTempSensorScreenTap(int16_t x, int16_t y);
void recordAccelSample(float ax, float ay, float az);
void drawAccelSensorScreen();
void handleAccelSensorScreenTap(int16_t x, int16_t y);
void updateSystemInfoRows();
void drawSystemInfoScreen();
void handleSystemInfoScreenTap(int16_t x, int16_t y);
void drawAboutFirmwareScreen();
void handleAboutFirmwareScreenTap(int16_t x, int16_t y);
void drawAlarmScreen();
void drawAlarmAlertModal();
bool updateAlarmMonitor(uint32_t now);
void handleAlarmScreenTap(int16_t x, int16_t y);
uint32_t getStopwatchElapsedMs();
void drawStopwatchScreen();
void handleStopwatchScreenTap(int16_t x, int16_t y);
uint32_t getTimerSetTotalMs();
uint32_t getTimerDisplayRemainingMs();
void drawTimerScreen();
void drawTimerAlertModal();
bool updateTimerMonitor(uint32_t now);
void handleTimerScreenTap(int16_t x, int16_t y);
void drawFlashlightScreen();
void handleFlashlightScreenTap(int16_t x, int16_t y);
void handleFlashlightSliderDrag(int16_t tx);
void updateSosSignal();
void drawSosScreen();
void handleSosScreenTap(int16_t x, int16_t y);
void updateMorsePlayback();
void drawMorseCodeScreen();
void handleMorseCodeScreenTap(int16_t x, int16_t y);
void updateTetrisGame();
void drawTetrisScreen();
void handleTetrisScreenTap(int16_t x, int16_t y);
void paintClearCanvas();
void paintDrawSegment(int16_t sx0, int16_t sy0, int16_t sx1, int16_t sy1);
void drawPaintScreen();
void handlePaintScreenTap(int16_t x, int16_t y);
void handlePaintScreenDrag(int16_t tx, int16_t ty);
void handleAccelSpectrometerScreenTap(int16_t x, int16_t y);
void stopBluetoothScan();
void requestBluetoothScan();
void runBluetoothScanNow();
void updateBluetoothScan();
void drawBluetoothScanScreen();
void handleBluetoothScanScreenTap(int16_t x, int16_t y);
void startSoundSpectrometer();
void updateSoundSpectrometer();
void drawSoundSpectrometerScreen();
void handleSoundSpectrometerScreenTap(int16_t x, int16_t y);
void startSoundGenerator();
void drawSoundGeneratorScreen();
void handleSoundGeneratorScreenTap(int16_t x, int16_t y);
void formatAsciiCharName(uint8_t code, char* outBuf, size_t bufSize);
void drawAsciiTableScreen();
void handleAsciiTableScreenTap(int16_t x, int16_t y);
void drawPeriodicTableScreen();
void handlePeriodicTableScreenTap(int16_t x, int16_t y);
void drawEAdditivesScreen();
void handleEAdditivesScreenTap(int16_t x, int16_t y);
void drawStandardModelScreen();
void handleStandardModelScreenTap(int16_t x, int16_t y);
void requestBleHidKeyboardStart();
void startBleHidKeyboard();
void sendBleHidKeyReport(uint8_t mods, uint8_t hidCode, const char* keyLabel);
void drawBluetoothKeyboardScreen();
void handleBtKeyboardScreenTap(int16_t x, int16_t y);
void drawBluetoothPresenterScreen();
void handleBtPresenterScreenTap(int16_t x, int16_t y);
void requestBleHidMouseStart();
void startBleHidMouse();
void updateBluetoothMouse();
void drawBluetoothMouseScreen();
void handleBtMouseScreenTap(int16_t x, int16_t y);
uint16_t colorRgb888To565(uint8_t r, uint8_t g, uint8_t b);
void drawColorTableScreen();
void handleColorTableScreenTap(int16_t x, int16_t y);
void drawResistorTableScreen();
void handleResistorTableScreenTap(int16_t x, int16_t y);
void drawVdivSpinBox(int16_t y, const char* topLabel, const char* valStr, uint16_t valColor, uint16_t bordColor);
void drawVoltageDividerScreen();
void handleVoltageDividerScreenTap(int16_t x, int16_t y);
void drawNoteChartScreen();
void handleNoteChartScreenTap(int16_t x, int16_t y);
void drawPcbTraceScreen();
void handlePcbTraceScreenTap(int16_t x, int16_t y);
void drawWifiSdrScreen();
void handleWifiSdrScreenTap(int16_t x, int16_t y);
void drawWifiCsiScreen();
void handleWifiCsiScreenTap(int16_t x, int16_t y);
void chessResetGame();
void updateChessGame();
void drawChessScreen();
void handleChessScreenTap(int16_t x, int16_t y);
void checkersResetGame();
void updateCheckersGame();
void drawCheckersScreen();
void handleCheckersScreenTap(int16_t x, int16_t y);
void pacmanResetGame();
void updatePacmanGame();
void drawPacmanScreen();
void handlePacmanScreenTap(int16_t x, int16_t y);
void arkanoidResetGame();
void updateArkanoidGame();
void drawArkanoidScreen();
void handleArkanoidScreenTap(int16_t x, int16_t y);
void flappyResetGame();
void updateFlappyBirdGame();
void drawFlappyBirdScreen();
void handleFlappyBirdScreenTap(int16_t x, int16_t y);
void invadersResetGame();
void updateSpaceInvadersGame();
void drawSpaceInvadersScreen();
void handleSpaceInvadersScreenTap(int16_t x, int16_t y);
void testWatchEnter();
void testWatchStopAll();
void updateTestWatch();
void drawTestWatchScreen();
void handleTestWatchScreenTap(int16_t x, int16_t y);
void handleTestWatchTouchDrag(int16_t x, int16_t y);
void handleTestWatchTouchRelease();

// Shared Flash Filesystem manager (used by Voice Recorder & Paint)
// Automatically discovers any usable DATA filesystem partition (spiffs, ffat,
// littlefs, storage, fs) so mounting succeeds across 16M FATFS, 8M SPIFFS,
// Huge APP, and custom ESP32-S3 partition schemes.
static bool flashFsMounted        = false;
static bool flashFsUseFfat        = false;
static char flashFsPartLabel[20]  = "";
static char flashFsErrorMsg[36]   = "";

static const esp_partition_t* flashFsFindBestDataPartition() {
  const esp_partition_t* best = NULL;
  esp_partition_iterator_t it = esp_partition_find(
    ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, NULL
  );
  while (it != NULL) {
    const esp_partition_t* p = esp_partition_get(it);
    if (p != NULL && p->size >= 65536UL) {
      bool isSystemData =
        (p->subtype == ESP_PARTITION_SUBTYPE_DATA_OTA) ||
        (p->subtype == ESP_PARTITION_SUBTYPE_DATA_PHY) ||
        (p->subtype == ESP_PARTITION_SUBTYPE_DATA_NVS) ||
        (p->subtype == ESP_PARTITION_SUBTYPE_DATA_COREDUMP) ||
        (p->subtype == ESP_PARTITION_SUBTYPE_DATA_NVS_KEYS) ||
        (p->subtype == ESP_PARTITION_SUBTYPE_DATA_EFUSE_EM);
      if (!isSystemData) {
        bool isFsSubtype =
          (p->subtype == ESP_PARTITION_SUBTYPE_DATA_SPIFFS) ||
          (p->subtype == ESP_PARTITION_SUBTYPE_DATA_FAT) ||
          ((uint8_t)p->subtype == 0x83U); // LittleFS subtype on ESP-IDF v5
        bool isFsLabel =
          (strcmp(p->label, "spiffs") == 0) ||
          (strcmp(p->label, "littlefs") == 0) ||
          (strcmp(p->label, "ffat") == 0) ||
          (strcmp(p->label, "storage") == 0) ||
          (strcmp(p->label, "fs") == 0) ||
          (strcmp(p->label, "userfs") == 0);
        if ((isFsSubtype || isFsLabel) && (best == NULL || p->size > best->size)) {
          best = p;
        }
      }
    }
    it = esp_partition_next(it);
  }
  if (it != NULL) esp_partition_iterator_release(it);
  return best;
}

bool flashFsEnsureMounted() {
  if (flashFsMounted) return true;
  flashFsErrorMsg[0] = '\0';

  const esp_partition_t* part = flashFsFindBestDataPartition();
  if (part == NULL) {
    snprintf(flashFsErrorMsg, sizeof(flashFsErrorMsg), "No FS part! Pick 16M FATFS");
    return false;
  }

  bool isFatPart = (part->subtype == ESP_PARTITION_SUBTYPE_DATA_FAT) ||
                   (strcmp(part->label, "ffat") == 0);

  // 1. Try non-destructive LittleFS mount first (works on spiffs, littlefs, and ffat)
  if (LittleFS.begin(false, "/littlefs", 5, part->label)) {
    flashFsMounted = true;
    flashFsUseFfat = false;
    strncpy(flashFsPartLabel, part->label, sizeof(flashFsPartLabel) - 1);
    flashFsPartLabel[sizeof(flashFsPartLabel) - 1] = '\0';
    return true;
  }

#if HAS_FFAT_FS
  // 2. If partition is already formatted as FATFS, mount non-destructively via FFat
  if (isFatPart && FFat.begin(false, "/ffat", 5, part->label)) {
    flashFsMounted = true;
    flashFsUseFfat = true;
    strncpy(flashFsPartLabel, part->label, sizeof(flashFsPartLabel) - 1);
    flashFsPartLabel[sizeof(flashFsPartLabel) - 1] = '\0';
    return true;
  }
#endif

  // 3. Unformatted/blank partition: format as LittleFS (fast superblock format, wear-leveled)
  if (LittleFS.begin(true, "/littlefs", 5, part->label)) {
    flashFsMounted = true;
    flashFsUseFfat = false;
    strncpy(flashFsPartLabel, part->label, sizeof(flashFsPartLabel) - 1);
    flashFsPartLabel[sizeof(flashFsPartLabel) - 1] = '\0';
    return true;
  }

#if HAS_FFAT_FS
  // 4. Fallback: format and mount via FFat if LittleFS declines a FAT-subtype partition
  if (isFatPart && FFat.begin(true, "/ffat", 5, part->label)) {
    flashFsMounted = true;
    flashFsUseFfat = true;
    strncpy(flashFsPartLabel, part->label, sizeof(flashFsPartLabel) - 1);
    flashFsPartLabel[sizeof(flashFsPartLabel) - 1] = '\0';
    return true;
  }
#endif

  snprintf(flashFsErrorMsg, sizeof(flashFsErrorMsg), "FS mount err (%s)", part->label);
  return false;
}

fs::FS& flashFs() {
#if HAS_FFAT_FS
  if (flashFsUseFfat) return FFat;
#endif
  return LittleFS;
}

size_t flashFsTotalBytes() {
  if (!flashFsMounted) return 0U;
#if HAS_FFAT_FS
  if (flashFsUseFfat) return FFat.totalBytes();
#endif
  return LittleFS.totalBytes();
}

size_t flashFsUsedBytes() {
  if (!flashFsMounted) return 0U;
#if HAS_FFAT_FS
  if (flashFsUseFfat) return FFat.usedBytes();
#endif
  return LittleFS.usedBytes();
}

// Extracted modules (62 headers: boot splash + all 61 app modules: Clock, Calc, Calendar, GPS, IR,
// Step counter, Wi-Fi AP, NASA EPIC, Settings, Weather, GPS SDR, Lora SDR, Inclinometer,
// Earth/Sat, Sun activity, DTMF table, DTMF decoder, Morze decoder, Wi-Fi connect, Wi-Fi list,
// Wi-Fi analyzer, Wi-Fi info, Wi-Fi jam, Hosts scan, Temp. sensor, Accel. sensor, System info,
// About firmware, Alarm, Stopwatch, Timer, Flashlight, SOS signal, Morse code, Test watch, Paint,
// Accel. spectrometer, Bluetooth scan, Sound spectrometer, Sound generator, ASCII table,
// Periodic table, Food e-additives, Standard Model, Bluetooth keyboard, Bluetooth presenter,
// Bluetooth mouse, Color table, Resistor table, Voltage divider, Note chart, PCB trace width,
// Wi-Fi SDR, Wi-Fi CSI, Chess, Checkers, Pac-Man, Arkanoid, Flappy Bird, Space Invaders, Tetris)
#include "boot_splash_manul.h"
#include "app_clock.h"
#include "app_calc.h"
#include "app_calendar.h"
#include "app_gps.h"
#include "app_ir.h"
#include "app_step_counter.h"
#include "app_wifi_ap.h"
#include "app_nasa_epic.h"
#include "app_openstreetmap.h"
#include "app_tv_out.h"
#include "app_settings.h"
#include "app_weather.h"
#include "app_gps_sdr.h"
#include "app_lora_sdr.h"
#include "app_inclinometer.h"
#include "app_earth_sat.h"
#include "app_sun_activity.h"
#include "app_dtmf_table.h"
#include "app_dtmf_decoder.h"
#include "app_morse_decoder.h"
#include "app_wifi_connect.h"
#include "app_wifi_list.h"
#include "app_wifi_analyzer.h"
#include "app_wifi_info.h"
#include "app_wifi_jam.h"
#include "app_hosts_scan.h"
#include "app_temp_sensor.h"
#include "app_accel_sensor.h"
#include "app_system_info.h"
#include "app_about_firmware.h"
#include "app_alarm.h"
#include "app_stopwatch.h"
#include "app_timer.h"
#include "app_flashlight.h"
#include "app_sos_signal.h"
#include "app_morse_code.h"
#include "app_tetris.h"
#include "app_paint.h"
#include "app_accel_spectrometer.h"
#include "app_bt_scan.h"
#include "app_sound_spectrometer.h"
#include "app_sound_generator.h"
#include "app_ascii_table.h"
#include "app_periodic_table.h"
#include "app_food_additives.h"
#include "app_standard_model.h"
#include "app_bt_keyboard.h"
#include "app_bt_presenter.h"
#include "app_bt_mouse.h"
#include "app_color_table.h"
#include "app_resistor_table.h"
#include "app_voltage_divider.h"
#include "app_note_chart.h"
#include "app_pcb_trace.h"
#include "app_wifi_sdr.h"
#include "app_wifi_csi.h"
#include "app_chess.h"
#include "app_checkers.h"
#include "app_pacman.h"
#include "app_arkanoid.h"
#include "app_flappy_bird.h"
#include "app_space_invaders.h"
#include "app_test_watch.h"
#include "app_wastelad.h"
#include "app_atomic_command.h"
#include "app_zeta_invaders.h"
#include "app_grognak.h"
#include "app_automatron.h"
#include "app_nuka_tapper.h"
#include "app_voice_recorder.h"

// Earth/Sat functions extracted to app_earth_sat.h
// Step counter functions extracted to app_step_counter.h
// Inclinometer functions extracted to app_inclinometer.h

// Load saved Wi-Fi networks (up to 64) from non-volatile Flash (Preferences)
void loadSavedWifiCredentials() {
  savedWifiCount = 0;
  if (!wifiPrefs.begin("wifi_creds", true)) return;
  uint8_t cnt = wifiPrefs.getUChar("count", 0);
  if (cnt > WIFI_SAVED_MAX) cnt = WIFI_SAVED_MAX;

  for (uint8_t i = 0; i < cnt; i++) {
    char keyS[8], keyP[8];
    snprintf(keyS, sizeof(keyS), "s%u", i);
    snprintf(keyP, sizeof(keyP), "p%u", i);
    String s = wifiPrefs.getString(keyS, "");
    String p = wifiPrefs.getString(keyP, "");
    if (s.length() > 0) {
      strncpy(savedWifiList[savedWifiCount].ssid, s.c_str(), 32);
      savedWifiList[savedWifiCount].ssid[32] = '\0';
      strncpy(savedWifiList[savedWifiCount].pass, p.c_str(), 64);
      savedWifiList[savedWifiCount].pass[64] = '\0';
      savedWifiCount++;
    }
  }
  wifiPrefs.end();
}

// Save SSID/password pair to Flash in LIFO order (up to 64 most recent networks)
void saveWifiCredentialLIFO(const char* ssid, const char* pass) {
  if (ssid == NULL || ssid[0] == '\0') return;

  // Remove duplicate if network was already saved
  int8_t existingIdx = -1;
  for (uint8_t i = 0; i < savedWifiCount; i++) {
    if (strcmp(savedWifiList[i].ssid, ssid) == 0) {
      existingIdx = (int8_t)i;
      break;
    }
  }
  if (existingIdx >= 0) {
    for (uint8_t i = (uint8_t)existingIdx; i + 1 < savedWifiCount; i++) {
      savedWifiList[i] = savedWifiList[i + 1];
    }
    savedWifiCount--;
  }

  // Shift down in LIFO order: newest entry is always inserted at index 0
  uint8_t shiftEnd = (savedWifiCount < WIFI_SAVED_MAX) ? savedWifiCount : (WIFI_SAVED_MAX - 1);
  for (int8_t i = (int8_t)shiftEnd; i > 0; i--) {
    savedWifiList[i] = savedWifiList[i - 1];
  }
  strncpy(savedWifiList[0].ssid, ssid, 32);
  savedWifiList[0].ssid[32] = '\0';
  strncpy(savedWifiList[0].pass, (pass != NULL) ? pass : "", 64);
  savedWifiList[0].pass[64] = '\0';

  if (savedWifiCount < WIFI_SAVED_MAX) {
    savedWifiCount++;
  }

  // Write updated list to Flash via ESP32 Preferences
  if (!wifiPrefs.begin("wifi_creds", false)) return;
  wifiPrefs.putUChar("count", savedWifiCount);
  for (uint8_t i = 0; i < savedWifiCount; i++) {
    char keyS[8], keyP[8];
    snprintf(keyS, sizeof(keyS), "s%u", i);
    snprintf(keyP, sizeof(keyP), "p%u", i);
    wifiPrefs.putString(keyS, savedWifiList[i].ssid);
    wifiPrefs.putString(keyP, savedWifiList[i].pass);
  }
  wifiPrefs.end();
}

// Delete a saved Wi-Fi network by index from RAM list and Flash
void deleteSavedWifiCredential(uint8_t index) {
  if (index >= savedWifiCount) return;

  for (uint8_t i = index; i + 1 < savedWifiCount; i++) {
    savedWifiList[i] = savedWifiList[i + 1];
  }
  savedWifiCount--;

  if (wifiPrefs.begin("wifi_creds", false)) {
    wifiPrefs.putUChar("count", savedWifiCount);
    for (uint8_t i = 0; i < savedWifiCount; i++) {
      char keyS[8], keyP[8];
      snprintf(keyS, sizeof(keyS), "s%u", i);
      snprintf(keyP, sizeof(keyP), "p%u", i);
      wifiPrefs.putString(keyS, savedWifiList[i].ssid);
      wifiPrefs.putString(keyP, savedWifiList[i].pass);
    }
    char staleS[8], staleP[8];
    snprintf(staleS, sizeof(staleS), "s%u", savedWifiCount);
    snprintf(staleP, sizeof(staleP), "p%u", savedWifiCount);
    wifiPrefs.remove(staleS);
    wifiPrefs.remove(staleP);
    wifiPrefs.end();
  }

  if (wifiListScrollOffset > 0 && (uint16_t)wifiListScrollOffset + WIFI_VISIBLE_ROWS > savedWifiCount) {
    wifiListScrollOffset = (savedWifiCount > WIFI_VISIBLE_ROWS)
                             ? (uint8_t)(savedWifiCount - WIFI_VISIBLE_ROWS)
                             : 0;
  }
}

// Brightness helpers, LoRa/CPU frequency helpers, loadWatchSettings(), and saveWatchSettings() extracted to app_settings.h

// saveStepCountToFlash() extracted to app_step_counter.h

// Release BLE controller cleanly before Wi-Fi scans/connections so 2.4 GHz radio is free
void releaseBleRadioForWifi() {
  if (!bleHidKbActive && !bleHidMouseActive) {
    if (BLEDevice::getInitialized()) {
      BLEScan* pScan = BLEDevice::getScan();
      if (pScan != NULL) {
        pScan->stop();
        pScan->clearResults();
      }
      BLEDevice::stopAdvertising();
      BLEDevice::deinit(false);
      delay(50);
    }
    bleStackInitialized = false;
  }
  btWifiPausedForBle = false;
  if (btWifiSleepForBle) {
    btWifiSleepForBle = false;
  }
  WiFi.setSleep(false);
}

// Wi-Fi connect, Wi-Fi list, Wi-Fi analyzer, and Wi-Fi jam functions extracted to
// app_wifi_connect.h, app_wifi_list.h, app_wifi_analyzer.h, and app_wifi_jam.h

// Apply global Wi-Fi enabled/disabled power state immediately
void applyWifiPowerState() {
  if (!settingWifiEnabled) {
    if (wifiJamActive) {
      stopWifiJamDetect();
    }
    if (wifiSdrActive) {
      stopWifiSdr();
    }
    if (wifiCsiActive) {
      stopWifiCsi();
    }
    if (hostsScanRunning) {
      stopHostsScan();
    }
    wifiAnalyzerScanning = false;
    wifiBgScanning = false;
    WiFi.scanDelete();
    WiFi.disconnect(true, false);
    esp_wifi_stop();
    WiFi.mode(WIFI_OFF);
    wifiInfoConnected = false;
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    if (settingWifiAutoConnect) {
      lastWifiAutoCheckMs = 0;
    }
  }
}

// Identify AP vendor from OUI (first 3 bytes of BSSID)
const char* lookupOuiVendor(const uint8_t bssid[6]) {
  for (uint16_t i = 0; i < WIFI_OUI_COUNT; i++) {
    if (WIFI_OUI_TABLE[i].b0 == bssid[0] &&
        WIFI_OUI_TABLE[i].b1 == bssid[1] &&
        WIFI_OUI_TABLE[i].b2 == bssid[2]) {
      return WIFI_OUI_TABLE[i].vendor;
    }
  }
  if (bssid[0] & 0x02) {
    return "Local / Random MAC";
  }
  return "Unknown";
}

// Wi-Fi info helper functions extracted to app_wifi_info.h

void renderCurrentScreen();

// Background Wi-Fi connection monitoring and 1-minute auto-connect to saved networks
void updateWifiAutoAndConnect() {
  if (!settingWifiEnabled) {
    if (wifiBgScanning) {
      WiFi.scanDelete();
      wifiBgScanning = false;
    }
    wifiAnalyzerScanning = false;
    return;
  }
  uint32_t now = millis();

  // 1. Monitor active connection attempt from Wi-Fi connect screen (app_wifi_connect.h)
  if (currentScreen == SCREEN_WIFI_CONNECT && wifiView == WIFI_VIEW_CONNECTING) {
    updateWifiConnectState(now);
    return;
  }

  // 1b. Monitor active connection attempt from Wi-Fi list screen (app_wifi_list.h)
  if (currentScreen == SCREEN_WIFI_LIST && wifiListView == WIFILIST_VIEW_CONNECTING) {
    updateWifiListConnectState(now);
    return;
  }

  // 1c. Asynchronous scan and occupancy calculation across 11 Wi-Fi channels (app_wifi_analyzer.h)
  if (currentScreen == SCREEN_WIFI_ANALYZER) {
    updateWifiAnalyzerScan(now);
    return;
  }

  // 1d. Channel hopping 1..11 and Deauth/Disassoc frames/s for Wi-Fi jam detect (app_wifi_jam.h)
  if (currentScreen == SCREEN_WIFI_JAM && wifiJamActive) {
    updateWifiJamDetect(now);
    return;
  }

  // 2. Complete background asynchronous scan and auto-connect in LIFO order
  if (wifiBgScanning) {
    if (!settingWifiAutoConnect) {
      WiFi.scanDelete();
      wifiBgScanning = false;
      return;
    }
    int16_t n = WiFi.scanComplete();
    if (n >= 0) {
      wifiBgScanning = false;
      if (WiFi.status() != WL_CONNECTED && settingWifiAutoConnect) {
        bool started = false;
        for (uint8_t s = 0; s < savedWifiCount && !started; s++) {
          for (int16_t i = 0; i < n; i++) {
            if (strcmp(savedWifiList[s].ssid, WiFi.SSID(i).c_str()) == 0) {
              if (savedWifiList[s].pass[0] != '\0') {
                WiFi.begin(savedWifiList[s].ssid, savedWifiList[s].pass);
              } else {
                WiFi.begin(savedWifiList[s].ssid);
              }
              started = true;
              break;
            }
          }
        }
      }
      WiFi.scanDelete();
    } else if (n == WIFI_SCAN_FAILED) {
      wifiBgScanning = false;
    }
    return;
  }

  // 3. Periodic 60-second check: if auto-connect enabled, Wi-Fi disconnected, and saved networks exist -> scan
  if (settingWifiAutoConnect && WiFi.status() != WL_CONNECTED && savedWifiCount > 0 &&
      !btScanPending && !btScanRunning &&
      currentScreen != SCREEN_WIFI_CONNECT &&
      currentScreen != SCREEN_WIFI_ANALYZER &&
      currentScreen != SCREEN_WIFI_JAM &&
      currentScreen != SCREEN_WIFI_SDR &&
      currentScreen != SCREEN_WIFI_CSI &&
      currentScreen != SCREEN_WIFI_AP &&
      !wifiApActive &&
      currentScreen != SCREEN_SOUND_SPEC &&
      currentScreen != SCREEN_ACCEL_SPEC &&
      currentScreen != SCREEN_SOUND_GEN &&
      currentScreen != SCREEN_HOSTS_SCAN &&
      currentScreen != SCREEN_BT_SCAN &&
      currentScreen != SCREEN_BT_KEYBOARD &&
      currentScreen != SCREEN_BT_MOUSE &&
      currentScreen != SCREEN_BT_PRESENTER &&
      currentScreen != SCREEN_SUN_ACTIVITY &&
      currentScreen != SCREEN_WEATHER &&
      currentScreen != SCREEN_NASA_EPIC &&
      currentScreen != SCREEN_OPENSTREETMAP &&
      (now - lastWifiAutoCheckMs >= WIFI_AUTO_CHECK_MS)) {
    lastWifiAutoCheckMs = now;
    WiFi.mode(WIFI_STA);
    WiFi.scanNetworks(true, false);
    wifiBgScanning = true;
  }
}

// drawTopRightKbPageIcon(), drawWifiLockIcon(), drawWifiConnectScreen() extracted to app_wifi_connect.h
// drawWifiListScreen() extracted to app_wifi_list.h

// drawSettingsScreen() extracted to app_settings.h

// formatAsciiCharName() extracted to app_ascii_table.h

// Select localized string for the active interface language (EN / RU / ZH / AR)
const char* selectUiStr(const char* en, const char* ru, const char* zh, const char* ar) {
  if (settingUiLang == UI_LANG_RU) return ru;
  if (settingUiLang == UI_LANG_ZH) return zh;
  if (settingUiLang == UI_LANG_AR) return ar;
  return en;
}

// Binary search for a 16px UTF-8 bitmap glyph (Simplified Chinese & shaped Arabic) in PROGMEM
bool findUiUtf8Glyph(uint16_t cp, UiUtf8Glyph16* outGlyph) {
  int16_t lo = 0;
  int16_t hi = (int16_t)UI_UTF8_GLYPH_COUNT - 1;
  while (lo <= hi) {
    int16_t mid = (int16_t)((lo + hi) >> 1);
    uint16_t midCp = pgm_read_word(&UI_UTF8_GLYPHS_16[mid].cp);
    if (midCp == cp) {
      if (outGlyph) {
        memcpy_P(outGlyph, &UI_UTF8_GLYPHS_16[mid], sizeof(UiUtf8Glyph16));
      }
      return true;
    }
    if (midCp < cp) lo = (int16_t)(mid + 1);
    else hi = (int16_t)(mid - 1);
  }
  return false;
}

// Draw CP1251 bitmap glyph (0x80..0xFF) from 5x7 matrix
void drawCp1251Glyph5x7(uint8_t code, int16_t x, int16_t y, uint16_t color, uint8_t scale) {
  if (code < 128) return;
  const uint8_t* cols = CP1251_GLYPHS_5X7[code - 128];
  for (uint8_t c = 0; c < 5; c++) {
    uint8_t bits = cols[c];
    for (uint8_t r = 0; r < 7; r++) {
      if (bits & (1U << r)) {
        canvas.fillRect((int16_t)(x + c * scale), (int16_t)(y + r * scale), scale, scale, color);
      }
    }
  }
}

// Draw 5x8 Latin-Extended diacritic glyph (FR/DE/IT/ES/PL)
bool drawLatinExtGlyph5x8(uint16_t cp, int16_t x, int16_t y, uint16_t color, uint8_t scale) {
  int16_t lo = 0;
  int16_t hi = (int16_t)UI_LATIN_EXT_COUNT - 1;
  while (lo <= hi) {
    int16_t mid = (int16_t)((lo + hi) >> 1);
    uint16_t midCp = pgm_read_word(&UI_LATIN_EXT_5X8[mid].cp);
    if (midCp == cp) {
      for (uint8_t c = 0; c < 5; c++) {
        uint8_t bits = pgm_read_byte(&UI_LATIN_EXT_5X8[mid].cols[c]);
        for (uint8_t r = 0; r < 8; r++) {
          if (bits & (1U << r)) {
            canvas.fillRect((int16_t)(x + c * scale), (int16_t)(y + (int16_t)(r - 1) * scale), scale, scale, color);
          }
        }
      }
      return true;
    }
    if (midCp < cp) lo = (int16_t)(mid + 1);
    else hi = (int16_t)(mid - 1);
  }
  return false;
}

// Draw mixed ASCII + CP1251 (Russian) + Latin-Ext (FR/DE/IT/ES/PL) + UTF-8 16px (ZH/AR/FA/HE) string
// (align: 0=left,1=center,2=right; valign: 0=top,1=middle,2=bottom)
void drawUiText(const char* text, int16_t x, int16_t y, uint16_t fg, uint16_t bg,
                uint8_t scale, uint8_t align, uint8_t valign) {
  if (!text || text[0] == '\0') return;
  if (scale == 0) scale = 1;
  size_t len = strlen(text);
  int16_t charW = (int16_t)(6 * scale);
  int16_t totalW = 0;
  bool hasUtf816 = false;
  bool allowUtf8 = (settingUiLang != UI_LANG_RU);
  UiUtf8Glyph16 glyph;

  for (size_t i = 0; i < len; ) {
    uint8_t b0 = (uint8_t)text[i];
    if (allowUtf8 && i + 2 < len && (b0 & 0xF0U) == 0xE0U &&
        (((uint8_t)text[i + 1]) & 0xC0U) == 0x80U &&
        (((uint8_t)text[i + 2]) & 0xC0U) == 0x80U) {
      uint16_t cp = (uint16_t)(((uint16_t)(b0 & 0x0FU) << 12) |
                               ((uint16_t)(((uint8_t)text[i + 1]) & 0x3FU) << 6) |
                               ((uint16_t)(((uint8_t)text[i + 2]) & 0x3FU)));
      if (findUiUtf8Glyph(cp, &glyph)) {
        totalW = (int16_t)(totalW + glyph.width);
        hasUtf816 = true;
        i += 3;
        continue;
      }
    } else if (allowUtf8 && i + 1 < len && (b0 & 0xE0U) == 0xC0U &&
               (((uint8_t)text[i + 1]) & 0xC0U) == 0x80U) {
      uint16_t cp = (uint16_t)(((uint16_t)(b0 & 0x1FU) << 6) |
                               ((uint16_t)(((uint8_t)text[i + 1]) & 0x3FU)));
      if (findUiUtf8Glyph(cp, &glyph)) {
        totalW = (int16_t)(totalW + glyph.width);
        hasUtf816 = true;
        i += 2;
        continue;
      }
      totalW = (int16_t)(totalW + charW);
      i += 2;
      continue;
    }
    totalW = (int16_t)(totalW + charW);
    i += 1;
  }

  int16_t lineH = hasUtf816 ? 16 : (int16_t)(7 * scale);
  int16_t startX = x;
  if (align == 1) startX = (int16_t)(x - totalW / 2);
  else if (align == 2) startX = (int16_t)(x - totalW);
  int16_t startY = y;
  if (valign == 1) startY = (int16_t)(y - lineH / 2);
  else if (valign == 2) startY = (int16_t)(y - lineH);
  int16_t asciiY = hasUtf816 ? (int16_t)(startY + (lineH - (int16_t)(7 * scale)) / 2) : startY;

  canvas.setFont(&fonts::Font0);
  canvas.setTextSize(scale);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(fg, bg);
  int16_t curX = startX;
  for (size_t i = 0; i < len; ) {
    uint8_t b0 = (uint8_t)text[i];
    if (allowUtf8 && i + 2 < len && (b0 & 0xF0U) == 0xE0U &&
        (((uint8_t)text[i + 1]) & 0xC0U) == 0x80U &&
        (((uint8_t)text[i + 2]) & 0xC0U) == 0x80U) {
      uint16_t cp = (uint16_t)(((uint16_t)(b0 & 0x0FU) << 12) |
                               ((uint16_t)(((uint8_t)text[i + 1]) & 0x3FU) << 6) |
                               ((uint16_t)(((uint8_t)text[i + 2]) & 0x3FU)));
      if (findUiUtf8Glyph(cp, &glyph)) {
        for (uint8_t r = 0; r < 16; r++) {
          uint16_t bits = glyph.rows[r];
          if (!bits) continue;
          for (uint8_t c = 0; c < glyph.width; c++) {
            if (bits & (uint16_t)(0x8000U >> c)) {
              canvas.drawPixel((int16_t)(curX + c), (int16_t)(startY + r), fg);
            }
          }
        }
        curX = (int16_t)(curX + glyph.width);
        i += 3;
        continue;
      }
    } else if (allowUtf8 && i + 1 < len && (b0 & 0xE0U) == 0xC0U &&
               (((uint8_t)text[i + 1]) & 0xC0U) == 0x80U) {
      uint16_t cp = (uint16_t)(((uint16_t)(b0 & 0x1FU) << 6) |
                               ((uint16_t)(((uint8_t)text[i + 1]) & 0x3FU)));
      if (findUiUtf8Glyph(cp, &glyph)) {
        for (uint8_t r = 0; r < 16; r++) {
          uint16_t bits = glyph.rows[r];
          if (!bits) continue;
          for (uint8_t c = 0; c < glyph.width; c++) {
            if (bits & (uint16_t)(0x8000U >> c)) {
              canvas.drawPixel((int16_t)(curX + c), (int16_t)(startY + r), fg);
            }
          }
        }
        curX = (int16_t)(curX + glyph.width);
        i += 2;
        continue;
      }
      if (!drawLatinExtGlyph5x8(cp, curX, asciiY, fg, scale)) {
        canvas.drawString("?", curX, asciiY);
      }
      curX = (int16_t)(curX + charW);
      i += 2;
      continue;
    }
    if (b0 >= 128) {
      drawCp1251Glyph5x7(b0, curX, asciiY, fg, scale);
    } else if (b0 >= 32) {
      char one[2] = {(char)b0, '\0'};
      canvas.drawString(one, curX, asciiY);
    }
    curX = (int16_t)(curX + charW);
    i += 1;
  }
  canvas.setTextSize(1);
}

// Pure-integer 5-stop piecewise linear luminance ramp for thematic UI color styles (10..15)
static void evalFiveStopThemeLut(uint16_t y, const uint8_t stops[5][3], uint16_t &r8, uint16_t &g8, uint16_t &b8) {
  static const uint16_t yStops[5] = { 0, 52, 132, 206, 255 };
  uint8_t seg = 3;
  for (uint8_t i = 0; i < 4; i++) {
    if (y <= yStops[i + 1]) {
      seg = i;
      break;
    }
  }
  int32_t span = (int32_t)(yStops[seg + 1] - yStops[seg]);
  int32_t dy   = (int32_t)(y - yStops[seg]);
  int32_t rr   = (int32_t)stops[seg][0] + (((int32_t)stops[seg + 1][0] - (int32_t)stops[seg][0]) * dy) / span;
  int32_t gg   = (int32_t)stops[seg][1] + (((int32_t)stops[seg + 1][1] - (int32_t)stops[seg][1]) * dy) / span;
  int32_t bb   = (int32_t)stops[seg][2] + (((int32_t)stops[seg + 1][2] - (int32_t)stops[seg][2]) * dy) / span;
  r8 = (uint16_t)((rr < 0) ? 0 : (rr > 255 ? 255 : rr));
  g8 = (uint16_t)((gg < 0) ? 0 : (gg > 255 ? 255 : gg));
  b8 = (uint16_t)((bb < 0) ? 0 : (bb > 255 ? 255 : bb));
}

// Precompute 256-entry RGB565 LUT for monochrome, inverted & thematic interface styles (1..15)
void buildUiStyleLut(uint8_t style) {
  static const uint8_t RAMP_MATRIX[5][3] = {
    { 2, 8, 3 }, { 4, 30, 10 }, { 0, 168, 45 }, { 34, 255, 91 }, { 217, 255, 226 }
  };
  static const uint8_t RAMP_METRO[5][3] = {
    { 13, 10, 8 }, { 38, 24, 14 }, { 184, 74, 20 }, { 255, 140, 36 }, { 255, 232, 182 }
  };
  static const uint8_t RAMP_GTA_MIAMI[5][3] = {
    { 18, 6, 36 }, { 62, 16, 98 }, { 224, 40, 154 }, { 36, 229, 255 }, { 255, 244, 250 }
  };
  static const uint8_t RAMP_FALLOUT[5][3] = {
    { 4, 16, 6 }, { 14, 52, 21 }, { 42, 199, 89 }, { 140, 240, 98 }, { 247, 242, 155 }
  };
  static const uint8_t RAMP_UMBRELLA[5][3] = {
    { 10, 11, 14 }, { 34, 38, 46 }, { 188, 17, 34 }, { 244, 63, 94 }, { 255, 255, 255 }
  };
  static const uint8_t RAMP_NEW_YEAR[5][3] = {
    { 6, 19, 40 }, { 15, 62, 54 }, { 200, 40, 50 }, { 255, 209, 102 }, { 245, 250, 255 }
  };

  for (uint16_t y = 0; y < 256; y++) {
    uint16_t yLift = (uint16_t)(y + ((y * (255U - y)) >> 9));
    if (yLift > 255U) yLift = 255U;
    uint16_t hiTint = (y > 200U) ? (uint16_t)(((y - 200U) * 90U) / 55U) : 0U;
    uint16_t r8 = yLift, g8 = yLift, b8 = yLift;
    if (style == UI_STYLE_RED) {
      r8 = yLift; g8 = hiTint; b8 = hiTint;
    } else if (style == UI_STYLE_GREEN) {
      r8 = hiTint; g8 = yLift; b8 = hiTint;
    } else if (style == UI_STYLE_BLUE) {
      uint16_t gBlue = (uint16_t)((yLift * 45U) / 255U + ((y > 200U) ? (((y - 200U) * 75U) / 55U) : 0U));
      if (gBlue > 255U) gBlue = 255U;
      r8 = hiTint; g8 = gBlue; b8 = yLift;
    } else if (style == UI_STYLE_YELLOW) {
      uint16_t gYel = (uint16_t)((yLift * 230U) / 255U + (hiTint >> 2));
      if (gYel > 255U) gYel = 255U;
      r8 = yLift; g8 = gYel; b8 = hiTint;
    } else if (style == UI_STYLE_PINK) {
      uint16_t gPink = (uint16_t)((yLift * 82U) / 255U + hiTint);
      uint16_t bPink = (uint16_t)((yLift * 188U) / 255U + (hiTint >> 1));
      if (gPink > 255U) gPink = 255U;
      if (bPink > 255U) bPink = 255U;
      r8 = yLift; g8 = gPink; b8 = bPink;
    } else if (style == UI_STYLE_CYAN) {
      uint16_t rCyan = (uint16_t)((yLift * 40U) / 255U + hiTint);
      uint16_t gCyan = (uint16_t)((yLift * 212U) / 255U + (hiTint >> 1));
      if (rCyan > 255U) rCyan = 255U;
      if (gCyan > 255U) gCyan = 255U;
      r8 = rCyan; g8 = gCyan; b8 = yLift;
    } else if (style == UI_STYLE_ORANGE) {
      uint16_t gOrg = (uint16_t)((yLift * 132U) / 255U + (hiTint >> 1));
      if (gOrg > 255U) gOrg = 255U;
      r8 = yLift; g8 = gOrg; b8 = (uint16_t)(hiTint >> 1);
    } else if (style == UI_STYLE_WHITE_INV) {
      uint16_t inv = (y <= 12U) ? 255U : (uint16_t)(255U - yLift);
      r8 = inv; g8 = inv; b8 = inv;
    } else if (style == UI_STYLE_MATRIX) {
      evalFiveStopThemeLut(y, RAMP_MATRIX, r8, g8, b8);
    } else if (style == UI_STYLE_METRO) {
      evalFiveStopThemeLut(y, RAMP_METRO, r8, g8, b8);
    } else if (style == UI_STYLE_GTA_MIAMI) {
      evalFiveStopThemeLut(y, RAMP_GTA_MIAMI, r8, g8, b8);
    } else if (style == UI_STYLE_FALLOUT) {
      evalFiveStopThemeLut(y, RAMP_FALLOUT, r8, g8, b8);
    } else if (style == UI_STYLE_UMBRELLA) {
      evalFiveStopThemeLut(y, RAMP_UMBRELLA, r8, g8, b8);
    } else if (style == UI_STYLE_NEW_YEAR) {
      evalFiveStopThemeLut(y, RAMP_NEW_YEAR, r8, g8, b8);
    }
    uint16_t rgb565 = (uint16_t)(((r8 & 0xF8U) << 8) | ((g8 & 0xFCU) << 3) | (b8 >> 3));
    uiStyleLutHi[y] = (uint8_t)(rgb565 >> 8);
    uiStyleLutLo[y] = (uint8_t)(rgb565 & 0xFFU);
  }
}

// Post-process 240x240 RGB565 framebuffer into shades of the selected monochrome/inverted style
void applyUiStyleFilterToCanvas() {
  if (settingUiStyle == UI_STYLE_COLOR || settingUiStyle >= UI_STYLE_COUNT) return;
  uint8_t* buf = (uint8_t*)canvas.getBuffer();
  if (!buf) return;
  const uint32_t totalBytes = 240UL * 240UL * 2UL;
  for (uint32_t i = 0; i < totalBytes; i += 2) {
    uint16_t rgb565 = ((uint16_t)buf[i] << 8) | (uint16_t)buf[i + 1];
    uint8_t r5 = (uint8_t)((rgb565 >> 11) & 0x1F);
    uint8_t g6 = (uint8_t)((rgb565 >> 5) & 0x3F);
    uint8_t b5 = (uint8_t)(rgb565 & 0x1F);
    uint8_t r8 = (uint8_t)((r5 << 3) | (r5 >> 2));
    uint8_t g8 = (uint8_t)((g6 << 2) | (g6 >> 4));
    uint8_t b8 = (uint8_t)((b5 << 3) | (b5 >> 2));
    uint8_t lum = (uint8_t)((77U * r8 + 150U * g8 + 29U * b8) >> 8);
    buf[i]     = uiStyleLutHi[lum];
    buf[i + 1] = uiStyleLutLo[lum];
  }
}

// ASCII table functions extracted to app_ascii_table.h
// Temp. sensor functions extracted to app_temp_sensor.h
// Periodic table functions extracted to app_periodic_table.h
// Food e-additives functions extracted to app_food_additives.h

// drawWifiAnalyzerScreen() extracted to app_wifi_analyzer.h

// drawAboutFirmwareScreen() extracted to app_about_firmware.h
// drawWifiJamDetectScreen() extracted to app_wifi_jam.h
// drawAccelSensorScreen() extracted to app_accel_sensor.h

// drawWifiInfoScreen() extracted to app_wifi_info.h

// Fast iterative FFT (Radix-2 Cooley-Tukey, zero heap allocation)
void computeRadix2Fft(float* re, float* im, uint16_t n) {
  uint16_t j = 0;
  for (uint16_t i = 0; i < n; i++) {
    if (i < j) {
      float tr = re[i]; re[i] = re[j]; re[j] = tr;
      float ti = im[i]; im[i] = im[j]; im[j] = ti;
    }
    uint16_t m = (uint16_t)(n >> 1);
    while (m >= 1 && j >= m) {
      j = (uint16_t)(j - m);
      m = (uint16_t)(m >> 1);
    }
    j = (uint16_t)(j + m);
  }

  for (uint16_t len = 2; len <= n; len = (uint16_t)(len << 1)) {
    float ang = -6.283185307f / (float)len;
    float wLenRe = cosf(ang);
    float wLenIm = sinf(ang);
    uint16_t half = (uint16_t)(len >> 1);
    for (uint16_t i = 0; i < n; i = (uint16_t)(i + len)) {
      float wRe = 1.0f;
      float wIm = 0.0f;
      for (uint16_t k = 0; k < half; k++) {
        uint16_t uIdx = (uint16_t)(i + k);
        uint16_t vIdx = (uint16_t)(uIdx + half);
        float tRe = re[vIdx] * wRe - im[vIdx] * wIm;
        float tIm = re[vIdx] * wIm + im[vIdx] * wRe;
        re[vIdx] = re[uIdx] - tRe;
        im[vIdx] = im[uIdx] - tIm;
        re[uIdx] += tRe;
        im[uIdx] += tIm;
        float nextWRe = wRe * wLenRe - wIm * wLenIm;
        wIm = wRe * wLenIm + wIm * wLenRe;
        wRe = nextWRe;
      }
    }
  }
}

// Sound spectrometer functions extracted to app_sound_spectrometer.h
// Sound generator synthesis functions extracted to app_sound_generator.h

// FreeRTOS task synthesizing alarm/timer ringtone (Beep or Bell) via MAX98357A I2S
void alertAudioTask(void* arg) {
  (void)arg;
  int16_t stereoBuf[SND_GEN_CHUNK_SAMPLES * 2];
  uint32_t sampleIdx = 0;

  while (!alertAudioStopReq) {
    AlertRingtone tone = activeAlertRingtone;
    for (uint16_t i = 0; i < SND_GEN_CHUNK_SAMPLES; i++) {
      float tSec = (float)sampleIdx / (float)SND_GEN_SAMPLE_RATE;
      float cycleT = fmodf(tSec, 1.0f);
      float sampleF = 0.0f;

      if (tone == RINGTONE_BEEP) {
        // Classic wristwatch beep pattern: 3 pulses of 100 ms (2400 Hz) + pause
        bool on = (cycleT < 0.10f) ||
                  (cycleT >= 0.18f && cycleT < 0.28f) ||
                  (cycleT >= 0.36f && cycleT < 0.46f);
        if (on) {
          float localT = (cycleT < 0.10f) ? cycleT : ((cycleT < 0.28f) ? (cycleT - 0.18f) : (cycleT - 0.36f));
          float env = 1.0f;
          if (localT < 0.006f) env = localT / 0.006f;
          else if (localT > 0.094f) env = (0.10f - localT) / 0.006f;
          float s = sinf(6.2831853f * 2400.0f * tSec) + 0.25f * sinf(6.2831853f * 4800.0f * tSec);
          sampleF = s * 0.72f * env;
        }
      } else {
        // Metallic alarm bell: 880 Hz + 1760/2637 Hz overtones with 14 Hz tremolo (650 ms ring + 350 ms pause)
        if (cycleT < 0.65f) {
          float env = expf(-cycleT * 2.2f);
          float clapper = 0.55f + 0.45f * sinf(6.2831853f * 14.0f * cycleT);
          float bell = 0.55f * sinf(6.2831853f * 880.0f * tSec) +
                       0.30f * sinf(6.2831853f * 1760.0f * tSec) +
                       0.15f * sinf(6.2831853f * 2637.0f * tSec);
          sampleF = bell * env * clapper;
        }
      }

      sampleIdx++;
      int32_t s32 = (int32_t)(sampleF * 15500.0f);
      if (s32 > 32767)  s32 = 32767;
      if (s32 < -32767) s32 = -32767;
      int16_t s16 = (int16_t)s32;
      stereoBuf[i * 2]     = s16;
      stereoBuf[i * 2 + 1] = s16;
    }

    size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (alertTxChan != NULL) {
      i2s_channel_write(alertTxChan, stereoBuf, sizeof(stereoBuf), &written, 60);
    }
#else
    i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(60));
#endif
  }

  memset(stereoBuf, 0, sizeof(stereoBuf));
  size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (alertTxChan != NULL) {
    i2s_channel_write(alertTxChan, stereoBuf, sizeof(stereoBuf), &written, 40);
  }
#else
  i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(40));
#endif

  alertAudioTaskHandle = NULL;
  vTaskDelete(NULL);
}

void startAlertRingtone(AlertRingtone tone) {
  stopSoundGenerator();
  stopCwToneAudio();
  stopGameSfx();
  stopSoundSpectrometer();
  stopVoiceRecorderAll();
  stopAlertRingtone();

  // Power ON MAX98357A speaker amplifier rail (AXP2101 DLDO1) for Alarm/Timer ringtone
  setSpeakerAmpPower(true);
  delay(5);

  activeAlertRingtone = tone;
#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = SND_GEN_CHUNK_SAMPLES;
  if (i2s_new_channel(&chanCfg, &alertTxChan, NULL) != ESP_OK) {
    alertTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }

  i2s_std_config_t stdCfg;
  memset(&stdCfg, 0, sizeof(stdCfg));
  stdCfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SND_GEN_SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = (gpio_num_t)SPK_I2S_BCK_PIN;
  stdCfg.gpio_cfg.ws   = (gpio_num_t)SPK_I2S_WS_PIN;
  stdCfg.gpio_cfg.dout = (gpio_num_t)SPK_I2S_DOUT_PIN;
  stdCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;

  if (i2s_channel_init_std_mode(alertTxChan, &stdCfg) != ESP_OK ||
      i2s_channel_enable(alertTxChan) != ESP_OK) {
    i2s_del_channel(alertTxChan);
    alertTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  i2sCfg.sample_rate          = SND_GEN_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 4;
  i2sCfg.dma_buf_len          = SND_GEN_CHUNK_SAMPLES;
  i2sCfg.use_apll             = false;
  i2sCfg.tx_desc_auto_clear   = true;

  i2s_pin_config_t pinCfg;
  memset(&pinCfg, 0, sizeof(pinCfg));
  pinCfg.mck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.bck_io_pin   = SPK_I2S_BCK_PIN;
  pinCfg.ws_io_pin    = SPK_I2S_WS_PIN;
  pinCfg.data_out_num = SPK_I2S_DOUT_PIN;
  pinCfg.data_in_num  = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(I2S_NUM_1, &i2sCfg, 0, NULL) != ESP_OK) {
    updateSpeakerAmpPower();
    return;
  }
  i2s_set_pin(I2S_NUM_1, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_1);
#endif

  alertAudioStopReq = false;
  alertAudioPlaying = true;
  if (xTaskCreatePinnedToCore(alertAudioTask, "alert_snd", 3072, NULL, 2, &alertAudioTaskHandle, 0) != pdPASS) {
    alertAudioTaskHandle = NULL;
    alertAudioPlaying    = false;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (alertTxChan != NULL) {
      i2s_channel_disable(alertTxChan);
      i2s_del_channel(alertTxChan);
      alertTxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_1);
#endif
    updateSpeakerAmpPower();
  }
}

void stopAlertRingtone() {
  if (!alertAudioPlaying && alertAudioTaskHandle == NULL) {
    updateSpeakerAmpPower();
    return;
  }
  alertAudioStopReq = true;
  alertAudioPlaying = false;

  uint32_t waitStart = millis();
  while (alertAudioTaskHandle != NULL && (millis() - waitStart) < 300UL) {
    delay(2);
  }

#if ESP_IDF_VERSION_MAJOR >= 5
  if (alertTxChan != NULL) {
    i2s_channel_disable(alertTxChan);
    i2s_del_channel(alertTxChan);
    alertTxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_1);
#endif
  updateSpeakerAmpPower();
}

// Wake display, start ringtone, and trigger vibration when alarm or timer fires
void wakeDisplayForAlert(AlertRingtone tone) {
  uint32_t now = millis();
  if (touchInMonitorMode) {
    setTouchActiveMode();
  }
  wakeDisplayFromSleep();
  blState          = BL_STATE_FULL;
  lastTouchMs      = now;
  waitingSecondTap = false;
  alertStartedMs   = now;
  lastAlertAnimMs  = now;
  lastAlertVibMs   = now;
  triggerTouchVibration();
  startAlertRingtone(tone);
  renderCurrentScreen();
  tft.setBrightness(getFullBrightnessPwm());
}

// Sound generator UI functions extracted to app_sound_generator.h

// ============================================================================
// 7.11. HOSTS SCAN (SUBNET ARP SCANNER) AND BLUETOOTH SCAN (BLE 5.0)
// ============================================================================

// Rescan button in top-right corner of Hosts scan and Bluetooth scan screens
void drawTopRightRescanIcon() {
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, COLOR_ACCENT);
  canvas.drawArc(220, 14, 7, 5, 35, 315, COLOR_ACCENT);
  canvas.fillTriangle(225, 7, 227, 13, 221, 11, COLOR_ACCENT);
}

// Hosts scan functions extracted to app_hosts_scan.h

// Bluetooth scan functions extracted to app_bt_scan.h

// Bluetooth keyboard functions extracted to app_bt_keyboard.h
// Bluetooth presenter functions extracted to app_bt_presenter.h
// Bluetooth mouse functions extracted to app_bt_mouse.h
// Color table functions extracted to app_color_table.h
// Resistor table functions extracted to app_resistor_table.h
// Voltage divider functions extracted to app_voltage_divider.h
// Note chart functions extracted to app_note_chart.h
// PCB trace width functions extracted to app_pcb_trace.h
// Wi-Fi SDR functions extracted to app_wifi_sdr.h
// Wi-Fi CSI functions extracted to app_wifi_csi.h

// ============================================================================
// 7.12. WEATHER (WeatherAPI) AND SUN ACTIVITY (NOAA SWPC) SCREENS
// ============================================================================

// Perform HTTPS GET request without external JSON libraries (WiFiClientSecure + HTTPClient)
// If keepTail == true and response exceeds maxBytes, keep the trailing tail (for NOAA arrays)
bool httpsGetPayload(const char* url, String& outPayload, size_t maxBytes, bool keepTail, int* outCode) {
  outPayload = "";
  if (outCode) *outCode = 0;
  if (WiFi.status() != WL_CONNECTED) return false;

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(12);

  HTTPClient http;
  http.setConnectTimeout(10000);
  http.setTimeout(12000);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.useHTTP10(true);
  http.setUserAgent("TWatchS3-FW/2.0");

  if (!http.begin(client, url)) {
    client.stop();
    return false;
  }
  http.addHeader("Accept", "application/json");
  http.addHeader("Accept-Encoding", "identity");
  http.addHeader("Connection", "close");

  int code = http.GET();
  if (outCode) *outCode = code;
  if (code != HTTP_CODE_OK) {
    http.end();
    client.stop();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  int remaining = http.getSize(); // -1 if Content-Length is absent
  size_t reserveCap = (maxBytes < 12288) ? (maxBytes + 512) : 12288;
  outPayload.reserve(reserveCap);
  char buf[513];
  uint32_t lastDataMs = millis();

  while (http.connected() || (stream && stream->available() > 0)) {
    int avail = stream ? stream->available() : 0;
    if (avail > 0) {
      int toRead = (avail > 512) ? 512 : avail;
      if (remaining > 0 && toRead > remaining) toRead = remaining;
      int n = stream->readBytes(buf, toRead);
      if (n > 0) {
        buf[n] = '\0';
        outPayload += buf;
        if (remaining > 0) {
          remaining -= n;
        }
        if (outPayload.length() > maxBytes + (keepTail ? 2048U : 0U)) {
          if (keepTail) {
            outPayload.remove(0, outPayload.length() - maxBytes);
          } else {
            break;
          }
        }
        lastDataMs = millis();
        if (remaining == 0) break;
      }
    } else {
      if (remaining == 0) break;
      if (millis() - lastDataMs > 3500UL) break;
      delay(5);
    }
  }

  if (keepTail && outPayload.length() > maxBytes) {
    outPayload.remove(0, outPayload.length() - maxBytes);
  }

  http.end();
  client.stop();
  delay(20);
  return outPayload.length() > 2;
}

// Extract JSON string field "key":"value" starting at fromPos
bool jsonExtractString(const String& src, const char* key, int fromPos, int limitPos, char* outBuf, size_t outSize, int* nextPos) {
  if (!outBuf || outSize == 0) return false;
  outBuf[0] = '\0';
  String pat = String("\"") + key + "\"";
  int idx = src.indexOf(pat, fromPos);
  if (idx < 0 || (limitPos > 0 && idx >= limitPos)) return false;

  int colon = src.indexOf(':', idx + pat.length());
  if (colon < 0 || (limitPos > 0 && colon >= limitPos)) return false;

  int p = colon + 1;
  int len = src.length();
  while (p < len && (src[p] == ' ' || src[p] == '\t' || src[p] == '\r' || src[p] == '\n')) p++;
  if (p >= len) return false;

  if (src[p] == 'n') {
    // JSON null
    if (nextPos) *nextPos = p + 4;
    return false;
  }
  if (src[p] != '"') return false;
  p++;

  size_t w = 0;
  while (p < len && src[p] != '"') {
    char c = src[p];
    if (c == '\\' && (p + 1) < len) {
      p++;
      c = src[p];
    }
    if ((uint8_t)c >= 32 && (uint8_t)c <= 126 && w + 1 < outSize) {
      outBuf[w++] = c;
    }
    p++;
  }
  outBuf[w] = '\0';
  if (nextPos) *nextPos = (p < len) ? (p + 1) : len;
  return true;
}

// Extract JSON numeric field "key":12.3 or "key":"12.3"
bool jsonExtractFloat(const String& src, const char* key, int fromPos, int limitPos, float* outVal, int* nextPos) {
  String pat = String("\"") + key + "\"";
  int idx = src.indexOf(pat, fromPos);
  if (idx < 0 || (limitPos > 0 && idx >= limitPos)) return false;

  int colon = src.indexOf(':', idx + pat.length());
  if (colon < 0 || (limitPos > 0 && colon >= limitPos)) return false;

  int p = colon + 1;
  int len = src.length();
  while (p < len && (src[p] == ' ' || src[p] == '\t' || src[p] == '\r' || src[p] == '\n' || src[p] == '"')) p++;
  if (p >= len) return false;
  if (src[p] == 'n') return false;

  char numBuf[24];
  size_t w = 0;
  while (p < len && w + 1 < sizeof(numBuf)) {
    char c = src[p];
    if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
      numBuf[w++] = c;
      p++;
    } else {
      break;
    }
  }
  numBuf[w] = '\0';
  if (w == 0) return false;
  if (outVal) *outVal = (float)atof(numBuf);
  if (nextPos) *nextPos = p;
  return true;
}

// Abbreviated weekday label for YYYY-MM-DD date (reuses getCalendarWeekday)
void formatShortDateWithDow(const char* isoDate, char* outBuf, size_t outSize) {
  static const char* const DOW_SHORT[7] = {"Mo", "Tu", "We", "Th", "Fr", "Sa", "Su"};
  if (!isoDate || strlen(isoDate) < 10) {
    snprintf(outBuf, outSize, "--");
    return;
  }
  uint16_t yr = (uint16_t)atoi(isoDate);
  uint8_t mo  = (uint8_t)atoi(isoDate + 5);
  uint8_t da  = (uint8_t)atoi(isoDate + 8);
  uint8_t dow = (mo >= 1 && mo <= 12 && da >= 1 && da <= 31) ? getCalendarWeekday(da, mo, yr) : 0;
  snprintf(outBuf, outSize, "%s %02u/%02u", DOW_SHORT[dow % 7], da, mo);
}

// Mode switch button in top-right corner ("7d" / "Now" / "3d" / "<")
void drawTopRightModeBadge(const char* label, uint16_t borderCol) {
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, borderCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(borderCol, COLOR_HEX_FILL);
  canvas.drawString(label, 220, 14);
}

// Weather functions (PSRAM loader, parser, rendering, touch handler) are extracted to app_weather.h
// Sun activity functions (PSRAM loader, parser, rendering, touch handler) are extracted to app_sun_activity.h

// System info functions extracted to app_system_info.h
// Alarm functions extracted to app_alarm.h
// Stopwatch functions extracted to app_stopwatch.h
// Timer functions extracted to app_timer.h

// Modal alert dialog when alarm (Cancel / Snooze) or timer (OK) triggers
void drawAlertModalOverlay() {
  if (activeAlertType == ALERT_NONE) return;

  bool pulseOn = (((millis() - alertStartedMs) / 450UL) % 2UL) == 0;
  uint16_t borderCol = (activeAlertType == ALERT_ALARM)
                         ? (pulseOn ? COLOR_WARN : COLOR_RED)
                         : (pulseOn ? COLOR_ACCENT : COLOR_GREEN);

  canvas.fillRoundRect(14, 34, 212, 186, 10, COLOR_TOPBAR);
  canvas.drawRoundRect(14, 34, 212, 186, 10, borderCol);
  canvas.drawRoundRect(15, 35, 210, 184, 9, borderCol);

  canvas.setTextDatum(middle_center);

  if (activeAlertType == ALERT_ALARM) {
    drawAlarmAlertModal();
  } else {
    drawTimerAlertModal();
  }
}

// Background monitor for 2 alarms, Snooze, and countdown timer
void updateAlarmAndTimer() {
  uint32_t now = millis();

  // 1. Check countdown timer completion (from any screen, including display off)
  if (updateTimerMonitor(now)) return;

  // 2. Check both alarms and pending Snooze
  if (activeAlertType == ALERT_NONE) {
    if (updateAlarmMonitor(now)) return;
  } else {
    // Keep screen awake and pulse border/haptics while alarm/timer dialog is open
    if (now - lastAlertVibMs >= 1600UL) {
      lastAlertVibMs = now;
      triggerTouchVibration();
    }
    if (now - lastAlertAnimMs >= 450UL) {
      lastAlertAnimMs = now;
      renderCurrentScreen();
    }
  }
}

// ============================================================================
// 7.15. FLASHLIGHT, SOS SIGNAL, AND MORSE CODE (EN + RU) SCREENS & CW AUDIO
// ============================================================================

// FreeRTOS task synthesizing gated CW tone (max-volume SOS 2400 Hz or Morse 800 Hz) via MAX98357A I2S
void cwToneAudioTask(void* arg) {
  (void)arg;
  int16_t stereoBuf[SND_GEN_CHUNK_SAMPLES * 2];
  float phase = 0.0f;
  float env   = 0.0f;

  while (!cwAudioStopReq) {
    bool gate   = cwToneGateOn;
    float freq  = cwToneFreqHz;
    float gain  = cwToneGain;
    float step  = 6.2831853f * freq / (float)SND_GEN_SAMPLE_RATE;

    for (uint16_t i = 0; i < SND_GEN_CHUNK_SAMPLES; i++) {
      // Smooth 2.5 ms attack/release envelope to avoid speaker clicks
      if (gate) {
        env += 0.015f;
        if (env > 1.0f) env = 1.0f;
      } else {
        env -= 0.015f;
        if (env < 0.0f) env = 0.0f;
      }

      float s = 0.0f;
      if (env > 0.001f) {
        if (freq > 1500.0f) {
          // Piercing dual-harmonic tone for maximum-volume SOS beacon
          s = (0.78f * sinf(phase) + 0.22f * sinf(phase * 2.0f)) * env * gain;
        } else {
          // Clean CW telegraph sine tone for Morse code table
          s = sinf(phase) * env * gain;
        }
        phase += step;
        if (phase >= 6.2831853f) phase -= 6.2831853f;
      }

      int32_t s32 = (int32_t)(s * 29500.0f);
      if (s32 > 32767)  s32 = 32767;
      if (s32 < -32767) s32 = -32767;
      int16_t s16 = (int16_t)s32;
      stereoBuf[i * 2]     = s16;
      stereoBuf[i * 2 + 1] = s16;
    }

    size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (cwTxChan != NULL) {
      i2s_channel_write(cwTxChan, stereoBuf, sizeof(stereoBuf), &written, 60);
    }
#else
    i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(60));
#endif
  }

  memset(stereoBuf, 0, sizeof(stereoBuf));
  size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (cwTxChan != NULL) {
    i2s_channel_write(cwTxChan, stereoBuf, sizeof(stereoBuf), &written, 40);
  }
#else
  i2s_write(I2S_NUM_1, stereoBuf, sizeof(stereoBuf), &written, pdMS_TO_TICKS(40));
#endif

  cwAudioTaskHandle = NULL;
  vTaskDelete(NULL);
}

void startCwToneAudio(float freqHz, float gain) {
  stopSoundGenerator();
  stopGameSfx();
  stopSoundSpectrometer();
  stopDtmfTablePlayback();
  stopDtmfDecoder();
  stopMorseDecoder();
  stopVoiceRecorderAll();
  stopAlertRingtone();

  cwToneFreqHz = freqHz;
  cwToneGain   = gain;
  if (cwAudioPlaying && cwAudioTaskHandle != NULL) {
    setSpeakerAmpPower(true);
    return;
  }

  // Power ON MAX98357A speaker amplifier rail (AXP2101 DLDO1) for SOS / Morse audio
  setSpeakerAmpPower(true);
  delay(5);

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = SND_GEN_CHUNK_SAMPLES;
  if (i2s_new_channel(&chanCfg, &cwTxChan, NULL) != ESP_OK) {
    cwTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }

  i2s_std_config_t stdCfg;
  memset(&stdCfg, 0, sizeof(stdCfg));
  stdCfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SND_GEN_SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = (gpio_num_t)SPK_I2S_BCK_PIN;
  stdCfg.gpio_cfg.ws   = (gpio_num_t)SPK_I2S_WS_PIN;
  stdCfg.gpio_cfg.dout = (gpio_num_t)SPK_I2S_DOUT_PIN;
  stdCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;

  if (i2s_channel_init_std_mode(cwTxChan, &stdCfg) != ESP_OK ||
      i2s_channel_enable(cwTxChan) != ESP_OK) {
    i2s_del_channel(cwTxChan);
    cwTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  i2sCfg.sample_rate          = SND_GEN_SAMPLE_RATE;
  i2sCfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count        = 4;
  i2sCfg.dma_buf_len          = SND_GEN_CHUNK_SAMPLES;
  i2sCfg.use_apll             = false;
  i2sCfg.tx_desc_auto_clear   = true;

  i2s_pin_config_t pinCfg;
  memset(&pinCfg, 0, sizeof(pinCfg));
  pinCfg.mck_io_pin   = I2S_PIN_NO_CHANGE;
  pinCfg.bck_io_pin   = SPK_I2S_BCK_PIN;
  pinCfg.ws_io_pin    = SPK_I2S_WS_PIN;
  pinCfg.data_out_num = SPK_I2S_DOUT_PIN;
  pinCfg.data_in_num  = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(I2S_NUM_1, &i2sCfg, 0, NULL) != ESP_OK) {
    updateSpeakerAmpPower();
    return;
  }
  i2s_set_pin(I2S_NUM_1, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_1);
#endif

  cwAudioStopReq = false;
  cwAudioPlaying = true;
  if (xTaskCreatePinnedToCore(cwToneAudioTask, "cw_snd", 3072, NULL, 2, &cwAudioTaskHandle, 0) != pdPASS) {
    cwAudioTaskHandle = NULL;
    cwAudioPlaying    = false;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (cwTxChan != NULL) {
      i2s_channel_disable(cwTxChan);
      i2s_del_channel(cwTxChan);
      cwTxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_1);
#endif
    updateSpeakerAmpPower();
  }
}

void stopCwToneAudio() {
  cwToneGateOn = false;
  if (!cwAudioPlaying && cwAudioTaskHandle == NULL) {
    updateSpeakerAmpPower();
    return;
  }
  cwAudioStopReq = true;
  cwAudioPlaying = false;

  uint32_t waitStart = millis();
  while (cwAudioTaskHandle != NULL && (millis() - waitStart) < 300UL) {
    delay(2);
  }

#if ESP_IDF_VERSION_MAJOR >= 5
  if (cwTxChan != NULL) {
    i2s_channel_disable(cwTxChan);
    i2s_del_channel(cwTxChan);
    cwTxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_1);
#endif
  updateSpeakerAmpPower();
}

// ============================================================================
// Non-blocking Arcade Game Chiptune SFX Engine (MAX98357A I2S_NUM_1, Core 0)
// Honors settingSoundEnabled and settingSoundVolume (0..100%)
// ============================================================================
struct GameSfxStep {
  uint16_t freqStart;
  uint16_t freqEnd;
  uint16_t durMs;
  uint8_t wave; // 0=square, 1=triangle, 2=retro noise
};

struct GameSfxDef {
  uint8_t count;
  GameSfxStep steps[5];
};

static const GameSfxDef GAME_SFX_TABLE[SFX_COUNT] = {
  { 0, { {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                               // 0: SFX_NONE
  { 1, { {330, 520, 42, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 1: SFX_PAC_DOT
  { 3, { {440, 587, 55, 0}, {587, 784, 55, 0}, {784, 1046, 85, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                // 2: SFX_PAC_POWER
  { 3, { {523, 659, 45, 0}, {784, 988, 45, 0}, {1046, 1318, 80, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                               // 3: SFX_PAC_GHOST
  { 4, { {784, 622, 85, 0}, {587, 440, 85, 0}, {392, 294, 95, 0}, {262, 130, 140, 0}, {0, 0, 0, 0} } },                                           // 4: SFX_PAC_DEATH
  { 4, { {523, 523, 70, 0}, {659, 659, 70, 0}, {784, 784, 70, 0}, {1046, 1046, 140, 0}, {0, 0, 0, 0} } },                                         // 5: SFX_PAC_WIN
  { 1, { {440, 620, 50, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 6: SFX_ARK_PADDLE
  { 1, { {260, 220, 32, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 7: SFX_ARK_WALL
  { 1, { {720, 960, 48, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 8: SFX_ARK_BRICK
  { 3, { {523, 523, 55, 0}, {659, 659, 55, 0}, {1046, 1175, 95, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                               // 9: SFX_ARK_POWERUP
  { 3, { {360, 260, 90, 0}, {240, 160, 110, 0}, {150, 95, 130, 2}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                // 10: SFX_ARK_LIFE_LOST
  { 4, { {587, 587, 65, 0}, {740, 740, 65, 0}, {880, 880, 65, 0}, {1175, 1175, 145, 0}, {0, 0, 0, 0} } },                                         // 11: SFX_ARK_WIN
  { 1, { {360, 740, 68, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 12: SFX_FLP_FLAP
  { 2, { {988, 988, 55, 0}, {1318, 1318, 115, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                   // 13: SFX_FLP_SCORE
  { 2, { {280, 120, 95, 2}, {180, 80, 135, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                      // 14: SFX_FLP_HIT
  { 1, { {1280, 340, 75, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                          // 15: SFX_INV_SHOOT
  { 2, { {420, 140, 70, 2}, {190, 90, 60, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 16: SFX_INV_HIT
  { 3, { {880, 1175, 65, 1}, {1175, 880, 65, 1}, {1046, 1480, 95, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                             // 17: SFX_INV_UFO
  { 1, { {145, 118, 38, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 18: SFX_INV_MARCH
  { 3, { {300, 150, 95, 2}, {170, 95, 115, 2}, {110, 65, 130, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                 // 19: SFX_INV_PLAYER_HIT
  { 4, { {440, 440, 65, 0}, {554, 554, 65, 0}, {659, 659, 65, 0}, {880, 880, 140, 0}, {0, 0, 0, 0} } },                                           // 20: SFX_INV_WIN
  { 1, { {310, 340, 28, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 21: SFX_TET_MOVE
  { 1, { {480, 660, 42, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 22: SFX_TET_ROTATE
  { 1, { {210, 115, 48, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 23: SFX_TET_DROP
  { 3, { {523, 523, 55, 0}, {659, 659, 55, 0}, {784, 880, 95, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                 // 24: SFX_TET_LINE
  { 4, { {523, 523, 60, 0}, {659, 659, 60, 0}, {784, 784, 60, 0}, {1046, 1318, 150, 0}, {0, 0, 0, 0} } },                                         // 25: SFX_TET_TETRIS
  { 4, { {440, 392, 90, 0}, {349, 311, 90, 0}, {294, 247, 100, 0}, {220, 147, 150, 0}, {0, 0, 0, 0} } },                                          // 26: SFX_TET_GAMEOVER
  { 1, { {520, 640, 26, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 27: SFX_CHESS_SELECT
  { 2, { {380, 240, 38, 1}, {210, 170, 24, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                      // 28: SFX_CHESS_MOVE
  { 2, { {640, 320, 42, 0}, {240, 130, 55, 2}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                      // 29: SFX_CHESS_CAPTURE
  { 2, { {880, 880, 65, 0}, {1175, 1175, 95, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                    // 30: SFX_CHESS_CHECK
  { 2, { {440, 587, 40, 1}, {587, 784, 55, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                      // 31: SFX_CHESS_CASTLE
  { 3, { {523, 659, 50, 0}, {659, 784, 50, 0}, {1046, 1318, 110, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                              // 32: SFX_CHESS_PROMO
  { 4, { {523, 523, 65, 0}, {659, 659, 65, 0}, {784, 784, 65, 0}, {1046, 1046, 150, 0}, {0, 0, 0, 0} } },                                         // 33: SFX_CHESS_WIN
  { 3, { {440, 349, 90, 0}, {311, 262, 95, 0}, {220, 147, 145, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                // 34: SFX_CHESS_LOSE
  { 1, { {340, 260, 36, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 35: SFX_CHK_MOVE
  { 2, { {520, 820, 45, 0}, {300, 180, 45, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                      // 36: SFX_CHK_CAPTURE
  { 4, { {587, 587, 50, 0}, {740, 740, 50, 0}, {880, 880, 55, 0}, {1175, 1175, 115, 0}, {0, 0, 0, 0} } },                                         // 37: SFX_CHK_KING
  { 4, { {523, 523, 65, 0}, {659, 659, 65, 0}, {784, 784, 65, 0}, {1046, 1046, 150, 0}, {0, 0, 0, 0} } },                                         // 38: SFX_CHK_WIN
  { 3, { {392, 311, 90, 0}, {294, 220, 95, 0}, {196, 130, 145, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                // 39: SFX_CHK_LOSE
  { 1, { {240, 310, 24, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 40: SFX_WST_STEP
  { 2, { {620, 260, 45, 0}, {180, 95, 45, 2}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 41: SFX_WST_ATTACK
  { 2, { {260, 140, 65, 2}, {150, 85, 80, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 42: SFX_WST_HIT
  { 3, { {587, 587, 45, 0}, {784, 784, 45, 0}, {1175, 1175, 85, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                               // 43: SFX_WST_LOOT
  { 4, { {440, 440, 55, 0}, {554, 554, 55, 0}, {659, 659, 55, 0}, {880, 1175, 130, 0}, {0, 0, 0, 0} } },                                          // 44: SFX_WST_LEVELUP
  { 4, { {392, 330, 90, 0}, {294, 247, 90, 0}, {220, 175, 100, 0}, {165, 98, 150, 0}, {0, 0, 0, 0} } },                                           // 45: SFX_WST_GAMEOVER
  { 1, { {980, 280, 65, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 46: SFX_ATC_FIRE
  { 2, { {340, 110, 75, 2}, {150, 75, 70, 2}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 47: SFX_ATC_EXPLODE
  { 3, { {240, 110, 95, 2}, {140, 75, 115, 2}, {95, 55, 125, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                  // 48: SFX_ATC_CITY_HIT
  { 4, { {523, 523, 60, 0}, {659, 659, 60, 0}, {784, 784, 60, 0}, {1046, 1318, 135, 0}, {0, 0, 0, 0} } },                                         // 49: SFX_ATC_WAVE
  { 4, { {330, 247, 95, 2}, {220, 165, 100, 2}, {147, 110, 115, 0}, {98, 55, 160, 2}, {0, 0, 0, 0} } },                                            // 50: SFX_ATC_GAMEOVER
  { 1, { {1220, 420, 52, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                          // 51: SFX_ZET_SHOOT
  { 2, { {420, 180, 55, 2}, {160, 95, 45, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 52: SFX_ZET_HIT
  { 3, { {880, 1320, 48, 0}, {1320, 990, 48, 0}, {990, 1560, 85, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                              // 53: SFX_ZET_UFO
  { 2, { {240, 115, 85, 2}, {130, 68, 95, 2}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 54: SFX_ZET_PLAYER_HIT
  { 4, { {523, 523, 55, 0}, {659, 659, 55, 0}, {784, 784, 55, 0}, {1046, 1397, 130, 0}, {0, 0, 0, 0} } },                                         // 55: SFX_ZET_WAVE
  { 4, { {370, 277, 90, 2}, {247, 185, 95, 2}, {165, 110, 110, 0}, {98, 55, 155, 2}, {0, 0, 0, 0} } },                                            // 56: SFX_ZET_GAMEOVER
  { 1, { {210, 280, 24, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 57: SFX_GRG_STEP
  { 2, { {540, 210, 48, 0}, {170, 88, 48, 2}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 58: SFX_GRG_ATTACK
  { 2, { {250, 130, 68, 2}, {140, 80, 82, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 59: SFX_GRG_HIT
  { 3, { {587, 587, 45, 0}, {880, 880, 45, 0}, {1318, 1318, 90, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                               // 60: SFX_GRG_LOOT
  { 4, { {440, 440, 55, 0}, {554, 554, 55, 0}, {659, 659, 55, 0}, {880, 1318, 135, 0}, {0, 0, 0, 0} } },                                          // 61: SFX_GRG_LEVELUP
  { 4, { {392, 311, 90, 0}, {277, 220, 95, 0}, {196, 147, 105, 0}, {130, 73, 155, 0}, {0, 0, 0, 0} } },                                           // 62: SFX_GRG_GAMEOVER
  { 1, { {1180, 460, 46, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                          // 63: SFX_AUT_SHOOT
  { 2, { {460, 175, 50, 2}, {165, 92, 46, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 64: SFX_AUT_HIT
  { 3, { {659, 659, 44, 0}, {880, 880, 44, 0}, {1318, 1568, 95, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                               // 65: SFX_AUT_RESCUE
  { 2, { {230, 110, 80, 2}, {125, 65, 90, 2}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 66: SFX_AUT_PLAYER_HIT
  { 4, { {523, 523, 52, 0}, {659, 659, 52, 0}, {784, 784, 52, 0}, {1046, 1318, 125, 0}, {0, 0, 0, 0} } },                                         // 67: SFX_AUT_WAVE
  { 4, { {349, 262, 90, 2}, {233, 175, 95, 2}, {156, 104, 110, 0}, {92, 52, 155, 2}, {0, 0, 0, 0} } },                                            // 68: SFX_AUT_GAMEOVER
  { 1, { {320, 740, 48, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                           // 69: SFX_NUK_POUR
  { 2, { {587, 784, 46, 0}, {880, 1046, 62, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                     // 70: SFX_NUK_SERVE
  { 2, { {784, 988, 38, 1}, {1175, 1175, 45, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                    // 71: SFX_NUK_CATCH
  { 3, { {880, 880, 40, 0}, {1175, 1175, 40, 0}, {1568, 1568, 82, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                             // 72: SFX_NUK_TIP
  { 2, { {260, 120, 85, 2}, {135, 72, 95, 2}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0} } },                                                       // 73: SFX_NUK_MISS
  { 4, { {523, 523, 55, 0}, {659, 659, 55, 0}, {784, 784, 55, 0}, {1046, 1397, 130, 0}, {0, 0, 0, 0} } },                                         // 74: SFX_NUK_WAVE
  { 4, { {370, 294, 88, 0}, {247, 185, 92, 0}, {165, 117, 105, 0}, {98, 58, 155, 2}, {0, 0, 0, 0} } }                                             // 75: SFX_NUK_GAMEOVER
};

TaskHandle_t gameSfxTaskHandle     = NULL;
volatile bool gameSfxStopReq       = false;
volatile uint8_t gameSfxPendingId  = SFX_NONE;
volatile uint32_t gameSfxTriggerSeq = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
i2s_chan_handle_t gameSfxTxChan    = NULL;
#endif

void gameSfxAudioTask(void* param) {
  (void)param;
  int16_t buf[SND_GEN_CHUNK_SAMPLES * 2];
  uint32_t handledSeq = 0;
  uint8_t curId       = SFX_NONE;
  uint8_t stepIdx     = 0;
  uint32_t stepSample = 0;
  uint32_t stepTotal  = 0;
  float phase         = 0.0f;
  uint32_t lfsr       = 0xACE1UL;
  uint32_t idleStartMs = millis();

  while (!gameSfxStopReq) {
    uint32_t seqNow = gameSfxTriggerSeq;
    if (seqNow != handledSeq) {
      handledSeq = seqNow;
      uint8_t nextId = gameSfxPendingId;
      if (nextId > SFX_NONE && nextId < SFX_COUNT && GAME_SFX_TABLE[nextId].count > 0) {
        curId = nextId;
        stepIdx = 0;
        stepSample = 0;
        stepTotal = ((uint32_t)GAME_SFX_TABLE[curId].steps[0].durMs * (uint32_t)SND_GEN_SAMPLE_RATE) / 1000UL;
        if (stepTotal < 1UL) stepTotal = 1UL;
        phase = 0.0f;
        idleStartMs = millis();
      }
    }

    if (!settingSoundEnabled || settingSoundVolume == 0) {
      curId = SFX_NONE;
    }

    if (curId == SFX_NONE) {
      if ((millis() - idleStartMs) >= 1200UL) {
        break;
      }
      memset(buf, 0, sizeof(buf));
    } else {
      float volScale = ((float)settingSoundVolume / 100.0f) * 11500.0f;
      const GameSfxDef& def = GAME_SFX_TABLE[curId];
      for (uint16_t i = 0; i < SND_GEN_CHUNK_SAMPLES; i++) {
        int16_t s = 0;
        if (curId != SFX_NONE && stepIdx < def.count) {
          const GameSfxStep& st = def.steps[stepIdx];
          float progress = (float)stepSample / (float)stepTotal;
          float freq = (float)st.freqStart + ((float)st.freqEnd - (float)st.freqStart) * progress;
          if (freq < 40.0f) freq = 40.0f;
          phase += freq / (float)SND_GEN_SAMPLE_RATE;
          if (phase >= 1.0f) phase -= 1.0f;

          float raw = 0.0f;
          if (st.wave == 0) {
            raw = (phase < 0.5f) ? 1.0f : -1.0f;
          } else if (st.wave == 1) {
            raw = (phase < 0.5f) ? (4.0f * phase - 1.0f) : (3.0f - 4.0f * phase);
          } else {
            uint32_t bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1UL;
            lfsr = (lfsr >> 1) | (bit << 15);
            float nVal = (lfsr & 1UL) ? 1.0f : -1.0f;
            float sq = (phase < 0.5f) ? 1.0f : -1.0f;
            raw = 0.65f * nVal + 0.35f * sq;
          }

          // Smooth short fade-out on tail of step to avoid clicks
          float env = 1.0f;
          if (progress > 0.80f) {
            env = (1.0f - progress) * 5.0f;
            if (env < 0.0f) env = 0.0f;
          }
          s = (int16_t)(raw * volScale * env);

          stepSample++;
          if (stepSample >= stepTotal) {
            stepIdx++;
            if (stepIdx < def.count) {
              stepSample = 0;
              stepTotal = ((uint32_t)def.steps[stepIdx].durMs * (uint32_t)SND_GEN_SAMPLE_RATE) / 1000UL;
              if (stepTotal < 1UL) stepTotal = 1UL;
            } else {
              curId = SFX_NONE;
              idleStartMs = millis();
            }
          }
        }
        buf[i * 2]     = s;
        buf[i * 2 + 1] = s;
      }
    }

    size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (gameSfxTxChan != NULL) {
      i2s_channel_write(gameSfxTxChan, buf, sizeof(buf), &written, 40);
    } else {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
#else
    i2s_write(I2S_NUM_1, buf, sizeof(buf), &written, pdMS_TO_TICKS(40));
#endif
  }

  memset(buf, 0, sizeof(buf));
  size_t written = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  if (gameSfxTxChan != NULL) {
    i2s_channel_write(gameSfxTxChan, buf, sizeof(buf), &written, 20);
    i2s_channel_disable(gameSfxTxChan);
    i2s_del_channel(gameSfxTxChan);
    gameSfxTxChan = NULL;
  }
#else
  i2s_write(I2S_NUM_1, buf, sizeof(buf), &written, pdMS_TO_TICKS(20));
  i2s_driver_uninstall(I2S_NUM_1);
#endif

  gameSfxPlaying    = false;
  gameSfxTaskHandle = NULL;
  updateSpeakerAmpPower();
  vTaskDelete(NULL);
}

void playGameSfx(GameSfxId id) {
  if (!settingSoundEnabled || settingSoundVolume == 0 || id == SFX_NONE || (uint8_t)id >= SFX_COUNT) {
    return;
  }
  // Do not interrupt active system alarms, dedicated audio lab generators, or Voice Recorder
  if (sndGenPlaying || alertAudioPlaying || cwAudioPlaying ||
      dtmfTablePlaying || voiceRecorderRecording || voiceRecorderPlaying) {
    return;
  }

  gameSfxPendingId = (uint8_t)id;
  gameSfxTriggerSeq++;

  if (gameSfxPlaying && gameSfxTaskHandle != NULL) {
    return;
  }

  // Power ON MAX98357A speaker amplifier rail (AXP2101 DLDO1) for game SFX
  setSpeakerAmpPower(true);

#if ESP_IDF_VERSION_MAJOR >= 5
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
  chanCfg.dma_desc_num  = 4;
  chanCfg.dma_frame_num = SND_GEN_CHUNK_SAMPLES;
  if (i2s_new_channel(&chanCfg, &gameSfxTxChan, NULL) != ESP_OK) {
    gameSfxTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }

  i2s_std_config_t stdCfg;
  memset(&stdCfg, 0, sizeof(stdCfg));
  stdCfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SND_GEN_SAMPLE_RATE);
  stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  stdCfg.gpio_cfg.bclk = (gpio_num_t)SPK_I2S_BCK_PIN;
  stdCfg.gpio_cfg.ws   = (gpio_num_t)SPK_I2S_WS_PIN;
  stdCfg.gpio_cfg.dout = (gpio_num_t)SPK_I2S_DOUT_PIN;
  stdCfg.gpio_cfg.din  = I2S_GPIO_UNUSED;

  if (i2s_channel_init_std_mode(gameSfxTxChan, &stdCfg) != ESP_OK ||
      i2s_channel_enable(gameSfxTxChan) != ESP_OK) {
    i2s_del_channel(gameSfxTxChan);
    gameSfxTxChan = NULL;
    updateSpeakerAmpPower();
    return;
  }
#else
  i2s_config_t i2sCfg;
  memset(&i2sCfg, 0, sizeof(i2sCfg));
  i2sCfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  i2sCfg.sample_rate = SND_GEN_SAMPLE_RATE;
  i2sCfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  i2sCfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  i2sCfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2sCfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  i2sCfg.dma_buf_count = 4;
  i2sCfg.dma_buf_len = SND_GEN_CHUNK_SAMPLES;
  i2sCfg.use_apll = false;
  i2sCfg.tx_desc_auto_clear = true;

  i2s_pin_config_t pinCfg;
  memset(&pinCfg, 0, sizeof(pinCfg));
  pinCfg.bck_io_num   = SPK_I2S_BCK_PIN;
  pinCfg.ws_io_num    = SPK_I2S_WS_PIN;
  pinCfg.data_out_num = SPK_I2S_DOUT_PIN;
  pinCfg.data_in_num  = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(I2S_NUM_1, &i2sCfg, 0, NULL) != ESP_OK) {
    updateSpeakerAmpPower();
    return;
  }
  i2s_set_pin(I2S_NUM_1, &pinCfg);
  i2s_zero_dma_buffer(I2S_NUM_1);
#endif

  gameSfxStopReq = false;
  gameSfxPlaying = true;
  if (xTaskCreatePinnedToCore(gameSfxAudioTask, "GameSfxAudio", 3072, NULL, 2, &gameSfxTaskHandle, 0) != pdPASS) {
    gameSfxTaskHandle = NULL;
    gameSfxPlaying    = false;
#if ESP_IDF_VERSION_MAJOR >= 5
    if (gameSfxTxChan != NULL) {
      i2s_channel_disable(gameSfxTxChan);
      i2s_del_channel(gameSfxTxChan);
      gameSfxTxChan = NULL;
    }
#else
    i2s_driver_uninstall(I2S_NUM_1);
#endif
    updateSpeakerAmpPower();
  }
}

void stopGameSfx() {
  if (!gameSfxPlaying && gameSfxTaskHandle == NULL) {
    updateSpeakerAmpPower();
    return;
  }
  gameSfxStopReq = true;
  gameSfxPlaying = false;

  uint32_t waitStart = millis();
  while (gameSfxTaskHandle != NULL && (millis() - waitStart) < 250UL) {
    delay(2);
  }

#if ESP_IDF_VERSION_MAJOR >= 5
  if (gameSfxTxChan != NULL) {
    i2s_channel_disable(gameSfxTxChan);
    i2s_del_channel(gameSfxTxChan);
    gameSfxTxChan = NULL;
  }
#else
  i2s_driver_uninstall(I2S_NUM_1);
#endif
  updateSpeakerAmpPower();
}

// SOS signal functions extracted to app_sos_signal.h
// Morse code functions extracted to app_morse_code.h
// Flashlight functions extracted to app_flashlight.h
// Tetris functions extracted to app_tetris.h
// Paint functions extracted to app_paint.h
// Accel. spectrometer functions extracted to app_accel_spectrometer.h

// Master screen render dispatch from offscreen buffer
void renderCurrentScreen() {
  switch (currentScreen) {
    case SCREEN_MAIN_MENU:
      drawMainMenuScreen();
      break;
    case SCREEN_CLOCK:
      drawClockScreen();
      break;
    case SCREEN_GPS:
      drawGpsScreen();
      break;
    case SCREEN_CALC:
      drawCalcScreen();
      break;
    case SCREEN_EARTH:
      drawEarthScreen();
      break;
    case SCREEN_STEPS:
      drawStepsScreen();
      break;
    case SCREEN_IR:
      drawIrScreen();
      break;
    case SCREEN_CALENDAR:
      drawCalendarScreen();
      break;
    case SCREEN_INCLINOMETER:
      drawInclinometerScreen();
      break;
    case SCREEN_WIFI_CONNECT:
      drawWifiConnectScreen();
      break;
    case SCREEN_WIFI_LIST:
      drawWifiListScreen();
      break;
    case SCREEN_SETTINGS:
      drawSettingsScreen();
      break;
    case SCREEN_ASCII:
      drawAsciiTableScreen();
      break;
    case SCREEN_TEMP:
      drawTempSensorScreen();
      break;
    case SCREEN_PERIODIC:
      drawPeriodicTableScreen();
      break;
    case SCREEN_E_ADDITIVES:
      drawEAdditivesScreen();
      break;
    case SCREEN_WIFI_ANALYZER:
      drawWifiAnalyzerScreen();
      break;
    case SCREEN_ABOUT_FW:
      drawAboutFirmwareScreen();
      break;
    case SCREEN_WIFI_INFO:
      drawWifiInfoScreen();
      break;
    case SCREEN_WIFI_JAM:
      drawWifiJamDetectScreen();
      break;
    case SCREEN_ACCEL:
      drawAccelSensorScreen();
      break;
    case SCREEN_SOUND_SPEC:
      drawSoundSpectrometerScreen();
      break;
    case SCREEN_SOUND_GEN:
      drawSoundGeneratorScreen();
      break;
    case SCREEN_HOSTS_SCAN:
      drawHostsScanScreen();
      break;
    case SCREEN_BT_SCAN:
      drawBluetoothScanScreen();
      break;
    case SCREEN_SUN_ACTIVITY:
      drawSunActivityScreen();
      break;
    case SCREEN_WEATHER:
      drawWeatherScreen();
      break;
    case SCREEN_SYSTEM_INFO:
      drawSystemInfoScreen();
      break;
    case SCREEN_ALARM:
      drawAlarmScreen();
      break;
    case SCREEN_STOPWATCH:
      drawStopwatchScreen();
      break;
    case SCREEN_TIMER:
      drawTimerScreen();
      break;
    case SCREEN_FLASHLIGHT:
      drawFlashlightScreen();
      break;
    case SCREEN_SOS:
      drawSosScreen();
      break;
    case SCREEN_MORSE:
      drawMorseCodeScreen();
      break;
    case SCREEN_TETRIS:
      drawTetrisScreen();
      break;
    case SCREEN_PAINT:
      drawPaintScreen();
      break;
    case SCREEN_ACCEL_SPEC:
      drawAccelSpectrometerScreen();
      break;
    case SCREEN_BT_KEYBOARD:
      drawBluetoothKeyboardScreen();
      break;
    case SCREEN_BT_MOUSE:
      drawBluetoothMouseScreen();
      break;
    case SCREEN_BT_PRESENTER:
      drawBluetoothPresenterScreen();
      break;
    case SCREEN_COLOR_TABLE:
      drawColorTableScreen();
      break;
    case SCREEN_RESISTOR_TABLE:
      drawResistorTableScreen();
      break;
    case SCREEN_VOLTAGE_DIVIDER:
      drawVoltageDividerScreen();
      break;
    case SCREEN_NOTE_CHART:
      drawNoteChartScreen();
      break;
    case SCREEN_PCB_TRACE:
      drawPcbTraceScreen();
      break;
    case SCREEN_WIFI_SDR:
      drawWifiSdrScreen();
      break;
    case SCREEN_WIFI_CSI:
      drawWifiCsiScreen();
      break;
    case SCREEN_WIFI_AP:
      drawWifiApScreen();
      break;
    case SCREEN_NASA_EPIC:
      drawNasaEpicScreen();
      break;
    case SCREEN_GPS_SDR:
      drawGpsSdrScreen();
      break;
    case SCREEN_LORA_SDR:
      drawLoraSdrScreen();
      break;
    case SCREEN_DTMF_TABLE:
      drawDtmfTableScreen();
      break;
    case SCREEN_DTMF_DECODER:
      drawDtmfDecoderScreen();
      break;
    case SCREEN_MORSE_DECODER:
      drawMorseDecoderScreen();
      break;
    case SCREEN_STANDARD_MODEL:
      drawStandardModelScreen();
      break;
    case SCREEN_CHESS:
      drawChessScreen();
      break;
    case SCREEN_CHECKERS:
      drawCheckersScreen();
      break;
    case SCREEN_PACMAN:
      drawPacmanScreen();
      break;
    case SCREEN_ARKANOID:
      drawArkanoidScreen();
      break;
    case SCREEN_FLAPPY_BIRD:
      drawFlappyBirdScreen();
      break;
    case SCREEN_SPACE_INVADERS:
      drawSpaceInvadersScreen();
      break;
    case SCREEN_TEST_WATCH:
      drawTestWatchScreen();
      break;
    case SCREEN_WASTELAD:
      drawWasteladScreen();
      break;
    case SCREEN_ATOMIC_COMMAND:
      drawAtomicCommandScreen();
      break;
    case SCREEN_ZETA_INVADERS:
      drawZetaInvadersScreen();
      break;
    case SCREEN_GROGNAK:
      drawGrognakScreen();
      break;
    case SCREEN_AUTOMATRON:
      drawAutomatronScreen();
      break;
    case SCREEN_NUKA_TAPPER:
      drawNukaTapperScreen();
      break;
    case SCREEN_OPENSTREETMAP:
      drawOpenStreetMapScreen();
      break;
    case SCREEN_TV_OUT:
      drawTvOutScreen();
      break;
    case SCREEN_VOICE_RECORDER:
      drawVoiceRecorderScreen();
      break;
  }
  if (activeAlertType != ALERT_NONE) {
    drawAlertModalOverlay();
  }
  applyUiStyleFilterToCanvas();
  canvas.pushSprite(0, 0);
  tvOutCaptureCanvas();
}

// ============================================================================
// 8. CALCULATOR, IR, CLOCK EDITING, AND TOUCH DISPATCH LOGIC
// ============================================================================

// Calculator math, formatting, and base-converter handlers extracted to app_calc.h

// handleIrButton() extracted to app_ir.h

// Number of days in a month accounting for leap years
uint8_t getDaysInMonth(uint8_t month, uint16_t year) {
  const uint8_t days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month < 1 || month > 12) return 31;
  if (month == 2) {
    bool leap = ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
    return leap ? 29 : 28;
  }
  return days[month - 1];
}

// Clock UTC/GPS/NTP sync & editor moved to app_settings.h; 3 watch faces in app_clock.h

// Handle single tap at coordinates (x, y) while screen is active
void handleScreenTap(int16_t x, int16_t y) {
  // Intercept taps on active alarm (Cancel / Snooze) or timer (OK) alert dialog
  if (activeAlertType != ALERT_NONE) {
    if (activeAlertType == ALERT_ALARM) {
      if (y >= 152 && y <= 214) {
        uint8_t idx = (activeAlertAlarmIdx < ALARM_COUNT) ? activeAlertAlarmIdx : 0;
        if (x >= 18 && x <= 118) {
          // Cancel button
          alarms[idx].snoozePending = false;
          activeAlertType = ALERT_NONE;
          stopAlertRingtone();
          renderCurrentScreen();
          return;
        }
        if (x >= 122 && x <= 222) {
          // Snooze button
          alarms[idx].snoozePending  = true;
          alarms[idx].snoozeTargetMs = millis() + (uint32_t)alarms[idx].snoozeMin * 60000UL;
          activeAlertType = ALERT_NONE;
          stopAlertRingtone();
          renderCurrentScreen();
          return;
        }
      }
    } else if (activeAlertType == ALERT_TIMER) {
      if (x >= 48 && x <= 192 && y >= 152 && y <= 214) {
        // OK button
        activeAlertType = ALERT_NONE;
        stopAlertRingtone();
        timerRemainingMs = getTimerSetTotalMs();
        renderCurrentScreen();
        return;
      }
    }
    return;
  }

  if (currentScreen == SCREEN_MAIN_MENU) {
    if (mainMenuSwipeAnimActive) {
      mainMenuPage = mainMenuSwipeAnimToPage;
      mainMenuSwipeAnimActive = false;
      mainMenuSwipeOffsetX = 0;
    }

    // Top-left arrow -> smooth slide to previous main menu page
    if (x <= 44 && y <= 34) {
      uint8_t prevPage = (uint8_t)((mainMenuPage + MAIN_MENU_PAGE_COUNT - 1) % MAIN_MENU_PAGE_COUNT);
      startMainMenuSwipeAnim(mainMenuPage, prevPage, 0, 240);
      return;
    }

    // Top-right arrow -> smooth slide to next main menu page
    if (x >= 196 && y <= 34) {
      uint8_t nextPage = (uint8_t)((mainMenuPage + 1) % MAIN_MENU_PAGE_COUNT);
      startMainMenuSwipeAnim(mainMenuPage, nextPage, 0, -240);
      return;
    }

    // Pip-Boy tab bar left/right quick page navigation (smooth slide)
    if (settingMenuDesign == MENU_DESIGN_PIPBOY && y >= 26 && y <= 49) {
      if (x < 80) {
        uint8_t prevPage = (uint8_t)((mainMenuPage + MAIN_MENU_PAGE_COUNT - 1) % MAIN_MENU_PAGE_COUNT);
        startMainMenuSwipeAnim(mainMenuPage, prevPage, 0, 240);
        return;
      }
      if (x > 160) {
        uint8_t nextPage = (uint8_t)((mainMenuPage + 1) % MAIN_MENU_PAGE_COUNT);
        startMainMenuSwipeAnim(mainMenuPage, nextPage, 0, -240);
        return;
      }
      return;
    }

    // Pip-Boy right-side Up / Down list scroll buttons
    if (settingMenuDesign == MENU_DESIGN_PIPBOY && x >= 198 && y >= 50 && y <= 214) {
      uint8_t maxScroll = getPipBoyMaxScroll((uint8_t)mainMenuPage);
      if (y <= 104 && pipBoyMenuScroll > 0) {
        pipBoyMenuScroll--;
        renderCurrentScreen();
      } else if (y >= 158 && pipBoyMenuScroll < maxScroll) {
        pipBoyMenuScroll++;
        renderCurrentScreen();
      }
      return;
    }

    // Handle taps on 9 items of main menu page 1
    if (mainMenuPage == 0) {
      for (int8_t i = 0; i < 9; i++) {
        if (isMainMenuItemHit(0, i, x, y)) {
          if (!isMainMenuIconEnabled(0, i)) break;
          if (i == 0) { // Calendar icon
            syncCalendarToRtcToday();
            currentScreen = SCREEN_CALENDAR;
            renderCurrentScreen();
          } else if (i == 1) { // Calc icon
            currentScreen = SCREEN_CALC;
            renderCurrentScreen();
          } else if (i == 2) { // Clock icon
            isEditingClock = false;
            currentScreen = SCREEN_CLOCK;
            renderCurrentScreen();
          } else if (i == 3) { // GPS icon (only when settingPowerGps is enabled)
            gpsPage = 0;
            currentScreen = SCREEN_GPS;
            pollGpsUbxSystemInfo(true);
            pollGpsUbxNavStatus(true);
            renderCurrentScreen();
          } else if (i == 4) { // IR icon
            irSettingsPage = false;
            currentScreen = SCREEN_IR;
            renderCurrentScreen();
          } else if (i == 5) { // Step counter icon
            currentScreen = SCREEN_STEPS;
            renderCurrentScreen();
          } else if (i == 6) { // Inclinometer icon
            currentScreen = SCREEN_INCLINOMETER;
            lastInclDrawMs = millis();
            renderCurrentScreen();
          } else if (i == 7) { // Earth / Satellites icon
            earthDragging = false;
            currentScreen = SCREEN_EARTH;
            renderCurrentScreen();
          } else if (i == 8) { // Settings icon
            settingsView = SETTINGS_VIEW_LIST;
            settingsScrollOffset = 0;
            settingsSliderDragging = false;
            touchSensSliderDragging = false;
            soundVolSliderDragging = false;
            currentScreen = SCREEN_SETTINGS;
            renderCurrentScreen();
          }
          break;
        }
      }
    }
    // Handle taps on all 9 items of main menu page 2 (Wi-Fi..Hosts scan, Bluetooth scan, Sound spec/gen)
    else if (mainMenuPage == 1) {
      for (int8_t i = 0; i < 9; i++) {
        if (isMainMenuItemHit(1, i, x, y)) {
          if (!isMainMenuIconEnabled(1, i)) break;
          if (i == 0) {
            stopTouchVibrationNow();
            currentScreen = SCREEN_WIFI_CONNECT;
            wifiView = WIFI_VIEW_SCANNING;
            renderCurrentScreen();
            scanWifiNetworks();
            wifiView = WIFI_VIEW_LIST;
            renderCurrentScreen();
          } else if (i == 1) {
            wifiListView = WIFILIST_VIEW_LIST;
            wifiListScrollOffset = 0;
            wifiListSelectedIdx = -1;
            currentScreen = SCREEN_WIFI_LIST;
            renderCurrentScreen();
          } else if (i == 2) {
            memset(wifiAnalyzerLoad, 0, sizeof(wifiAnalyzerLoad));
            memset(wifiAnalyzerApCount, 0, sizeof(wifiAnalyzerApCount));
            wifiAnalyzerHasData = false;
            currentScreen = SCREEN_WIFI_ANALYZER;
            startWifiAnalyzerScan();
            renderCurrentScreen();
          } else if (i == 3) {
            wifiInfoScrollOffset = 0;
            refreshWifiInfoData();
            currentScreen = SCREEN_WIFI_INFO;
            renderCurrentScreen();
          } else if (i == 4) {
            currentScreen = SCREEN_WIFI_JAM;
            startWifiJamDetect();
            renderCurrentScreen();
          } else if (i == 5) {
            currentScreen = SCREEN_HOSTS_SCAN;
            startHostsScan();
            renderCurrentScreen();
          } else if (i == 6) {
            stopTouchVibrationNow();
            currentScreen = SCREEN_BT_SCAN;
            requestBluetoothScan();
            renderCurrentScreen();
          } else if (i == 7) {
            currentScreen = SCREEN_SOUND_SPEC;
            startSoundSpectrometer();
            renderCurrentScreen();
          } else if (i == 8) {
            currentScreen = SCREEN_SOUND_GEN;
            renderCurrentScreen();
          }
          break;
        }
      }
    }
    // Handle taps on all 9 items of main menu page 3
    else if (mainMenuPage == 2) {
      for (int8_t i = 0; i < 9; i++) {
        if (isMainMenuItemHit(2, i, x, y)) {
          if (!isMainMenuIconEnabled(2, i)) break;
          if (i == 0) {
            asciiScrollOffset = 0;
            currentScreen = SCREEN_ASCII;
            renderCurrentScreen();
          } else if (i == 1) {
            periodicView = PERIODIC_VIEW_TABLE;
            periodicSelectedIdx = -1;
            currentScreen = SCREEN_PERIODIC;
            renderCurrentScreen();
          } else if (i == 2) {
            eAddView = EADD_VIEW_LIST;
            eAddSelectedIdx = -1;
            currentScreen = SCREEN_E_ADDITIVES;
            renderCurrentScreen();
          } else if (i == 3) {
            if (tempHistoryCount == 0) {
              recordEsp32TempSample();
            }
            currentScreen = SCREEN_TEMP;
            renderCurrentScreen();
          } else if (i == 4) {
            if (accelHistoryCount == 0) {
              recordAccelSample(currentAccelX, currentAccelY, currentAccelZ);
            }
            currentScreen = SCREEN_ACCEL;
            renderCurrentScreen();
          } else if (i == 5) {
            stopTouchVibrationNow();
            currentScreen = SCREEN_SUN_ACTIVITY;
            requestSunActivityFetch();
            renderCurrentScreen();
          } else if (i == 6) {
            stopTouchVibrationNow();
            currentScreen = SCREEN_WEATHER;
            requestWeatherFetch();
            renderCurrentScreen();
          } else if (i == 7) {
            sysInfoScrollOffset = 0;
            currentScreen = SCREEN_SYSTEM_INFO;
            if (settingPowerGps) {
              pollGpsUbxSystemInfo(true);
              uint32_t t0 = millis();
              while ((uint32_t)(millis() - t0) < 80UL) {
                updateGPS();
                delay(2);
              }
            }
            renderCurrentScreen();
          } else if (i == 8) {
            currentScreen = SCREEN_ABOUT_FW;
            renderCurrentScreen();
          }
          break;
        }
      }
    }
    // Handle taps on main menu page 4 items (Alarm, Stopwatch, Timer, Flashlight, SOS signal, Morse code)
    else if (mainMenuPage == 3) {
      for (int8_t i = 0; i < 9; i++) {
        if (isMainMenuItemHit(3, i, x, y)) {
          if (i == 0) {
            currentScreen = SCREEN_ALARM;
            renderCurrentScreen();
          } else if (i == 1) {
            currentScreen = SCREEN_STOPWATCH;
            lastSwDrawMs = millis();
            renderCurrentScreen();
          } else if (i == 2) {
            currentScreen = SCREEN_TIMER;
            lastTimerDrawMs = millis();
            renderCurrentScreen();
          } else if (i == 3) {
            currentScreen = SCREEN_FLASHLIGHT;
            flashlightSliderDragging = false;
            renderCurrentScreen();
          } else if (i == 4) {
            currentScreen = SCREEN_SOS;
            startSosSignal();
            renderCurrentScreen();
          } else if (i == 5) {
            currentScreen = SCREEN_MORSE;
            stopMorsePlayback();
            renderCurrentScreen();
          } else if (i == 6) {
            testWatchEnter();
            currentScreen = SCREEN_TEST_WATCH;
            renderCurrentScreen();
          } else if (i == 7) {
            currentScreen = SCREEN_PAINT;
            paintDrawing = false;
            paintLastX = -1;
            paintLastY = -1;
            loadPaintFromFlash();
            renderCurrentScreen();
          } else if (i == 8) {
            currentScreen = SCREEN_ACCEL_SPEC;
            startAccelSpectrometer();
            renderCurrentScreen();
          }
          break;
        }
      }
    }
    // Handle taps on main menu page 5 items (Bluetooth keyboard, Bluetooth mouse, Bluetooth presenter, ..., Wi-Fi SDR)
    else if (mainMenuPage == 4) {
      for (int8_t i = 0; i < 9; i++) {
        if (MENU_LABELS_PAGE5[i][0] == '\0') continue;
        if (isMainMenuItemHit(4, i, x, y)) {
          if (!isMainMenuIconEnabled(4, i)) break;
          if (i == 0) {
            currentScreen = SCREEN_BT_KEYBOARD;
            requestBleHidKeyboardStart();
            renderCurrentScreen();
          } else if (i == 1) {
            currentScreen = SCREEN_BT_MOUSE;
            requestBleHidMouseStart();
            renderCurrentScreen();
          } else if (i == 2) {
            currentScreen = SCREEN_BT_PRESENTER;
            requestBleHidPresenterStart();
            renderCurrentScreen();
          } else if (i == 3) {
            colorTableSelected = -1;
            currentScreen = SCREEN_COLOR_TABLE;
            renderCurrentScreen();
          } else if (i == 4) {
            currentScreen = SCREEN_RESISTOR_TABLE;
            renderCurrentScreen();
          } else if (i == 5) {
            currentScreen = SCREEN_VOLTAGE_DIVIDER;
            renderCurrentScreen();
          } else if (i == 6) {
            currentScreen = SCREEN_NOTE_CHART;
            stopNoteChartTone();
            renderCurrentScreen();
          } else if (i == 7) {
            currentScreen = SCREEN_PCB_TRACE;
            renderCurrentScreen();
          } else if (i == 8) {
            currentScreen = SCREEN_WIFI_SDR;
            startWifiSdr();
            renderCurrentScreen();
          }
          break;
        }
      }
    }
    // Handle taps on main menu page 6 items (Wi-Fi CSI, Wi-Fi AP, NASA EPIC photo, GPS SDR, Lora SDR)
    else if (mainMenuPage == 5) {
      for (int8_t i = 0; i < 9; i++) {
        if (MENU_LABELS_PAGE6[i][0] == '\0') continue;
        if (isMainMenuItemHit(5, i, x, y)) {
          if (!isMainMenuIconEnabled(5, i)) break;
          if (i == 0) {
            currentScreen = SCREEN_WIFI_CSI;
            wifiCsiMode = WIFI_CSI_MODE_PROMISC; // Default to Promiscuous mode on launch
            startWifiCsi();
            renderCurrentScreen();
          } else if (i == 1) {
            wifiApView = WIFI_AP_VIEW_MAIN;
            wifiApKbHint[0] = '\0';
            currentScreen = SCREEN_WIFI_AP;
            renderCurrentScreen();
          } else if (i == 2) {
            stopTouchVibrationNow();
            nasaEpicView = NASA_EPIC_VIEW_PHOTO;
            currentScreen = SCREEN_NASA_EPIC;
            requestNasaEpicFetch();
            renderCurrentScreen();
          } else if (i == 3) {
            // Launch GPS SDR ONLY when GPS power is enabled in Settings
            if (settingPowerGps && startGpsSdr()) {
              currentScreen = SCREEN_GPS_SDR;
              renderCurrentScreen();
            }
          } else if (i == 4) {
            // Launch Lora SDR ONLY when LoRa power is enabled in Settings
            if (settingPowerLora && startLoraSdr()) {
              currentScreen = SCREEN_LORA_SDR;
              renderCurrentScreen();
            }
          } else if (i == 5) {
            stopDtmfTablePlayback();
            currentScreen = SCREEN_DTMF_TABLE;
            renderCurrentScreen();
          } else if (i == 6) {
            currentScreen = SCREEN_DTMF_DECODER;
            startDtmfDecoder();
            renderCurrentScreen();
          } else if (i == 7) {
            currentScreen = SCREEN_MORSE_DECODER;
            startMorseDecoder();
            renderCurrentScreen();
          } else if (i == 8) {
            stdModelView = STD_MODEL_VIEW_TABLE;
            stdModelPage = 0;
            stdModelSelectedIdx = -1;
            currentScreen = SCREEN_STANDARD_MODEL;
            renderCurrentScreen();
          }
          break;
        }
      }
    }
    else if (mainMenuPage == 6) {
      for (int8_t i = 0; i < 9; i++) {
        if (MENU_LABELS_PAGE7[i][0] == '\0') continue;
        if (isMainMenuItemHit(6, i, x, y)) {
          if (!isMainMenuIconEnabled(6, i)) break;
          if (i == 0) {
            chessResetGame();
            currentScreen = SCREEN_CHESS;
            renderCurrentScreen();
          } else if (i == 1) {
            checkersResetGame();
            currentScreen = SCREEN_CHECKERS;
            renderCurrentScreen();
          } else if (i == 2) {
            pacmanResetGame();
            currentScreen = SCREEN_PACMAN;
            renderCurrentScreen();
          } else if (i == 3) {
            arkanoidResetGame();
            currentScreen = SCREEN_ARKANOID;
            renderCurrentScreen();
          } else if (i == 4) {
            flappyResetGame();
            currentScreen = SCREEN_FLAPPY_BIRD;
            renderCurrentScreen();
          } else if (i == 5) {
            invadersResetGame();
            currentScreen = SCREEN_SPACE_INVADERS;
            renderCurrentScreen();
          } else if (i == 6) {
            tetrisResetGame();
            currentScreen = SCREEN_TETRIS;
            renderCurrentScreen();
          } else if (i == 7) {
            wasteladResetGame();
            currentScreen = SCREEN_WASTELAD;
            renderCurrentScreen();
          } else if (i == 8) {
            atomicCommandResetGame();
            currentScreen = SCREEN_ATOMIC_COMMAND;
            renderCurrentScreen();
          }
          break;
        }
      }
    }
    else if (mainMenuPage == 7) {
      for (int8_t i = 0; i < 9; i++) {
        if (MENU_LABELS_PAGE8[i][0] == '\0') continue;
        if (isMainMenuItemHit(7, i, x, y)) {
          if (!isMainMenuIconEnabled(7, i)) break;
          if (i == 0) {
            zetaInvadersResetGame();
            currentScreen = SCREEN_ZETA_INVADERS;
            renderCurrentScreen();
          } else if (i == 1) {
            grognakResetGame();
            currentScreen = SCREEN_GROGNAK;
            renderCurrentScreen();
          } else if (i == 2) {
            automatronResetGame();
            currentScreen = SCREEN_AUTOMATRON;
            renderCurrentScreen();
          } else if (i == 3) {
            nukaTapperResetGame();
            currentScreen = SCREEN_NUKA_TAPPER;
            renderCurrentScreen();
          } else if (i == 4) {
            enterOpenStreetMapScreen();
            renderCurrentScreen();
          } else if (i == 5) {
            currentScreen = SCREEN_TV_OUT;
            renderCurrentScreen();
          } else if (i == 6) {
            enterVoiceRecorderScreen();
            renderCurrentScreen();
          }
          break;
        }
      }
    }
  }
  else if (currentScreen == SCREEN_CALENDAR) {
    handleCalendarScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_CLOCK) {
    handleClockScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_GPS) {
    handleGpsScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_CALC) {
    handleCalcScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_EARTH) {
    handleEarthScreenTap(x, y);
    return;
  }
  else if (currentScreen == SCREEN_STEPS) {
    handleStepsScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_IR) {
    handleIrScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_INCLINOMETER) {
    handleInclinometerScreenTap(x, y);
    return;
  }
  else if (currentScreen == SCREEN_WIFI_CONNECT) {
    handleWifiConnectScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WIFI_LIST) {
    handleWifiListScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_SETTINGS) {
    handleSettingsScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ASCII) {
    handleAsciiTableScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_TEMP) {
    handleTempSensorScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_PERIODIC) {
    handlePeriodicTableScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_E_ADDITIVES) {
    handleEAdditivesScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WIFI_ANALYZER) {
    handleWifiAnalyzerScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ABOUT_FW) {
    handleAboutFirmwareScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WIFI_JAM) {
    handleWifiJamScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ACCEL) {
    handleAccelSensorScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WIFI_INFO) {
    handleWifiInfoScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_SOUND_SPEC) {
    handleSoundSpectrometerScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_SOUND_GEN) {
    handleSoundGeneratorScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_HOSTS_SCAN) {
    handleHostsScanScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_BT_SCAN) {
    handleBluetoothScanScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WEATHER) {
    handleWeatherScreenTap(x, y);
    return;
  }
  else if (currentScreen == SCREEN_SUN_ACTIVITY) {
    handleSunActivityScreenTap(x, y);
    return;
  }
  else if (currentScreen == SCREEN_SYSTEM_INFO) {
    handleSystemInfoScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ALARM) {
    handleAlarmScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_STOPWATCH) {
    handleStopwatchScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_TIMER) {
    handleTimerScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_FLASHLIGHT) {
    handleFlashlightScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_SOS) {
    handleSosScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_MORSE) {
    handleMorseCodeScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_TETRIS) {
    handleTetrisScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_PAINT) {
    handlePaintScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ACCEL_SPEC) {
    handleAccelSpectrometerScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_BT_KEYBOARD) {
    handleBtKeyboardScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_BT_PRESENTER) {
    handleBtPresenterScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_COLOR_TABLE) {
    handleColorTableScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_RESISTOR_TABLE) {
    handleResistorTableScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_VOLTAGE_DIVIDER) {
    handleVoltageDividerScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_NOTE_CHART) {
    handleNoteChartScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_PCB_TRACE) {
    handlePcbTraceScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WIFI_SDR) {
    handleWifiSdrScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WIFI_CSI) {
    handleWifiCsiScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WIFI_AP) {
    handleWifiApScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_NASA_EPIC) {
    handleNasaEpicScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_GPS_SDR) {
    handleGpsSdrScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_LORA_SDR) {
    handleLoraSdrScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_DTMF_TABLE) {
    handleDtmfTableScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_DTMF_DECODER) {
    handleDtmfDecoderScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_MORSE_DECODER) {
    handleMorseDecoderScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_STANDARD_MODEL) {
    handleStandardModelScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_BT_MOUSE) {
    handleBtMouseScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_CHESS) {
    handleChessScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_CHECKERS) {
    handleCheckersScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_PACMAN) {
    handlePacmanScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ARKANOID) {
    handleArkanoidScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_FLAPPY_BIRD) {
    handleFlappyBirdScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_SPACE_INVADERS) {
    handleSpaceInvadersScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_TEST_WATCH) {
    handleTestWatchScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_WASTELAD) {
    handleWasteladScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ATOMIC_COMMAND) {
    handleAtomicCommandScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_ZETA_INVADERS) {
    handleZetaInvadersScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_GROGNAK) {
    handleGrognakScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_AUTOMATRON) {
    handleAutomatronScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_NUKA_TAPPER) {
    handleNukaTapperScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_OPENSTREETMAP) {
    handleOpenStreetMapScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_TV_OUT) {
    handleTvOutScreenTap(x, y);
  }
  else if (currentScreen == SCREEN_VOICE_RECORDER) {
    handleVoiceRecorderScreenTap(x, y);
  }
}

// ============================================================================
// 9. BACKLIGHT, LIGHT SLEEP POWER MANAGEMENT, AND TOUCHSCREEN
// ============================================================================

// Put ST7789V display controller into sleep mode (DISPOFF + SLPIN)
void putDisplayToSleep() {
  tft.setBrightness(BRIGHTNESS_OFF);
  if (!displaySleeping) {
    tft.sleep();
    displaySleeping = true;
  }
}

// Wake ST7789V display controller from sleep mode (SLPOUT + DISPON)
void wakeDisplayFromSleep() {
  if (displaySleeping) {
    tft.wakeup();
    delay(20);
    displaySleeping = false;
  }
}

// Power down Wi-Fi and Bluetooth radios cleanly before ESP32 Light Sleep
void disableRadiosForLightSleep() {
  if (bleHidKbActive) {
    stopBleHidKeyboard();
  }
  if (bleHidMouseActive) {
    stopBleHidMouse();
  }
  if (btScanRunning) {
    btScanRunning = false;
    btScanPending = false;
  }
  if (BLEDevice::getInitialized()) {
    BLEScan* pScan = BLEDevice::getScan();
    if (pScan != NULL) {
      pScan->stop();
      pScan->clearResults();
    }
    BLEDevice::stopAdvertising();
    BLEDevice::deinit(false);
    delay(20);
  }
  bleStackInitialized = false;
  btStop();

  if (wifiJamActive) {
    stopWifiJamDetect();
  }
  if (wifiSdrActive) {
    stopWifiSdr();
  }
  if (wifiCsiActive) {
    stopWifiCsi();
  }
  if (wifiApActive) {
    stopWifiAp();
  }
  if (gpsSdrActive) {
    stopGpsSdr();
  }
  if (loraSdrActive) {
    stopLoraSdr();
  }
  stopNoteChartTone();
  stopSoundGenerator();
  stopCwToneAudio();
  stopGameSfx();
  stopDtmfTablePlayback();
  stopDtmfDecoder();
  stopMorseDecoder();
  stopVoiceRecorderAll();
  testWatchStopAll();
  if (tvOutEnabled) {
    stopTvOutMode();
  }

  wifiBgScanning = false;
  WiFi.scanDelete();
  WiFi.disconnect(true, false);
  esp_wifi_stop();
  WiFi.mode(WIFI_OFF);
  wifiInfoConnected = false;
}

// Compute microseconds until next pending Timer or Alarm check (0 if none active)
uint64_t computeNextAlertWakeUs() {
  uint32_t now = millis();
  uint64_t bestMs = 0;

  if (timerRunning) {
    int32_t rem = (int32_t)(timerEndMs - now);
    uint64_t remMs = (rem > 250) ? (uint64_t)rem : 250ULL;
    bestMs = remMs;
  }

  for (uint8_t i = 0; i < ALARM_COUNT; i++) {
    if (!alarms[i].enabled) continue;
    uint64_t candMs = 30000ULL; // Wake every 30 s to verify RTC minute match when an alarm is armed
    if (alarms[i].snoozePending) {
      int32_t rem = (int32_t)(alarms[i].snoozeTargetMs - now);
      candMs = (rem > 250) ? (uint64_t)rem : 250ULL;
    }
    if (bestMs == 0 || candMs < bestMs) {
      bestMs = candMs;
    }
  }

  return bestMs * 1000ULL;
}

// Enter ESP32-S3 Light Sleep in BL_STATE_OFF with display sleep, FT6336U Monitor Mode,
// Wi-Fi/BT off, USB Serial off, and AXP2101 DLDO1/ALDO4/BLDO2 off (preserving GPS BLDO1 if enabled)
void enterDisplayOffLightSleep() {
  stopTouchVibrationNow();
  saveStepCountToFlash(false);

  // 1. Put ST7789V display controller into sleep mode
  putDisplayToSleep();

  // 2. Disable Wi-Fi and Bluetooth completely for lowest Light Sleep current
  disableRadiosForLightSleep();

  // 3. Switch FT6336U into Monitor Mode (or Hibernate if touch wake is disabled)
  bool useTouchWake  = settingWakeOnTouch;
  bool useBmaWake    = settingWakeOnBma423;
  bool useButtonWake = settingWakeOnButton;
  if (!useTouchWake && !useBmaWake && !useButtonWake) {
    useButtonWake = true;
  }

  if (useTouchWake) {
    setTouchMonitorMode();
  } else {
    setTouchHibernateMode();
  }

  // 4. Configure BMA423 INT1 (IO14), enable sleep step counting (ASIC or 25 Hz 1024 B FIFO), clear status
  configureBma423WakeInterrupt();
  bma423EnterSleepStepMode();
  if (bma423Ready) {
    (void)readRegI2C(Wire, bma423Addr, BMA423_REG_INT_STATUS_0);
  }

  // 5. Power down AXP2101 DLDO1, ALDO4, BLDO2 rails (preserving GPS BLDO1 if enabled in Settings)
  applyAxp2101LightSleepRails();

  // 6. Disable USB Serial before Light Sleep
  Serial.flush();
  Serial.end();

  // 7. Configure GPIO Light Sleep wake-up lines (all active LOW with internal pull-up)
  gpio_wakeup_disable((gpio_num_t)TOUCH_INT_PIN);
  gpio_wakeup_disable((gpio_num_t)BMA423_INT_PIN);
  gpio_wakeup_disable((gpio_num_t)WAKE_BUTTON_PIN);

  if (useTouchWake) {
    pinMode(TOUCH_INT_PIN, INPUT_PULLUP);
    gpio_wakeup_enable((gpio_num_t)TOUCH_INT_PIN, GPIO_INTR_LOW_LEVEL);
  }
  if (useBmaWake) {
    pinMode(BMA423_INT_PIN, INPUT_PULLUP);
    gpio_wakeup_enable((gpio_num_t)BMA423_INT_PIN, GPIO_INTR_LOW_LEVEL);
  }
  if (useButtonWake) {
    pinMode(WAKE_BUTTON_PIN, INPUT_PULLUP);
    gpio_wakeup_enable((gpio_num_t)WAKE_BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
  }
  esp_sleep_enable_gpio_wakeup();

  // 8. Sleep loop: remain in Light Sleep until a valid wake condition occurs
  bool wokeValid = false;
  uint16_t sleepFifoDrainCycles = 0;
  while (!wokeValid) {
    // Wait for any currently-held wake pin (e.g., IO0 sleep button or touch) to release HIGH before arming LOW-level sleep
    uint32_t settleStart = millis();
    while (millis() - settleStart < 2000UL) {
      bool anyLow = false;
      if (useTouchWake && digitalRead(TOUCH_INT_PIN) == LOW) anyLow = true;
      if (useButtonWake && digitalRead(WAKE_BUTTON_PIN) == LOW) anyLow = true;
      if (!anyLow) break;
      delay(5);
    }

    // Arm timer wakeup for countdown Timer/Alarm and/or 4.0 s BMA423 hardware FIFO step drain
    uint64_t nextAlertUs = computeNextAlertWakeUs();
    uint64_t wakeTimerUs = nextAlertUs;
    if (bma423SleepFifoActive) {
      if (wakeTimerUs == 0 || wakeTimerUs > BMA423_SLEEP_FIFO_WAKE_US) {
        wakeTimerUs = BMA423_SLEEP_FIFO_WAKE_US;
      }
    }
    if (wakeTimerUs > 0) {
      esp_sleep_enable_timer_wakeup(wakeTimerUs);
    } else {
      esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    }

    esp_light_sleep_start();

    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    if (cause == ESP_SLEEP_WAKEUP_TIMER) {
      // Silently drain BMA423 1024-byte hardware FIFO and count steps without waking screen or radios
      if (bma423SleepFifoActive) {
        drainBma423SleepFifoAndCountSteps();
        sleepFifoDrainCycles++;
        if (sleepFifoDrainCycles >= 150) {
          sleepFifoDrainCycles = 0;
          saveStepCountToFlash(false);
        }
      }
      if (nextAlertUs > 0) {
        readRTC(rtcTime);
        updateAlarmAndTimer();
        if (activeAlertType != ALERT_NONE) {
          wokeValid = true;
        }
      }
    }
    else if (cause == ESP_SLEEP_WAKEUP_GPIO) {
      if (bma423SleepFifoActive) {
        drainBma423SleepFifoAndCountSteps();
      }
      if (useButtonWake && digitalRead(WAKE_BUTTON_PIN) == LOW) {
        delay(25);
        wokeValid = true;
      }
      else if (useBmaWake && digitalRead(BMA423_INT_PIN) == LOW) {
        if (bma423Ready) {
          (void)readRegI2C(Wire, bma423Addr, BMA423_REG_INT_STATUS_0);
        }
        wokeValid = true;
      }
      else if (useTouchWake && digitalRead(TOUCH_INT_PIN) == LOW) {
        uint8_t requiredTaps = (settingWakeTapCount == 3) ? 3 : 2;
        if (detectMultiTapOnTouchInt(requiredTaps)) {
          wokeValid = true;
        }
      }
    }
  }

  // 9. Restore active state, AXP2101 rails, DRV2605L, and USB Serial after valid wake-up
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  gpio_wakeup_disable((gpio_num_t)TOUCH_INT_PIN);
  gpio_wakeup_disable((gpio_num_t)BMA423_INT_PIN);
  gpio_wakeup_disable((gpio_num_t)WAKE_BUTTON_PIN);

  applyAxp2101PowerSettings();
  delay(15);
  reinitDRV2605LAfterSleep();
  applyCpuFrequencySetting();
  Serial.begin(115200);

  setTouchActiveMode();
  wakeDisplayFromSleep();

  // Sync RTC, battery, and BMA423 steps accumulated during Light Sleep (FIFO or ASIC hardware pedometer)
  readRTC(rtcTime);
  batteryPercent  = readBatteryPercent();
  batteryCharging = readBatteryCharging();
  enforceTvOutChargingSafety();
  bma423ExitSleepStepMode();

  blState           = BL_STATE_FULL;
  lastTouchMs       = millis();
  lastRtcReadMs     = lastTouchMs;
  wakeTapCounter    = 0;
  waitingSecondTap  = false;
  touchWasPressed   = (digitalRead(TOUCH_INT_PIN) == LOW);
  wakeBtnWasPressed = (digitalRead(WAKE_BUTTON_PIN) == LOW);
  wakeBtnLastEdgeMs = lastTouchMs;

  if (currentScreen == SCREEN_WIFI_SDR && settingWifiEnabled) {
    startWifiSdr();
  }
  if (currentScreen == SCREEN_WIFI_CSI && settingWifiEnabled) {
    startWifiCsi();
  }
  if (currentScreen == SCREEN_GPS_SDR && settingPowerGps) {
    startGpsSdr();
  }
  if (currentScreen == SCREEN_LORA_SDR && settingPowerLora) {
    startLoraSdr();
  }

  renderCurrentScreen();
  tft.setBrightness(getFullBrightnessPwm());

  // Re-enable Wi-Fi STA for background auto-reconnect only when Wi-Fi is globally enabled
  if (settingWifiEnabled && settingWifiAutoConnect && savedWifiCount > 0 &&
      currentScreen != SCREEN_WIFI_SDR &&
      currentScreen != SCREEN_WIFI_AP &&
      !(currentScreen == SCREEN_WIFI_CSI && wifiCsiMode == WIFI_CSI_MODE_PROMISC)) {
    WiFi.mode(WIFI_STA);
    lastWifiAutoCheckMs = 0;
  }
}

void updateTouchAndBacklight() {
  uint32_t now = millis();
  int16_t tx = 0, ty = 0;
  bool isPressed = getTouchPoint(tx, ty);

  // 1. Touch press edge (new contact)
  if (isPressed && !touchWasPressed) {
    touchWasPressed = true;
    prevTouchX = tx;
    prevTouchY = ty;

    if (blState == BL_STATE_OFF) {
      uint8_t requiredTaps = (settingWakeTapCount == 3) ? 3 : 2;
      if (wakeTapCounter == 0 || (now - lastWakeTapMs > DOUBLE_TAP_MAX_MS)) {
        wakeTapCounter = 1;
        firstWakeTapMs = now;
        lastWakeTapMs = now;
        waitingSecondTap = true;
      } else {
        uint32_t dt = now - lastWakeTapMs;
        if (dt >= DOUBLE_TAP_MIN_MS && dt <= DOUBLE_TAP_MAX_MS) {
          wakeTapCounter++;
          lastWakeTapMs = now;
          if (wakeTapCounter >= requiredTaps) {
            if (touchInMonitorMode) setTouchActiveMode();
            wakeDisplayFromSleep();
            blState = BL_STATE_FULL;
            lastTouchMs = now;
            wakeTapCounter = 0;
            waitingSecondTap = false;
            renderCurrentScreen();
            tft.setBrightness(getFullBrightnessPwm());
          }
        } else if (dt > DOUBLE_TAP_MAX_MS) {
          wakeTapCounter = 1;
          firstWakeTapMs = now;
          lastWakeTapMs = now;
          waitingSecondTap = true;
        }
      }
    }
    else if (blState == BL_STATE_HALF) {
      blState = BL_STATE_FULL;
      tft.setBrightness(getFullBrightnessPwm());
      lastTouchMs = now;
      triggerTouchVibration();
      if (currentScreen == SCREEN_MAIN_MENU && settingTouchSwipe && activeAlertType == ALERT_NONE) {
        if (mainMenuSwipeAnimActive) {
          mainMenuPage = mainMenuSwipeAnimToPage;
          mainMenuSwipeAnimActive = false;
        }
        mainMenuSwipeTracking = true;
        mainMenuSwipeDragging = false;
        mainMenuSwipeOffsetX  = 0;
        mainMenuSwipeStartX = tx;
        mainMenuSwipeStartY = ty;
        mainMenuSwipeLastX  = tx;
        mainMenuSwipeLastY  = ty;
      } else {
        handleScreenTap(tx, ty);
      }
    }
    else {
      lastTouchMs = now;
      triggerTouchVibration();
      if (currentScreen == SCREEN_MAIN_MENU && settingTouchSwipe && activeAlertType == ALERT_NONE) {
        if (mainMenuSwipeAnimActive) {
          mainMenuPage = mainMenuSwipeAnimToPage;
          mainMenuSwipeAnimActive = false;
        }
        mainMenuSwipeTracking = true;
        mainMenuSwipeDragging = false;
        mainMenuSwipeOffsetX  = 0;
        mainMenuSwipeStartX = tx;
        mainMenuSwipeStartY = ty;
        mainMenuSwipeLastX  = tx;
        mainMenuSwipeLastY  = ty;
      } else {
        handleScreenTap(tx, ty);
      }
    }
  }
  // 2. Touch hold and drag (Main Menu smooth swipe, 3D Earth rotation, and Settings sliders)
  else if (isPressed && touchWasPressed && blState != BL_STATE_OFF) {
    lastTouchMs = now;
    if (blState == BL_STATE_HALF) {
      blState = BL_STATE_FULL;
      tft.setBrightness(getFullBrightnessPwm());
    }

    if (currentScreen == SCREEN_MAIN_MENU && mainMenuSwipeTracking) {
      mainMenuSwipeLastX = tx;
      mainMenuSwipeLastY = ty;
      int16_t dx = (int16_t)(tx - mainMenuSwipeStartX);
      int16_t dy = (int16_t)(ty - mainMenuSwipeStartY);
      if (!mainMenuSwipeDragging && abs(dx) >= MAIN_MENU_SWIPE_DRAG_DEADZONE && abs(dx) >= abs(dy)) {
        mainMenuSwipeDragging = true;
      }
      if (mainMenuSwipeDragging) {
        int16_t clampedDx = dx;
        if (clampedDx < -239) clampedDx = -239;
        if (clampedDx > 239)  clampedDx = 239;
        if (clampedDx != mainMenuSwipeOffsetX && (now - mainMenuSwipeLastDrawMs) >= 16UL) {
          mainMenuSwipeOffsetX = clampedDx;
          mainMenuSwipeLastDrawMs = now;
          renderCurrentScreen();
        }
      }
    }
    else if (currentScreen == SCREEN_EARTH && ty > 36) {
      handleEarthScreenDrag(tx, ty);
    }
    else if (currentScreen == SCREEN_SETTINGS && settingsView == SETTINGS_VIEW_BRIGHTNESS && settingsSliderDragging) {
      int32_t pct = (int32_t)BRIGHTNESS_MIN_PCT + ((int32_t)(tx - 22) * (100L - (int32_t)BRIGHTNESS_MIN_PCT) + 98L) / 196L;
      if (pct < BRIGHTNESS_MIN_PCT) pct = BRIGHTNESS_MIN_PCT;
      if (pct > 100) pct = 100;
      if ((uint8_t)pct != editDisplayBrightness) {
        editDisplayBrightness = (uint8_t)pct;
        tft.setBrightness(getBrightnessPwmFromPercent(editDisplayBrightness));
        renderCurrentScreen();
      }
    }
    else if (currentScreen == SCREEN_SETTINGS && settingsView == SETTINGS_VIEW_TOUCH_SENS && touchSensSliderDragging) {
      int32_t val = (int32_t)TOUCH_SENS_MIN_VAL + ((int32_t)(tx - 22) * (int32_t)(TOUCH_SENS_MAX_VAL - TOUCH_SENS_MIN_VAL) + 98L) / 196L;
      if (val < TOUCH_SENS_MIN_VAL) val = TOUCH_SENS_MIN_VAL;
      if (val > TOUCH_SENS_MAX_VAL) val = TOUCH_SENS_MAX_VAL;
      if ((uint8_t)val != editTouchSensitivity) {
        editTouchSensitivity = (uint8_t)val;
        renderCurrentScreen();
      }
    }
    else if (currentScreen == SCREEN_SETTINGS && settingsView == SETTINGS_VIEW_SOUND && soundVolSliderDragging) {
      int32_t pct = ((int32_t)(tx - 22) * 100L + 98L) / 196L;
      if (pct < 0) pct = 0;
      if (pct > 100) pct = 100;
      if ((uint8_t)pct != editSoundVolume) {
        editSoundVolume = (uint8_t)pct;
        renderCurrentScreen();
      }
    }
    else if (currentScreen == SCREEN_FLASHLIGHT && flashlightSliderDragging) {
      handleFlashlightSliderDrag(tx);
    }
    else if (currentScreen == SCREEN_PAINT && paintDrawing) {
      handlePaintScreenDrag(tx, ty);
    }
    else if (currentScreen == SCREEN_TEST_WATCH) {
      handleTestWatchTouchDrag(tx, ty);
    }
    else if (currentScreen == SCREEN_BT_MOUSE && btMouseWheelDragging) {
      int16_t dy = ty - btMouseWheelLastY;
      btMouseWheelLastY = ty;
      btMouseWheelAccumY += dy;
      bool wheelMoved = false;
      while (btMouseWheelAccumY <= -BT_MOUSE_WHEEL_DRAG_STEP_PX) {
        btMouseWheelAccumY += BT_MOUSE_WHEEL_DRAG_STEP_PX;
        sendBleHidMouseWheel(1);
        btMouseWheelDraggedSteps = true;
        wheelMoved = true;
      }
      while (btMouseWheelAccumY >= BT_MOUSE_WHEEL_DRAG_STEP_PX) {
        btMouseWheelAccumY -= BT_MOUSE_WHEEL_DRAG_STEP_PX;
        sendBleHidMouseWheel(-1);
        btMouseWheelDraggedSteps = true;
        wheelMoved = true;
      }
      if (wheelMoved) {
        renderCurrentScreen();
      }
    }
  }
  // 3. Finger release
  else if (!isPressed && touchWasPressed) {
    if (mainMenuSwipeTracking) {
      int16_t sx = mainMenuSwipeStartX;
      int16_t sy = mainMenuSwipeStartY;
      int16_t dx = mainMenuSwipeLastX - mainMenuSwipeStartX;
      int16_t dy = mainMenuSwipeLastY - mainMenuSwipeStartY;
      bool wasDragging = mainMenuSwipeDragging;
      int16_t curOffX  = mainMenuSwipeOffsetX;
      mainMenuSwipeTracking = false;
      mainMenuSwipeDragging = false;
      mainMenuSwipeStartX = -1;
      mainMenuSwipeStartY = -1;
      mainMenuSwipeLastX  = -1;
      mainMenuSwipeLastY  = -1;
      if (currentScreen == SCREEN_MAIN_MENU && settingTouchSwipe && activeAlertType == ALERT_NONE &&
          abs(dx) >= MAIN_MENU_SWIPE_MIN_DX && ((int32_t)abs(dx) * 10L > (int32_t)abs(dy) * 12L)) {
        if (dx < 0) {
          uint8_t nextPage = (uint8_t)((mainMenuPage + 1) % MAIN_MENU_PAGE_COUNT);
          startMainMenuSwipeAnim(mainMenuPage, nextPage, curOffX, -240);
        } else {
          uint8_t prevPage = (uint8_t)((mainMenuPage + MAIN_MENU_PAGE_COUNT - 1) % MAIN_MENU_PAGE_COUNT);
          startMainMenuSwipeAnim(mainMenuPage, prevPage, curOffX, 240);
        }
      } else if (wasDragging && curOffX != 0) {
        // Snap smoothly back to current page if drag did not cross threshold
        startMainMenuSwipeAnim(mainMenuPage, mainMenuPage, curOffX, 0);
      } else if (sx >= 0 && sy >= 0) {
        mainMenuSwipeOffsetX = 0;
        handleScreenTap(sx, sy);
      }
    }
    if (currentScreen == SCREEN_BT_MOUSE && btMouseWheelDragging) {
      btMouseWheelDragging = false;
      if (!btMouseWheelDraggedSteps && prevTouchY >= 105 && prevTouchY <= 198) {
        sendBleHidMouseWheel((prevTouchY < 151) ? 1 : -1);
        renderCurrentScreen();
      } else {
        renderCurrentScreen();
      }
      btMouseWheelLastY        = -1;
      btMouseWheelAccumY       = 0;
      btMouseWheelDraggedSteps = false;
    }
    touchWasPressed = false;
    prevTouchX = -1;
    prevTouchY = -1;
    settingsSliderDragging   = false;
    touchSensSliderDragging  = false;
    soundVolSliderDragging   = false;
    flashlightSliderDragging = false;
    paintDrawing = false;
    paintLastX   = -1;
    paintLastY   = -1;
    if (currentScreen == SCREEN_EARTH) {
      handleEarthScreenRelease();
    }
    if (currentScreen == SCREEN_TEST_WATCH) {
      handleTestWatchTouchRelease();
    }
  }

  if (waitingSecondTap && (now - lastWakeTapMs > DOUBLE_TAP_MAX_MS)) {
    waitingSecondTap = false;
    wakeTapCounter = 0;
  }

  // Hardware user button (IO0): pressing in active mode puts the watch into BL_STATE_OFF Light Sleep
  bool wakeBtnLow = (digitalRead(WAKE_BUTTON_PIN) == LOW);
  if (!wakeBtnLow) {
    wakeBtnWasPressed = false;
  } else if (!wakeBtnWasPressed && blState != BL_STATE_OFF && (now - wakeBtnLastEdgeMs >= 35UL)) {
    delay(20);
    if (digitalRead(WAKE_BUTTON_PIN) == LOW) {
      wakeBtnWasPressed = true;
      wakeBtnLastEdgeMs = millis();
      if (activeAlertType == ALERT_NONE && (!wifiApActive || wifiApCanEnterLightSleep())) {
        blState = BL_STATE_OFF;
        waitingSecondTap = false;
        wakeTapCounter = 0;
        enterDisplayOffLightSleep();
        return;
      }
    }
  }

  // Keep display awake at max brightness during active SOS emergency beacon
  if (currentScreen == SCREEN_SOS && sosActive) {
    lastTouchMs = now;
    blState     = BL_STATE_FULL;
    tft.setBrightness(255);
    return;
  }

  // Keep display awake at chosen flashlight brightness while Flashlight is ON
  if (currentScreen == SCREEN_FLASHLIGHT && flashlightOn) {
    lastTouchMs = now;
    blState     = BL_STATE_FULL;
    tft.setBrightness(getBrightnessPwmFromPercent(flashlightBrightness));
    return;
  }

  // Prevent display from sleeping while alarm or timer alert is ringing
  if (activeAlertType != ALERT_NONE) {
    lastTouchMs = now;
    if (blState != BL_STATE_FULL) {
      wakeDisplayFromSleep();
      blState = BL_STATE_FULL;
      tft.setBrightness(getFullBrightnessPwm());
    }
    return;
  }

  // In Wi-Fi AP mode, monitor connected clients and allow Light Sleep ONLY when nobody is connected
  if (wifiApActive && !wifiApCanEnterLightSleep()) {
    lastTouchMs = now;
    if (blState == BL_STATE_HALF) {
      blState = BL_STATE_FULL;
      tft.setBrightness(getFullBrightnessPwm());
    }
    return;
  }

  // Keep display awake while Voice Recorder is actively recording or playing back
  if (voiceRecorderRecording || voiceRecorderPlaying) {
    lastTouchMs = now;
    if (blState == BL_STATE_HALF) {
      blState = BL_STATE_FULL;
      tft.setBrightness(getFullBrightnessPwm());
    }
    return;
  }

  // If 0 seconds selected, keep backlight on permanently and keep lastTouchMs fresh
  if (settingDisplayLightSec == 0) {
    lastTouchMs = millis();
    if (blState != BL_STATE_FULL) {
      wakeDisplayFromSleep();
      blState = BL_STATE_FULL;
      tft.setBrightness(getFullBrightnessPwm());
    }
    return;
  }

  // Re-sample millis() after handleScreenTap() and use wrap-safe signed delta so saving settings
  // (e.g. Display light time OK updating lastTouchMs after NVS write) can never underflow idleMs.
  uint32_t idleNow = millis();
  uint32_t idleMs  = ((int32_t)(idleNow - lastTouchMs) > 0) ? (uint32_t)(idleNow - lastTouchMs) : 0UL;
  uint32_t offMs   = (uint32_t)settingDisplayLightSec * 1000UL;
  uint32_t dimMs   = (offMs > TIMEOUT_DIM_MS) ? TIMEOUT_DIM_MS : (offMs / 2UL);

  if (blState == BL_STATE_FULL && idleMs >= dimMs && idleMs < offMs) {
    blState = BL_STATE_HALF;
    tft.setBrightness(getHalfBrightnessPwm());
  }
  else if (blState != BL_STATE_OFF && idleMs >= offMs) {
    blState = BL_STATE_OFF;
    waitingSecondTap = false;
    wakeTapCounter = 0;
    enterDisplayOffLightSleep();
  }
}

// ============================================================================
// 10. MIA-M10Q GPS RECEIVER DATA STREAM (EXTRACTED TO app_gps.h)
// ============================================================================

// ============================================================================
// 11. BOOT SPLASH SCREEN, SETUP, AND LOOP
// ============================================================================

// BOOT_SPLASH_MANUL_JPG[15325] & BOOT_SPLASH_MANUL_JPG_LEN extracted to boot_splash_manul.h

// Render full-screen 240x240 boot splash image (Manul-Picture.png) to LCD
void showBootSplashScreen() {
  canvas.fillScreen(TFT_BLACK);
  canvas.drawJpg(BOOT_SPLASH_MANUL_JPG, BOOT_SPLASH_MANUL_JPG_LEN, 0, 0);
  canvas.pushSprite(0, 0);
}

// Launch configured startup application on power-on (default: Main menu)
void launchStartApplication(uint8_t screenId) {
  if (screenId > (uint8_t)SCREEN_VOICE_RECORDER || screenId == (uint8_t)SCREEN_MAIN_MENU) {
    currentScreen = SCREEN_MAIN_MENU;
    return;
  }
  ScreenState target = (ScreenState)screenId;
  switch (target) {
    case SCREEN_CALENDAR:
      syncCalendarToRtcToday();
      currentScreen = SCREEN_CALENDAR;
      break;
    case SCREEN_CLOCK:
      isEditingClock = false;
      if (settingClockFace == CLOCK_FACE_MATRIX) initClockMatrixRain();
      currentScreen = SCREEN_CLOCK;
      break;
    case SCREEN_GPS:
      if (settingPowerGps) {
        gpsPage = 0;
        currentScreen = SCREEN_GPS;
        pollGpsUbxSystemInfo(true);
        pollGpsUbxNavStatus(true);
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_IR:
      irSettingsPage = false;
      currentScreen = SCREEN_IR;
      break;
    case SCREEN_INCLINOMETER:
      currentScreen = SCREEN_INCLINOMETER;
      lastInclDrawMs = millis();
      break;
    case SCREEN_EARTH:
      earthDragging = false;
      currentScreen = SCREEN_EARTH;
      break;
    case SCREEN_SETTINGS:
      settingsView = SETTINGS_VIEW_LIST;
      settingsScrollOffset = 0;
      currentScreen = SCREEN_SETTINGS;
      break;
    case SCREEN_WIFI_CONNECT:
      if (settingWifiEnabled) {
        currentScreen = SCREEN_WIFI_CONNECT;
        wifiView = WIFI_VIEW_LIST;
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_WIFI_LIST:
      wifiListView = WIFILIST_VIEW_LIST;
      wifiListScrollOffset = 0;
      wifiListSelectedIdx = -1;
      currentScreen = SCREEN_WIFI_LIST;
      break;
    case SCREEN_WIFI_ANALYZER:
      if (settingWifiEnabled) {
        memset(wifiAnalyzerLoad, 0, sizeof(wifiAnalyzerLoad));
        memset(wifiAnalyzerApCount, 0, sizeof(wifiAnalyzerApCount));
        wifiAnalyzerHasData = false;
        currentScreen = SCREEN_WIFI_ANALYZER;
        startWifiAnalyzerScan();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_WIFI_INFO:
      if (settingWifiEnabled) {
        wifiInfoScrollOffset = 0;
        refreshWifiInfoData();
        currentScreen = SCREEN_WIFI_INFO;
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_WIFI_JAM:
      if (settingWifiEnabled) {
        currentScreen = SCREEN_WIFI_JAM;
        startWifiJamDetect();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_HOSTS_SCAN:
      if (settingWifiEnabled) {
        currentScreen = SCREEN_HOSTS_SCAN;
        startHostsScan();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_BT_SCAN:
      currentScreen = SCREEN_BT_SCAN;
      requestBluetoothScan();
      break;
    case SCREEN_SOUND_SPEC:
      currentScreen = SCREEN_SOUND_SPEC;
      startSoundSpectrometer();
      break;
    case SCREEN_ASCII:
      asciiScrollOffset = 0;
      currentScreen = SCREEN_ASCII;
      break;
    case SCREEN_PERIODIC:
      periodicView = PERIODIC_VIEW_TABLE;
      periodicSelectedIdx = -1;
      currentScreen = SCREEN_PERIODIC;
      break;
    case SCREEN_E_ADDITIVES:
      eAddView = EADD_VIEW_LIST;
      eAddSelectedIdx = -1;
      currentScreen = SCREEN_E_ADDITIVES;
      break;
    case SCREEN_ACCEL:
      if (accelHistoryCount == 0) {
        recordAccelSample(currentAccelX, currentAccelY, currentAccelZ);
      }
      currentScreen = SCREEN_ACCEL;
      break;
    case SCREEN_SUN_ACTIVITY:
      if (settingWifiEnabled) {
        currentScreen = SCREEN_SUN_ACTIVITY;
        requestSunActivityFetch();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_WEATHER:
      if (settingWifiEnabled) {
        currentScreen = SCREEN_WEATHER;
        requestWeatherFetch();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_SYSTEM_INFO:
      sysInfoScrollOffset = 0;
      currentScreen = SCREEN_SYSTEM_INFO;
      break;
    case SCREEN_STOPWATCH:
      currentScreen = SCREEN_STOPWATCH;
      lastSwDrawMs = millis();
      break;
    case SCREEN_TIMER:
      currentScreen = SCREEN_TIMER;
      lastTimerDrawMs = millis();
      break;
    case SCREEN_FLASHLIGHT:
      currentScreen = SCREEN_FLASHLIGHT;
      flashlightSliderDragging = false;
      break;
    case SCREEN_SOS:
      currentScreen = SCREEN_SOS;
      startSosSignal();
      break;
    case SCREEN_MORSE:
      currentScreen = SCREEN_MORSE;
      stopMorsePlayback();
      break;
    case SCREEN_TEST_WATCH:
      testWatchEnter();
      currentScreen = SCREEN_TEST_WATCH;
      break;
    case SCREEN_PAINT:
      currentScreen = SCREEN_PAINT;
      paintDrawing = false;
      paintLastX = -1;
      paintLastY = -1;
      loadPaintFromFlash();
      break;
    case SCREEN_ACCEL_SPEC:
      currentScreen = SCREEN_ACCEL_SPEC;
      startAccelSpectrometer();
      break;
    case SCREEN_BT_KEYBOARD:
      currentScreen = SCREEN_BT_KEYBOARD;
      requestBleHidKeyboardStart();
      break;
    case SCREEN_BT_MOUSE:
      currentScreen = SCREEN_BT_MOUSE;
      requestBleHidMouseStart();
      break;
    case SCREEN_BT_PRESENTER:
      currentScreen = SCREEN_BT_PRESENTER;
      requestBleHidPresenterStart();
      break;
    case SCREEN_COLOR_TABLE:
      colorTableSelected = -1;
      currentScreen = SCREEN_COLOR_TABLE;
      break;
    case SCREEN_NOTE_CHART:
      currentScreen = SCREEN_NOTE_CHART;
      stopNoteChartTone();
      break;
    case SCREEN_WIFI_SDR:
      if (settingWifiEnabled) {
        currentScreen = SCREEN_WIFI_SDR;
        startWifiSdr();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_WIFI_CSI:
      if (settingWifiEnabled) {
        currentScreen = SCREEN_WIFI_CSI;
        wifiCsiMode = WIFI_CSI_MODE_PROMISC;
        startWifiCsi();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_WIFI_AP:
      if (settingWifiEnabled) {
        wifiApView = WIFI_AP_VIEW_MAIN;
        wifiApKbHint[0] = '\0';
        currentScreen = SCREEN_WIFI_AP;
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_NASA_EPIC:
      if (settingWifiEnabled) {
        nasaEpicView = NASA_EPIC_VIEW_PHOTO;
        currentScreen = SCREEN_NASA_EPIC;
        requestNasaEpicFetch();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_GPS_SDR:
      if (settingPowerGps && startGpsSdr()) {
        currentScreen = SCREEN_GPS_SDR;
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_LORA_SDR:
      if (settingPowerLora && startLoraSdr()) {
        currentScreen = SCREEN_LORA_SDR;
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_DTMF_TABLE:
      stopDtmfTablePlayback();
      currentScreen = SCREEN_DTMF_TABLE;
      break;
    case SCREEN_DTMF_DECODER:
      currentScreen = SCREEN_DTMF_DECODER;
      startDtmfDecoder();
      break;
    case SCREEN_MORSE_DECODER:
      currentScreen = SCREEN_MORSE_DECODER;
      startMorseDecoder();
      break;
    case SCREEN_STANDARD_MODEL:
      stdModelView = STD_MODEL_VIEW_TABLE;
      stdModelPage = 0;
      stdModelSelectedIdx = -1;
      currentScreen = SCREEN_STANDARD_MODEL;
      break;
    case SCREEN_CHESS:
      chessResetGame();
      currentScreen = SCREEN_CHESS;
      break;
    case SCREEN_CHECKERS:
      checkersResetGame();
      currentScreen = SCREEN_CHECKERS;
      break;
    case SCREEN_PACMAN:
      pacmanResetGame();
      currentScreen = SCREEN_PACMAN;
      break;
    case SCREEN_ARKANOID:
      arkanoidResetGame();
      currentScreen = SCREEN_ARKANOID;
      break;
    case SCREEN_FLAPPY_BIRD:
      flappyResetGame();
      currentScreen = SCREEN_FLAPPY_BIRD;
      break;
    case SCREEN_SPACE_INVADERS:
      invadersResetGame();
      currentScreen = SCREEN_SPACE_INVADERS;
      break;
    case SCREEN_TETRIS:
      tetrisResetGame();
      currentScreen = SCREEN_TETRIS;
      break;
    case SCREEN_WASTELAD:
      wasteladResetGame();
      currentScreen = SCREEN_WASTELAD;
      break;
    case SCREEN_ATOMIC_COMMAND:
      atomicCommandResetGame();
      currentScreen = SCREEN_ATOMIC_COMMAND;
      break;
    case SCREEN_ZETA_INVADERS:
      zetaInvadersResetGame();
      currentScreen = SCREEN_ZETA_INVADERS;
      break;
    case SCREEN_GROGNAK:
      grognakResetGame();
      currentScreen = SCREEN_GROGNAK;
      break;
    case SCREEN_AUTOMATRON:
      automatronResetGame();
      currentScreen = SCREEN_AUTOMATRON;
      break;
    case SCREEN_NUKA_TAPPER:
      nukaTapperResetGame();
      currentScreen = SCREEN_NUKA_TAPPER;
      break;
    case SCREEN_OPENSTREETMAP:
      if (settingWifiEnabled) {
        enterOpenStreetMapScreen();
      } else {
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_TV_OUT:
      if (!batteryCharging) {
        currentScreen = SCREEN_TV_OUT;
      } else {
        stopTvOutMode();
        currentScreen = SCREEN_MAIN_MENU;
      }
      break;
    case SCREEN_VOICE_RECORDER:
      enterVoiceRecorderScreen();
      break;
    default:
      currentScreen = target;
      break;
  }
}

void setup() {
  // Lower ESP32-S3 CPU clock to 80 MHz initially, then apply saved CPU frequency setting
  setCpuFrequencyMhz(ACTIVE_CPU_FREQ_MHZ);
  Serial.begin(115200);

  // 0. Load saved watch settings from Flash and apply configured CPU clock (80/160/240 MHz)
  loadWatchSettings();
  applyCpuFrequencySetting();

  // 1. Start system I2C0 bus (AXP2101, PCF8563, DRV2605L, BMA423)
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  initAXP2101();

  // 2. Initialize display and show Manul boot splash for 1 second (with 250 ms vibration)
  tft.init();
  tft.setBrightness(getFullBrightnessPwm());
  canvas.setColorDepth(16);
  // Offload 115 KB framebuffer to PSRAM when available so internal DRAM stays free for BLE HID + Wi-Fi
  if (psramFound()) {
    canvas.setPsram(true);
  }
  if (canvas.createSprite(240, 240) == NULL) {
    canvas.setPsram(false);
    canvas.createSprite(240, 240);
  }
  showBootSplashScreen();
  uint32_t bootSplashStartMs = millis();

  // 3. Initialize DRV2605L haptic driver and buzz for 250 ms while boot splash is visible
  initDRV2605L();

  // 4. Configure BMA423 INT1 (IO14) & wake button (IO0) and initialize BMA423 hardware pedometer
  pinMode(BMA423_INT_PIN, INPUT_PULLUP);
  pinMode(WAKE_BUTTON_PIN, INPUT_PULLUP);
  initBMA423();

  // 5. Set safe initial level on IR LED pin (GPIO2 -> Q15 MMBT3904) and configure LEDC PWM after tft.init()
  pinMode(IR_SEND_PIN, OUTPUT);
  digitalWrite(IR_SEND_PIN, LOW);
  initIrLedc(irCarrierKhz);
  tft.setBrightness(getFullBrightnessPwm());

  // 6. Start secondary I2C1 bus and initialize FT6236/FT6336U touchscreen (with saved sensitivity)
  pinMode(TOUCH_INT_PIN, INPUT_PULLUP);
  Wire1.begin(TOUCH_SDA_PIN, TOUCH_SCL_PIN, 400000);
  initTouchScreen();

  // 7. Configure GPS UART (38400 baud when GPS enabled, Hi-Z INPUT when disabled in Settings)
  applyGpsUartState();

  // 8. Initial read of RTC time, battery level/charging, and ESP32/BMA423/AXP2101 temperature sensors
  readRTC(rtcTime);
  syncCalendarToRtcToday();
  batteryPercent  = readBatteryPercent();
  batteryCharging = readBatteryCharging();
  enforceTvOutChargingSafety();
  recordEsp32TempSample();

  // 9. Apply global Wi-Fi power setting (STA if enabled, OFF if disabled) and load saved networks
  loadSavedWifiCredentials();
  applyWifiPowerState();

  // Keep Manul boot splash on screen for a full 1 second (1000 ms) total
  while (millis() - bootSplashStartMs < BOOT_SPLASH_MS) {
    delay(10);
  }

  lastTouchMs         = millis();
  lastRtcReadMs       = millis();
  lastWifiAutoCheckMs = millis();
  lastStepSaveMs      = millis();

  // Launch configured startup application (default: Main menu) and render initial screen
  launchStartApplication(settingStartApp);
  renderCurrentScreen();
}

void loop() {
  // Stop short touch vibration pulse on schedule
  updateTouchVibration();

  // Continuously read data stream from GPS receiver
  updateGPS();

  // Background step counting from BMA423 sensor
  updateStepCounter();

  // Process touchscreen input and backlight state machine
  updateTouchAndBacklight();

  // Monitor Wi-Fi connection and background 1-minute auto-reconnect
  updateWifiAutoAndConnect();

  // Background check for 2 alarms, Snooze, and countdown timer (with screen wake)
  updateAlarmAndTimer();

  // Continuous SOS signal scheduler (sound + screen strobe + DRV2605L motor)
  if (currentScreen == SCREEN_SOS && sosActive) {
    updateSosSignal();
  }
  // Active Morse code letter playback scheduler
  if (currentScreen == SCREEN_MORSE && morsePlayingIdx >= 0) {
    updateMorsePlayback();
  }
  // Tetris gravity drop scheduler
  if (currentScreen == SCREEN_TETRIS && !tetrisPaused && !tetrisGameOver && blState != BL_STATE_OFF) {
    updateTetrisGame();
  }
  // Chess AI turn scheduler
  if (currentScreen == SCREEN_CHESS && chessAiPending && chessStatus == CHESS_STATUS_PLAYING && blState != BL_STATE_OFF) {
    updateChessGame();
  }
  // Checkers AI turn scheduler
  if (currentScreen == SCREEN_CHECKERS && checkersAiPending && checkersStatus == CHECKERS_STATUS_PLAYING && blState != BL_STATE_OFF) {
    updateCheckersGame();
  }
  // Pac-Man game tick scheduler
  if (currentScreen == SCREEN_PACMAN && !pacPaused && !pacGameOver && blState != BL_STATE_OFF) {
    updatePacmanGame();
  }
  // Arkanoid physics tick scheduler
  if (currentScreen == SCREEN_ARKANOID && !arkPaused && !arkGameOver && blState != BL_STATE_OFF) {
    updateArkanoidGame();
  }
  // Flappy Bird physics tick scheduler
  if (currentScreen == SCREEN_FLAPPY_BIRD && !flpPaused && !flpGameOver && blState != BL_STATE_OFF) {
    updateFlappyBirdGame();
  }
  // Space Invaders simulation tick scheduler
  if (currentScreen == SCREEN_SPACE_INVADERS && !invPaused && !invGameOver && blState != BL_STATE_OFF) {
    updateSpaceInvadersGame();
  }
  // Wastelad RPG overworld tick scheduler
  if (currentScreen == SCREEN_WASTELAD && !wstPaused && !wstGameOver && blState != BL_STATE_OFF) {
    updateWasteladGame();
  }
  // Atomic Command missile defense tick scheduler
  if (currentScreen == SCREEN_ATOMIC_COMMAND && !atcPaused && !atcGameOver && blState != BL_STATE_OFF) {
    updateAtomicCommandGame();
  }
  // Zeta Invaders alien defense tick scheduler
  if (currentScreen == SCREEN_ZETA_INVADERS && !zetPaused && !zetGameOver && blState != BL_STATE_OFF) {
    updateZetaInvaders();
  }
  // Grognak & the Ruby Ruins RPG tick scheduler
  if (currentScreen == SCREEN_GROGNAK && !grgPaused && !grgGameOver && blState != BL_STATE_OFF) {
    updateGrognak();
  }
  // Automatron arena shooter tick scheduler
  if (currentScreen == SCREEN_AUTOMATRON && !autPaused && !autGameOver && blState != BL_STATE_OFF) {
    updateAutomatron();
  }
  // Nuka Tapper arcade bartender tick scheduler
  if (currentScreen == SCREEN_NUKA_TAPPER && !nukPaused && !nukGameOver && blState != BL_STATE_OFF) {
    updateNukaTapper();
  }
  // Test watch diagnostics scheduler (vibromotor pulses & speaker frequency sweep)
  if (currentScreen == SCREEN_TEST_WATCH && blState != BL_STATE_OFF) {
    updateTestWatch();
  }
  // Clock Matrix watch-face digital rain scheduler
  if (currentScreen == SCREEN_CLOCK && blState != BL_STATE_OFF) {
    updateClockScreen();
  }
  // Hide Paint "SAVED TO FLASH" banner after 1.6 s
  if (currentScreen == SCREEN_PAINT && paintSaveBannerMs != 0 && (millis() - paintSaveBannerMs >= 1600UL)) {
    paintSaveBannerMs = 0;
    renderCurrentScreen();
  }

  // Poll RTC time/date, battery charge/charging, and ESP32 temperature once per second
  uint32_t now = millis();

  // Smooth Stopwatch refresh (20 Hz) while Stopwatch screen is open
  if (currentScreen == SCREEN_STOPWATCH && swRunning && blState != BL_STATE_OFF && (now - lastSwDrawMs >= 50UL)) {
    lastSwDrawMs = now;
    renderCurrentScreen();
  }
  // Smooth Timer refresh (10 Hz) while Timer screen is open
  if (currentScreen == SCREEN_TIMER && timerRunning && blState != BL_STATE_OFF && (now - lastTimerDrawMs >= 100UL)) {
    lastTimerDrawMs = now;
    renderCurrentScreen();
  }
  // Smooth bubble Inclinometer refresh (~20 Hz) while screen is open
  if (currentScreen == SCREEN_INCLINOMETER && blState != BL_STATE_OFF) {
    updateInclinometerScreen(now);
  }
  // Smooth accelerometer chart refresh (5 Hz) while Accel. sensor screen is open
  if (currentScreen == SCREEN_ACCEL && blState != BL_STATE_OFF && (now - lastAccelDrawMs >= 200UL)) {
    lastAccelDrawMs = now;
    renderCurrentScreen();
  }
  // Continuous PDM microphone spectral analysis (~18 Hz) while Sound spectrometer is open
  if (currentScreen == SCREEN_SOUND_SPEC && blState != BL_STATE_OFF && (now - lastSndSpecDrawMs >= 55UL)) {
    lastSndSpecDrawMs = now;
    updateSoundSpectrometer();
    renderCurrentScreen();
  }
  // Continuous BMA423 200 Hz vibration sampling & FFT Spectroid render (~12.5 Hz) while Accel. spectrometer is open
  if (currentScreen == SCREEN_ACCEL_SPEC && blState != BL_STATE_OFF) {
    sampleAccelSpectrometerOnce();
    if (now - lastAccelSpecDrawMs >= ACC_SPEC_DRAW_INTERVAL_MS) {
      lastAccelSpecDrawMs = now;
      updateAccelSpectrometer();
      renderCurrentScreen();
    }
  }
  // Auto-stop Note chart preview tone after 320 ms (powers DLDO1 speaker amp back OFF)
  if (noteChartToneEndMs != 0 && (int32_t)(millis() - noteChartToneEndMs) >= 0) {
    stopNoteChartTone();
  }
  // Live 2.4 GHz Wi-Fi SDR promiscuous spectrum + waterfall update while screen is open
  if (currentScreen == SCREEN_WIFI_SDR && wifiSdrActive && blState != BL_STATE_OFF) {
    updateWifiSdr();
  }
  // Live GPS SDR UBX-MON-SPAN spectrum polling while screen is open (requires GPS power ON)
  if (currentScreen == SCREEN_GPS_SDR && gpsSdrActive && settingPowerGps && blState != BL_STATE_OFF) {
    updateGpsSdr();
  }
  // Live LoRa SDR SX1262 sub-GHz spectrum sweep while screen is open (requires LoRa power ON)
  if (currentScreen == SCREEN_LORA_SDR && loraSdrActive && settingPowerLora && blState != BL_STATE_OFF) {
    updateLoraSdr();
  }
  // Auto-stop DTMF table dual-tone audio after 320 ms
  if (dtmfTablePlaying || dtmfTablePlayingIdx >= 0) {
    updateDtmfTablePlayback();
  }
  // Live PDM microphone Goertzel DTMF decoder while screen is open
  if (currentScreen == SCREEN_DTMF_DECODER && dtmfDecActive && blState != BL_STATE_OFF) {
    updateDtmfDecoder();
  }
  // Live PDM microphone adaptive CW Morse decoder while screen is open
  if (currentScreen == SCREEN_MORSE_DECODER && morseDecActive && blState != BL_STATE_OFF) {
    updateMorseDecoder();
  }
  // Live Wi-Fi CSI motion detection update while screen is open
  if (currentScreen == SCREEN_WIFI_CSI && wifiCsiActive && blState != BL_STATE_OFF) {
    updateWifiCsi();
  }
  // Monitor Wi-Fi SoftAP connected clients & sleep-guard activity
  if (wifiApActive) {
    updateWifiAp();
  }
  // Non-blocking subnet ARP scan while Hosts scan screen is open
  if (currentScreen == SCREEN_HOSTS_SCAN && hostsScanRunning) {
    updateHostsScan();
  }
  // Deferred non-blocking BLE scan trigger & completion/timeout polling
  if (currentScreen == SCREEN_BT_SCAN && btScanPending) {
    runBluetoothScanNow();
  }
  if (btScanRunning) {
    updateBluetoothScan();
  }
  // Deferred BLE HID Keyboard / Presenter startup (runs outside touch handler after motor stops)
  if ((currentScreen == SCREEN_BT_KEYBOARD && bleHidKbStartPending) ||
      (currentScreen == SCREEN_BT_PRESENTER && bleHidKbStartPending)) {
    startBleHidKeyboard();
  }
  // Core-1 UI refresh when BLE HID Keyboard / Presenter connection or LED status changes on Core-0
  if ((currentScreen == SCREEN_BT_KEYBOARD && bleHidKbUiDirty) ||
      (currentScreen == SCREEN_BT_PRESENTER && bleHidKbUiDirty)) {
    bleHidKbUiDirty = false;
    if (blState != BL_STATE_OFF) {
      renderCurrentScreen();
    }
  }
  // Deferred BLE HID Mouse startup (runs outside touch handler after motor stops)
  if (currentScreen == SCREEN_BT_MOUSE && bleHidMouseStartPending) {
    startBleHidMouse();
  }
  // 40 Hz BMA423 accelerometer cursor streaming & UI refresh while BLE HID Mouse is active
  if (currentScreen == SCREEN_BT_MOUSE && bleHidMouseActive) {
    updateBluetoothMouse();
  }
  // Deferred WeatherAPI HTTPS request after rendering "Loading weather..." splash
  if (currentScreen == SCREEN_WEATHER && weatherFetchPending) {
    fetchWeatherDataNow();
  }
  // Deferred NOAA SWPC HTTPS request after rendering "Loading NOAA..." splash
  if (currentScreen == SCREEN_SUN_ACTIVITY && sunFetchPending) {
    fetchSunActivityNow();
  }
  // Deferred NASA DSCOVR EPIC PSRAM photo download after rendering Loading splash
  if (currentScreen == SCREEN_NASA_EPIC && nasaEpicFetchPending) {
    fetchNasaEpicPhotoNow();
  }
  // Smooth Main Menu horizontal swipe ease-out transition scheduler
  if (mainMenuSwipeAnimActive) {
    updateMainMenuSwipeAnim();
  }
  // OpenStreetMap deferred tile fetch & periodic auto-refresh scheduler
  if (currentScreen == SCREEN_OPENSTREETMAP) {
    updateOpenStreetMap();
  }
  // Voice Recorder Core-1 PSRAM <-> Flash ring pump & live waveform refresh
  if (currentScreen == SCREEN_VOICE_RECORDER || voiceRecorderRecording || voiceRecorderPlaying) {
    updateVoiceRecorder();
  }
  if (now - lastRtcReadMs >= 1000UL) {
    lastRtcReadMs = now;
    readRTC(rtcTime);
    batteryPercent  = readBatteryPercent();
    batteryCharging = readBatteryCharging();
    enforceTvOutChargingSafety();
    recordEsp32TempSample();

    if (now - lastStepSaveMs >= STEP_SAVE_INTERVAL_MS) {
      saveStepCountToFlash(false);
    }

    if ((currentScreen == SCREEN_SYSTEM_INFO || currentScreen == SCREEN_GPS) &&
        settingPowerGps && blState != BL_STATE_OFF) {
      pollGpsUbxSystemInfo(false);
      if (currentScreen == SCREEN_GPS) {
        pollGpsUbxNavStatus(false);
      }
    }

    if (blState != BL_STATE_OFF && !earthDragging && !mainMenuSwipeDragging && !mainMenuSwipeAnimActive && currentScreen != SCREEN_SOS) {
      renderCurrentScreen();
    }
  }
}
