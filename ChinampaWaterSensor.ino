// ChinampaWaterSensor - ChinampaSensorBoard B1 as a stand-alone water-quality node for Chinampa Build 1.
// Board: esp32:esp32:esp32da (core 3.3.x). Serial 115200: a command ends with a newline or a 150 ms pause ("Help").
// Released the factory way: Arduino "Export compiled binary" -> ProjectWallLabelMaker cuts a GitHub release of this
// folder (repo ChinampaWaterSensor) -> Paula flashes it. The page is in the firmware, so there is no data/ / www image.
//
// WiFi as a Daffodil. With no network saved, the board opens its own network (softAPSSID from the factory, else
// its hostname, page at http://192.168.50.1/): join it from a phone and choose the network on the WiFi panel, or
// send ConfigWifiSTA#<ssid>#<password>#<hostname> over serial. It is saved in NVS "WIFIData" and the board joins it
// with DHCP and announces itself by mDNS as <hostname>.local (default chinampa-watersensor; a second Chinampa's board
// is chinampa2-watersensor). At the fish tank that is the Glass24 access point on the main network, the same network
// as chinampa-teleonome, which reads the board there. If it cannot join for 2 min, its own network opens again.
//     http://chinampa-watersensor.local/                the board's page (readings, pH and DO calibration wizards, clock)
//     http://chinampa-watersensor.local/api/state       the readings as JSON (the page, curl)
//     http://chinampa-watersensor.local/api/sensordata  the readings as one line - what Chinampa pulls
//     POST /api/action do=...         what the page's buttons send (queued for loop(), see runAction())
// The page is web/index.html, gzipped into WebPage.h by build_web.py: edit web/, run python3 build_web.py, compile.
//
// Sensors:
//   pH   DFRobot SEN0169-V2 on J9 (pin 1 signal, pin 2 5 V, pin 3 GND) -> ADS1115 U5 (0x48) AIN1.
//        The V2 amplifier gives about 1500 mV at pH 7 and about 3 x the Nernst slope (-177.5 mV/pH at 25 C).
//   DO   Renke RS-LDO family probe on the RS485 pair (J2), address 1, 4800 8N1, powered from the 12 V supply
//        (not from the board's 5 V). This board is the only master on its pair. It also gives water temperature.
//   temperature for the pH compensation: a DS18B20 on J15 if fitted, else the DO probe's, else 25 C.
//
// Pins (ChinampaSensorBoard schematic): RS485 RX 16 / TX 17 / DE+RE 26, I2C 21/22 (5 V side via BSS138:
// ADS1115 U5 0x48, U4 0x49, HT16K33 0x70 0x71 0x72; 3.3 V side: PCF8563 RTC 0x51), WS2812 data GPIO4 (10 LEDs),
// board DS18B20 GPIO27, J15 water DS18B20 GPIO19, USB1 power GPIO23 (low = on: the ESP32-CAM, see "the camera on USB1").
// The microSD socket J13 (SPI: SCLK 14, MISO 12, MOSI 13, CS 15) is not used: GPIO12 is a boot strapping pin, and a
// card that pulls it high at reset would select 1.8 V flash. The camera sends its pictures to the greenhouse Teleonome.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ESPmDNS.h>  // <hostname>.local on any network the board joins (Chinampa reads it by name)
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <Adafruit_ADS1X15.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_NeoPixel.h>
#include <esp_task_wdt.h>
#include <time.h>
#include <sys/time.h>
#include <esp_sntp.h>
#include <totp.h>  // arduino_totp: the packet codes (TOTP, RFC 6238)
#include "WebPage.h"  // the web page, gzipped (build_web.py from web/index.html)
#include "SketchTypes.h"  // CalFit, WebActionRequest, LedColor

// Firmware version: the release number ProjectWallLabelMaker cuts (GitHub release / tag), as Chinampa; set in
// Version.h by tools/next_version.sh after every release commit. Answered to GetFirmware and printed at boot.
// 1 = 2026-12-16: pH (DFRobot V2 on the ADS1115) + DO (Renke, RS485) over the Sump's WiFi; web page (async server,
//     as Chinampa) with calibration wizards for pH (1-3 buffers, buffer temperature tables, preview before saving)
//     and DO (100 % and zero points, salinity, air pressure); /api/state for Chinampa; Paula's serial commands.
// 2 = 2026-12-16: no-pH-probe check (noPr), DO reply skips the stray 0x00 the line turnaround leaves, DoFind.
// 3 = 2026-12-16: fish tank level from the A02YYUW on J5 E33 (tank_cm in /api/state, LED 8), replacing the
//     FishTank Daffodil's LoRa reading. LEDs by value (green / yellow / red), the page draws the front panel
//     (displays and LEDs as they are now); WiFi chooser behind the header's WiFi icon (scan, join with DHCP, back to
//     the Sump) and ConfigWifiSTA over serial; the board's own network (192.168.50.1) when it cannot join for 2 min.
//     Displays as the front panel is printed: DO top right, pH middle right (noPr/Err there),
//     water C bottom right; TDS / EC / ORP (left column, not fitted) dark.
// 4 = 2026-12-16: DO on the ORP display (bottom left): Build 1's top-row display driver has SDA/SCL swapped; EC
//     display kept for the RS485 EC probe. Tank level switched off (TANK_LEVEL_FITTED): it stays on the FishTank
//     Daffodil for now. MbRead / MbWrite for mapping new RS485 probes. The fish is a setting (silver perch, rainbow
//     trout): it sets the water temperature and DO bands.
// 6 = release 6 (2026-12-16): the IP address on the four working displays for 10 s each minute. From here on FIRMWARE_VERSION is the factory's release number, kept in Version.h by
//     tools/next_version.sh (git post-commit hook) - it can no longer drift from the release (1-5 above were 1-4).
//     The fish is a setting (silver perch, rainbow trout); MbRead / MbWrite.
// 8 = GetSensorData (+ GET /api/sensordata), TOTP packet codes (SetSecret, GetCommandCode, VerifyUserCode), real UTC clock with
//     SetTimezone and NTP (not on the Sump WiFi), and USB1 5 V power for a camera (an ESP32-CAM, FishTankCam): switched from the page's USB1 power card or Cam#on|off
//     (kept in NVS). The board only powers it: the camera sends its pictures to the greenhouse Teleonome itself.
#include "Version.h"  // FIRMWARE_VERSION
#define FIRMWARE_BUILD_TIME __DATE__ " " __TIME__

// ---------------------------------------------------------------- pins
#define RS485_RX 16
#define RS485_TX 17
#define RS485_DERE 26
#define I2C_SDA 21
#define I2C_SCL 22
#define PIN_WATER_TEMP 19
#define PIN_BOARD_TEMP 27
#define TANK_LEVEL_FITTED false     // 2026-12-16: the tank level stays on the FishTank Daffodil for now; true = read it here
#define PIN_TANK_ULTRASONIC 33     // J5 "E33" (Tank Level): the A02YYUW's TX (white). No level shifter here, so the
                                   // sensor runs from 3.3 V (J15 V33/GND); its RX (yellow) stays unconnected.
#define PIN_LEDS 4
#define PIN_USB_POWER 23
#define NUM_LEDS 10

// ---------------------------------------------------------------- WiFi
#define WIFI_RETRY_MS 60000UL  // not connected this long -> start a fresh connection attempt
#define WIFI_AP_AFTER_MS 120000UL      // not connected this long -> also open the board's own network (the page stays reachable)
#define WIFI_RETRY_WITH_AP_MS 300000UL // while that network is open, try the chosen one less often (a try disturbs it)
#define WIFI_JOIN_DELAY_MS 5000UL      // the page's "join" waits this long, so the page sees the answer before the switch
const IPAddress AP_IP(192, 168, 50, 1), AP_MASK(255, 255, 255, 0);  // the board's own network
#define POLLED_RECENTLY_MS 120000UL
// LED colours (see computeLeds)
#define LED_PH_GREEN_LO 6.8f
#define LED_PH_GREEN_HI 7.2f
#define LED_PH_YELLOW_LO 6.5f
#define LED_PH_YELLOW_HI 8.5f
// The fish in the tank sets the water temperature and DO bands (page: Settings > Fish; serial SetFish#<key>; NVS
// "cws"/"fish"). Green = good, yellow = borderline, red = bad; yellow runs from the yellow limit to the green one.
//   silver perch (Bidyanus bidyanus): best growth about 23-28 C, eat less below 20, stressed above about 31;
//                 fine at 5 mg/L DO and up, stressed below 3
//   rainbow trout (Oncorhynchus mykiss): cold water, best about 12-18 C, stressed above about 21 (lethal near 25);
//                 need 7 mg/L DO and up, stressed below 5
const FishProfile FISH[] = {
  { "silverperch", "Silver perch", 22.0f, 28.0f, 18.0f, 31.0f, 5.0f, 3.0f },
  { "trout", "Rainbow trout", 12.0f, 18.0f, 8.0f, 21.0f, 7.0f, 5.0f },
};
const int FISH_COUNT = sizeof(FISH) / sizeof(FISH[0]);
int fishIndex = 0;  // silver perch until set
const FishProfile &fish() { return FISH[fishIndex]; }

void loadFish() {
  Preferences p;
  p.begin("cws", true);
  String k = p.isKey("fish") ? p.getString("fish", "") : "";
  p.end();
  fishIndex = 0;
  for (int i = 0; i < FISH_COUNT; i++) if (k == FISH[i].key) fishIndex = i;
}

String setFish(const String &key) {
  for (int i = 0; i < FISH_COUNT; i++) {
    if (key.equalsIgnoreCase(FISH[i].key)) {
      fishIndex = i;
      Preferences p;
      p.begin("cws", false);
      p.putString("fish", FISH[i].key);
      p.end();
      return "Ok-SetFish-" + String(FISH[i].name);
    }
  }
  String keys = "";
  for (int i = 0; i < FISH_COUNT; i++) keys += String(i ? " | " : "") + FISH[i].key;
  return "Failure-SetFish-SetFish#<" + keys + ">";
}

// ---------------------------------------------------------------- pH
#define ADS_PH_ADDRESS 0x48
#define ADS_PH_CHANNEL 1
#define PH_SAMPLE_EVERY_MS 100
#define PH_WINDOW 30               // samples in the trimmed mean (3 s)
#define PH_TRIM 6                  // dropped from each end of the sorted window (outliers)
#define PH_UPDATE_EVERY_MS 1000
#define PH_NOMINAL_E7_MV 1500.0f   // DFRobot V2 at pH 7
#define PH_NOMINAL_SLOPE_MV -177.48f  // mV per pH at 25 C (DFRobot V2: (1500 - 2032.44) / 3)
#define PH_FAULT_LOW_MV 30.0f      // the V2 amplifier never goes this close to its rails with a probe in water
#define PH_FAULT_HIGH_MV 3000.0f
// No probe: an unplugged J9 (or an electrode off the amplifier board) leaves the input floating, and the reading
// lands somewhere no real probe goes (560 mV = "pH 12.30" was seen with nothing on J9). Anything outside pH 2-12,
// worked out with the nominal calibration so a bad calibration cannot trigger it, counts as no probe.
// pH 2 = 2387 mV, pH 12 = 613 mV; the buffers (4.01 to 10.01) and the water sit well inside.
#define PH_PLAUSIBLE_LOW 2.0f
#define PH_PLAUSIBLE_HIGH 12.0f
#define STABLE_WINDOW_S 30         // calibration: the reading must stay within STABLE_MV for this long
#define STABLE_MV 1.5f             // about 0.01 pH
#define CAL_MAX_POINTS 3
#define SLOPE_MIN_PCT 70.0f        // calibration refused outside these (of the nominal 3 x Nernst)
#define SLOPE_MAX_PCT 130.0f

// ---------------------------------------------------------------- DO probe
#define DO_ADDRESS 1
#define DO_BAUD 4800
#define DO_EVERY_MS 10000UL
#define DO_SESSION_EVERY_MS 2000UL // while a DO calibration is open on the page
#define DO_SESSION_MS (20UL * 60UL * 1000UL)
#define DO_TIMEOUT_MS 1000
#define DO_FRESH_MS 35000UL        // older than this: the DO values are reported as null
#define DO_HISTORY 15              // stability: saturation range over the last 15 readings (30 s in a session)
#define DO_STABLE_PCT 1.0f
#define DO_REG_CALIBRATE 0x1010    // 1 = zero point, 2 = 100 % saturation point
#define DO_REG_SALINITY 0x1020     // ppt
#define DO_REG_PRESSURE 0x1022     // kPa x 100

#define TEMP_EVERY_MS 5000
#define DISPLAY_EVERY_MS 250
#define LABEL_EVERY_MS 20000       // every 20 s the displays show their names for 1.5 s
#define LABEL_MS 1500
#define IP_SHOW_EVERY_MS 60000     // once a minute the four working displays show the board's IP address
#define IP_SHOW_AT_MS 45000        //   from 45 s to 55 s into each minute: clear of the labels at 0, 20 and 40 s
#define IP_SHOW_MS 10000
#define WATCHDOG_S 30

bool debug = false;  // debug#1 / debug#0: running output. Off at every boot.

// ---------------------------------------------------------------- clock (PCF8563 at 0x51)
// The RTC holds local wall time (as the other Chinampa boards). The ESP32's own clock is real UTC (time()) with the
// timezone rule below (SetTimezone#<rule>, default Australian Eastern with daylight saving); nowEpoch() is the same
// moment as local wall-clock seconds, which is what the page, the calibration dates and timeText() use. The packet
// codes (TOTP) need the real UTC. With internet the clock is set from NTP and the RTC
// follows it; without, the RTC or the page's "set the clock" button sets it.
#define RTC_ADDRESS 0x51
bool rtcPresent = false, timeValid = false;
String tzRule = "AEST-10AEDT,M10.1.0,M4.1.0/3";  // NVS cws/tz

uint8_t bcd2dec(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
uint8_t dec2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

bool rtcRead(struct tm &t) {
  Wire.beginTransmission(RTC_ADDRESS);
  Wire.write(0x02);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(RTC_ADDRESS, 7) != 7) return false;
  uint8_t r[7];
  for (int i = 0; i < 7; i++) r[i] = Wire.read();
  if (r[0] & 0x80) return false;  // VL bit: the clock stopped (no coin cell) - its time means nothing
  memset(&t, 0, sizeof(t));
  t.tm_sec = bcd2dec(r[0] & 0x7F);
  t.tm_min = bcd2dec(r[1] & 0x7F);
  t.tm_hour = bcd2dec(r[2] & 0x3F);
  t.tm_mday = bcd2dec(r[3] & 0x3F);
  t.tm_mon = bcd2dec(r[5] & 0x1F) - 1;
  t.tm_year = bcd2dec(r[6]) + 100;
  return true;
}

bool rtcWrite(const struct tm &t) {
  Wire.beginTransmission(RTC_ADDRESS);
  Wire.write(0x02);
  Wire.write(dec2bcd(t.tm_sec));  // also clears VL
  Wire.write(dec2bcd(t.tm_min));
  Wire.write(dec2bcd(t.tm_hour));
  Wire.write(dec2bcd(t.tm_mday));
  Wire.write(t.tm_wday);
  Wire.write(dec2bcd(t.tm_mon + 1));
  Wire.write(dec2bcd(t.tm_year - 100));
  return Wire.endTransmission() == 0;
}

// The moment utc as local wall-clock seconds (what gmtime_r() then prints as the local time).
time_t localOf(time_t utc) {
  struct tm lt;
  localtime_r(&utc, &lt);
  long y = lt.tm_year + 1900, m = lt.tm_mon + 1, d = lt.tm_mday;
  y -= m <= 2;
  long era = (y >= 0 ? y : y - 399) / 400;
  long yoe = y - era * 400;
  long doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  long days = era * 146097 + doe - 719468;
  return (time_t)(days * 86400L + lt.tm_hour * 3600L + lt.tm_min * 60L + lt.tm_sec);
}

void setupClock() {
  Preferences zp;
  zp.begin("cws", true);
  if (zp.isKey("tz")) tzRule = zp.getString("tz", tzRule);
  zp.end();
  setenv("TZ", tzRule.c_str(), 1);
  tzset();
  Wire.beginTransmission(RTC_ADDRESS);
  rtcPresent = Wire.endTransmission() == 0;
  if (!rtcPresent) return;
  Wire.beginTransmission(RTC_ADDRESS);  // CLKOUT off (register 0x0D): it only costs current
  Wire.write(0x0D);
  Wire.write(0x00);
  Wire.endTransmission();
  struct tm t;
  if (rtcRead(t) && t.tm_year >= 124) {
    t.tm_isdst = -1;  // the RTC holds local wall time: mktime() turns it into UTC
    struct timeval tv = { mktime(&t), 0 };
    settimeofday(&tv, nullptr);
    timeValid = true;
  }
}

// "YYYY-MM-DD HH:MM:SS" (or with a T in the middle)
bool setClock(const String &s) {
  int y, mo, d, h, mi, se;
  if (sscanf(s.c_str(), "%d-%d-%d%*c%d:%d:%d", &y, &mo, &d, &h, &mi, &se) != 6) return false;
  if (y < 2024 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 || se > 59) return false;
  struct tm t;
  memset(&t, 0, sizeof(t));
  t.tm_year = y - 1900; t.tm_mon = mo - 1; t.tm_mday = d; t.tm_hour = h; t.tm_min = mi; t.tm_sec = se;
  t.tm_isdst = -1;
  time_t e = mktime(&t);  // local wall time -> UTC; also fills tm_wday
  struct timeval tv = { e, 0 };
  settimeofday(&tv, nullptr);
  timeValid = true;
  if (rtcPresent) rtcWrite(t);
  return true;
}

String timeText(time_t e) {
  if (e == 0) return "";
  struct tm t;
  gmtime_r(&e, &t);
  char b[24];
  strftime(b, sizeof(b), "%Y-%m-%d %H:%M:%S", &t);
  return b;
}

String nowText() { return timeValid ? timeText(localOf(time(nullptr))) : ""; }
uint32_t nowEpoch() { return timeValid ? (uint32_t)localOf(time(nullptr)) : 0; }  // local wall-clock seconds
uint32_t utcEpoch() { return timeValid ? (uint32_t)time(nullptr) : 0; }           // real Unix time (packet codes)

// NTP (when the board's WiFi has internet): sets the system clock; loop() then writes the RTC.
volatile bool ntpGot = false;
bool ntpStarted = false;
void ntpCallback(struct timeval *tv) { ntpGot = true; }


// ---------------------------------------------------------------- fish tank level (A02YYUW)
// Replaces the FishTank Daffodil's LoRa reading (often stale, leaving Chinampa's solenoid shut): the same sensor,
// read here and served with the rest over WiFi. With its RX unconnected the A02YYUW streams on its own,
// every 100-300 ms, 9600 8N1: 0xFF, distance mm high, distance mm low, (0xFF + high + low) & 0xFF. Distance is from
// the sensor down to the water, in cm - what the Daffodil sent as measuredHeight.
#define TANK_BAUD 9600
#define TANK_STALE_MS 5000   // no valid frame for this long: no reading
uint8_t tankFrame[4];
uint8_t tankFrameIndex = 0;
float tankCm = NAN;
uint32_t tankLastMs = 0, tankFrames = 0, tankBadFrames = 0;

void setupTank() {
  if (!TANK_LEVEL_FITTED) return;
  Serial1.setRxBufferSize(1024);  // readDo() can block for 1 s; frames keep arriving meanwhile
  Serial1.begin(TANK_BAUD, SERIAL_8N1, PIN_TANK_ULTRASONIC, -1);
}

void readTank() {
  if (!TANK_LEVEL_FITTED) return;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (tankFrameIndex == 0 && b != 0xFF) continue;  // hunt for the header
    tankFrame[tankFrameIndex++] = b;
    if (tankFrameIndex < 4) continue;
    if (((tankFrame[0] + tankFrame[1] + tankFrame[2]) & 0xFF) == tankFrame[3]) {
      tankCm = (((uint16_t)tankFrame[1] << 8) | tankFrame[2]) / 10.0f;
      tankLastMs = millis();
      tankFrames++;
      tankFrameIndex = 0;
    } else {  // synced on a data byte that was 0xFF: resync on the next 0xFF in this frame, if any
      tankBadFrames++;
      uint8_t keep = 0;
      for (uint8_t i = 1; i < 4; i++) {
        if (tankFrame[i] == 0xFF) { keep = 4 - i; memmove(tankFrame, tankFrame + i, keep); break; }
      }
      tankFrameIndex = keep;
    }
  }
}

bool tankFresh() { return tankLastMs && millis() - tankLastMs < TANK_STALE_MS; }

// ---------------------------------------------------------------- temperatures
OneWire waterWire(PIN_WATER_TEMP), boardWire(PIN_BOARD_TEMP);
DallasTemperature waterTemp(&waterWire), boardTemp(&boardWire);
float waterProbeC = NAN, boardC = NAN;

void readTemperatures() {
  static uint32_t last = 0;
  static bool requested = false;
  if (!requested) {
    waterTemp.requestTemperatures();
    boardTemp.requestTemperatures();
    requested = true;
    last = millis();
    return;
  }
  if (millis() - last < TEMP_EVERY_MS) return;
  float w = waterTemp.getTempCByIndex(0), b = boardTemp.getTempCByIndex(0);
  waterProbeC = (w == DEVICE_DISCONNECTED || w == 85.0f) ? NAN : w;  // 85 = power-on value, not a reading
  boardC = (b == DEVICE_DISCONNECTED || b == 85.0f) ? NAN : b;
  requested = false;
}

// ---------------------------------------------------------------- DO probe (Modbus RTU master, 4800 baud)
#define ERR_NO_REPLY 1
#define ERR_SHORT 2
#define ERR_CRC 3
#define ERR_ADDRESS 4
#define ERR_EXCEPTION 5

float doMgL = NAN, doSatPct = NAN, doSatRaw = NAN, doTempC = NAN;
uint32_t doLastOkMs = 0, doOkCount = 0, doFailCount = 0;
int doLastError = 0;
float doHistory[DO_HISTORY];  // saturation %, for the stability check
uint8_t doHistoryCount = 0, doHistoryNext = 0;
int doSalinity = -1;          // as read back from the probe, -1 = not known yet
float doPressureKpa = NAN;
uint32_t doCalAirWhen = 0, doCalZeroWhen = 0;  // when the page/serial last calibrated each point (board clock)
bool doCalAirDone = false, doCalZeroDone = false;
uint32_t doSessionUntilMs = 0;  // a DO calibration open on the page: read every 2 s until then
String doSessionPoint = "";     // "air" or "zero"
String doCalMsg = "";           // the last DO calibration's outcome

uint16_t modbusCrc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

// Sends req (reqLen bytes, CRC appended here: req needs 2 spare bytes) and collects the reply.
int modbusTransact(uint8_t *req, size_t reqLen, uint8_t *resp, size_t expectedLen) {
  uint16_t crc = modbusCrc16(req, reqLen);
  req[reqLen] = crc & 0xFF;
  req[reqLen + 1] = crc >> 8;
  while (Serial2.available()) Serial2.read();
  delay(10);  // inter-frame gap (>= 3.5 characters, about 8 ms at 4800)
  digitalWrite(RS485_DERE, HIGH);
  Serial2.write(req, reqLen + 2);
  Serial2.flush();
  digitalWrite(RS485_DERE, LOW);
  size_t n = 0;
  uint32_t start = millis();
  while (n < expectedLen && millis() - start < DO_TIMEOUT_MS) {
    if (Serial2.available()) {
      uint8_t c = Serial2.read();
      // The line glitches as DE drops after sending: a stray 0x00 (seen on this board) arrives before the reply.
      // Skip anything before the address byte (for the broadcast address 0, skip zeros: a real reply carries
      // the probe's own, non-zero address).
      if (n == 0 && (req[0] ? c != req[0] : c == 0)) continue;
      resp[n++] = c;
      if (n == 5 && (resp[1] & 0x80)) break;  // exception reply
    } else {
      delay(1);
    }
  }
  if (debug) {
    Serial.print("modbus tx:");
    for (size_t i = 0; i < reqLen + 2; i++) Serial.printf(" %02X", req[i]);
    Serial.print("  rx:");
    for (size_t i = 0; i < n; i++) Serial.printf(" %02X", resp[i]);
    Serial.println();
  }
  if (n == 0) return ERR_NO_REPLY;
  if (n == 5 && (resp[1] & 0x80)) return modbusCrc16(resp, 3) == (uint16_t)(resp[3] | (resp[4] << 8)) ? ERR_EXCEPTION : ERR_CRC;
  if (n < expectedLen) return ERR_SHORT;
  if (modbusCrc16(resp, n - 2) != (uint16_t)(resp[n - 2] | (resp[n - 1] << 8))) return ERR_CRC;
  if (resp[0] != req[0]) return ERR_ADDRESS;
  return 0;
}

// DoFind: asks for register 0 at every baud rate, as address 1 and as the broadcast address 0 (a lone probe
// usually answers 0 with its own address), and prints every raw reply. Takes about 20 s; the bus goes back to
// DO_BAUD afterwards. Prints what was found, or Failure-DoFind if nothing answered.
const char *modbusErrorText(int e);
// MbRead#<address>#<register>#<count>: raw FC03 read of any probe on the bus (for mapping a new probe's registers,
// e.g. the Renke RS-ECW-N01 EC probe). Prints each register as hex, unsigned and signed, and each pair as a
// big-endian float, so a reading can be recognised whatever its format.
String mbRead(uint8_t addr, uint16_t reg, uint8_t count) {
  if (count < 1 || count > 40) return "Failure-MbRead-count 1 to 40";
  uint8_t req[8] = { addr, 0x03, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), 0x00, count };
  uint8_t resp[5 + 80];
  int e = modbusTransact(req, 6, resp, 5 + 2 * count);
  if (e) return "Failure-MbRead-" + String(modbusErrorText(e));
  for (int i = 0; i < count; i++) {
    uint16_t v = (resp[3 + 2 * i] << 8) | resp[4 + 2 * i];
    Serial.printf("  0x%04X: 0x%04X  %5u  %6d", reg + i, v, v, (int16_t)v);
    if (i + 1 < count) Serial.printf("   float(0x%04X,0x%04X) = %g", reg + i, reg + i + 1, beFloat(resp + 3 + 2 * i));
    Serial.println();
  }
  return "Ok-MbRead";
}

// MbWrite#<address>#<register>#<value>: raw FC06 write (e.g. 0x07D0 = a Renke probe's address).
String mbWrite(uint8_t addr, uint16_t reg, uint16_t value) {
  uint8_t req[8] = { addr, 0x06, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
  uint8_t resp[8];
  int e = modbusTransact(req, 6, resp, sizeof(resp));
  return e ? "Failure-MbWrite-" + String(modbusErrorText(e)) : String("Ok-MbWrite");
}

String doFind() {
  const uint32_t bauds[] = { 4800, 9600, 2400, 19200, 1200, 38400, 57600, 115200 };
  const uint8_t addrs[] = { DO_ADDRESS, 0 };
  String found = "";
  for (uint32_t baud : bauds) {
    Serial2.updateBaudRate(baud);
    delay(20);
    for (uint8_t a : addrs) {
      esp_task_wdt_reset();
      uint8_t req[8] = { a, 0x03, 0x00, 0x00, 0x00, 0x01 };
      uint8_t resp[7];
      int e = modbusTransact(req, 6, resp, sizeof(resp));
      Serial.printf("  %6lu baud, address %u: %s\n", (unsigned long)baud, a, modbusErrorText(e));
      if (e == 0 || e == ERR_CRC || e == ERR_EXCEPTION || e == ERR_ADDRESS) {
        found += String(found.length() ? ", " : "") + String(baud) + " baud (probe address " + String(resp[0]) + ", " + modbusErrorText(e) + ")";
      }
    }
  }
  Serial2.updateBaudRate(DO_BAUD);
  delay(20);
  if (found.length()) return "Ok-DoFind-" + found;
  return "Failure-DoFind-nothing answered at any baud rate: check power to the probe (brown/black), A/B on J2, and GND";
}

const char *modbusErrorText(int e) {
  switch (e) {
    case 0: return "ok";
    case ERR_NO_REPLY: return "no reply (power? A/B swapped?)";
    case ERR_SHORT: return "short reply";
    case ERR_CRC: return "bad CRC";
    case ERR_ADDRESS: return "reply from another address";
    case ERR_EXCEPTION: return "probe refused the request";
  }
  return "?";
}

float beFloat(const uint8_t *p) {  // big-endian IEEE float, first register = high word
  uint32_t u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  float f;
  memcpy(&f, &u, 4);
  return f;
}

bool doSessionActive() { return doSessionUntilMs && (int32_t)(doSessionUntilMs - millis()) > 0; }

int doWriteRegister(uint16_t reg, uint16_t value) {
  uint8_t req[8] = { DO_ADDRESS, 0x06, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
  uint8_t resp[8];
  return modbusTransact(req, 6, resp, sizeof(resp));
}

int doReadRegister(uint16_t reg, uint16_t &value) {
  uint8_t req[8] = { DO_ADDRESS, 0x03, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), 0x00, 0x01 };
  uint8_t resp[7];
  int e = modbusTransact(req, 6, resp, sizeof(resp));
  if (e == 0) value = (resp[3] << 8) | resp[4];
  return e;
}

void doReadSettings() {
  uint16_t v;
  if (doReadRegister(DO_REG_SALINITY, v) == 0) doSalinity = v;
  if (doReadRegister(DO_REG_PRESSURE, v) == 0) doPressureKpa = v / 100.0f;
}

void readDo(bool now = false) {
  static uint32_t last = 0, lastSettingsTry = 0;
  uint32_t every = doSessionActive() ? DO_SESSION_EVERY_MS : DO_EVERY_MS;
  if (!now && last && millis() - last < every) return;
  last = millis();
  uint8_t req[8] = { DO_ADDRESS, 0x03, 0x00, 0x00, 0x00, 0x06 };
  uint8_t resp[17];
  int e = modbusTransact(req, 6, resp, sizeof(resp));
  doLastError = e;
  if (e != 0 || resp[1] != 0x03 || resp[2] != 12) {
    if (e == 0) doLastError = ERR_SHORT;
    doFailCount++;
    return;
  }
  doSatRaw = beFloat(resp + 3);
  doMgL = beFloat(resp + 7);
  doTempC = beFloat(resp + 11);
  doSatPct = doSatRaw <= 3.0f ? doSatRaw * 100.0f : doSatRaw;  // the manual's example gives a fraction (0.918)
  doLastOkMs = millis();
  doOkCount++;
  doHistory[doHistoryNext] = doSatPct;
  doHistoryNext = (doHistoryNext + 1) % DO_HISTORY;
  if (doHistoryCount < DO_HISTORY) doHistoryCount++;
  // the probe's salinity / air pressure: read once it answers (and again every 10 min until both are known)
  if ((doSalinity < 0 || isnan(doPressureKpa)) && (!lastSettingsTry || millis() - lastSettingsTry > 600000UL)) {
    lastSettingsTry = millis();
    doReadSettings();
  }
}

bool doFresh() { return doLastOkMs && millis() - doLastOkMs < DO_FRESH_MS; }

float doRange() {  // saturation % max - min over the history, NaN until it is full
  if (doHistoryCount < DO_HISTORY) return NAN;
  float lo = doHistory[0], hi = doHistory[0];
  for (int i = 1; i < DO_HISTORY; i++) { lo = min(lo, doHistory[i]); hi = max(hi, doHistory[i]); }
  return hi - lo;
}

bool doStable() { float r = doRange(); return doFresh() && !isnan(r) && r <= DO_STABLE_PCT; }

void saveDoCalDates() {
  Preferences p;
  p.begin("cws", false);
  p.putUInt("doAir", doCalAirWhen);
  p.putUInt("doZero", doCalZeroWhen);
  p.putBool("doAirOk", doCalAirDone);
  p.putBool("doZeroOk", doCalZeroDone);
  p.end();
}

void loadDoCalDates() {
  Preferences p;
  p.begin("cws", true);
  doCalAirWhen = p.getUInt("doAir", 0);
  doCalZeroWhen = p.getUInt("doZero", 0);
  doCalAirDone = p.getBool("doAirOk", false);
  doCalZeroDone = p.getBool("doZeroOk", false);
  p.end();
}

String doSessionStart(const String &point) {
  if (point != "air" && point != "zero") return "Failure-DO-air or zero";
  doSessionPoint = point;
  doSessionUntilMs = millis() + DO_SESSION_MS;
  doHistoryCount = 0;  // stability starts again from the new conditions
  doHistoryNext = 0;
  readDo(true);
  return "Ok-DO-" + String(point == "air" ? "100 % point" : "zero point") + " started: the reading updates every 2 s";
}

String doSessionStop() {
  doSessionUntilMs = 0;
  doSessionPoint = "";
  return "Ok-DO-calibration closed";
}

String doCalibrate(const String &point, bool force) {
  if (point != "air" && point != "zero") return "Failure-DoCalibrate-air (100 % saturation) or zero (sulfite solution)";
  if (!doFresh()) return "Failure-DoCalibrate-the DO probe is not answering";
  if (!force && !doStable()) return "Failure-DoCalibrate-not stable yet: wait for a steady reading, or calibrate anyway";
  float before = doSatPct;
  int e = doWriteRegister(DO_REG_CALIBRATE, point == "air" ? 2 : 1);
  if (e) return String("Failure-DoCalibrate-") + modbusErrorText(e);
  if (point == "air") { doCalAirWhen = nowEpoch(); doCalAirDone = true; }
  else { doCalZeroWhen = nowEpoch(); doCalZeroDone = true; }
  saveDoCalDates();
  doHistoryCount = 0;
  doHistoryNext = 0;
  delay(300);
  readDo(true);
  doCalMsg = (timeValid ? nowText() + ": " : String("")) + (point == "air" ? "100 % point" : "zero point") + " set (saturation " + String(before, 1) + " % before, " +
             (doFresh() ? String(doSatPct, 1) : String("?")) + " % after)";
  if (doSessionPoint == point) doSessionStop();
  return "Ok-DoCalibrate-" + doCalMsg;
}

String doSetSalinity(int ppt) {
  if (ppt < 0 || ppt > 40) return "Failure-DoSalinity-0 to 40 ppt (0 for fresh water)";
  int e = doWriteRegister(DO_REG_SALINITY, ppt);
  if (e) return String("Failure-DoSalinity-") + modbusErrorText(e);
  doReadSettings();
  return "Ok-DoSalinity-" + String(ppt) + " ppt";
}

String doSetPressure(float kpa) {
  if (kpa < 50 || kpa > 110) return "Failure-DoPressure-50 to 110 kPa";
  int e = doWriteRegister(DO_REG_PRESSURE, (uint16_t)(kpa * 100 + 0.5f));
  if (e) return String("Failure-DoPressure-") + modbusErrorText(e);
  doReadSettings();
  return "Ok-DoPressure-" + String(kpa, 2) + " kPa";
}

// ---------------------------------------------------------------- water temperature for the pH
float waterC = NAN;
const char *waterSource = "default";

void chooseWaterTemperature() {
  if (!isnan(waterProbeC)) { waterC = waterProbeC; waterSource = "j15"; }
  else if (doFresh() && doTempC > -5 && doTempC < 50) { waterC = doTempC; waterSource = "do"; }
  else { waterC = 25.0f; waterSource = "default"; }
}

// ---------------------------------------------------------------- pH: reading
Adafruit_ADS1115 ads;
bool adsPresent = false;
float phWindow[PH_WINDOW];
uint8_t phWindowCount = 0, phWindowNext = 0;
float phMv = NAN, ph = NAN;
float mvHistory[STABLE_WINDOW_S];  // one filtered value per second, for the stability check
uint8_t mvHistoryCount = 0, mvHistoryNext = 0;

void setupPh() {
  adsPresent = ads.begin(ADS_PH_ADDRESS, &Wire);
  if (!adsPresent) return;
  ads.setGain(GAIN_ONE);  // +-4.096 V, 0.125 mV per count; the V2 output is 0-3 V
  ads.setDataRate(RATE_ADS1115_128SPS);
}

void samplePh() {
  static uint32_t last = 0;
  if (!adsPresent || millis() - last < PH_SAMPLE_EVERY_MS) return;
  last = millis();
  int16_t raw = ads.readADC_SingleEnded(ADS_PH_CHANNEL);
  phWindow[phWindowNext] = raw * 0.125f;  // mV at GAIN_ONE
  phWindowNext = (phWindowNext + 1) % PH_WINDOW;
  if (phWindowCount < PH_WINDOW) phWindowCount++;
}

// trimmed mean: sort, drop PH_TRIM from each end (fewer while the window fills), average the rest
float trimmedMeanMv() {
  float s[PH_WINDOW];
  uint8_t n = phWindowCount;
  memcpy(s, phWindow, n * sizeof(float));
  for (int i = 1; i < n; i++) {
    float v = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
    s[j + 1] = v;
  }
  int trim = (n * PH_TRIM) / PH_WINDOW;
  float sum = 0;
  int count = 0;
  for (int i = trim; i < n - trim; i++) { sum += s[i]; count++; }
  return count ? sum / count : NAN;
}

float mvRange() {  // max - min over the stability window, NaN until it is full
  if (mvHistoryCount < STABLE_WINDOW_S) return NAN;
  float lo = mvHistory[0], hi = mvHistory[0];
  for (int i = 1; i < STABLE_WINDOW_S; i++) { lo = min(lo, mvHistory[i]); hi = max(hi, mvHistory[i]); }
  return hi - lo;
}

bool phStable() { float r = mvRange(); return !isnan(r) && r <= STABLE_MV; }
bool phRailFault() { return phMv < PH_FAULT_LOW_MV || phMv > PH_FAULT_HIGH_MV; }  // amplifier at a rail
bool phNoProbe() {  // the input reads like nothing is connected
  float nominalPh = 7.0f + (phMv - PH_NOMINAL_E7_MV) / PH_NOMINAL_SLOPE_MV;
  return nominalPh < PH_PLAUSIBLE_LOW || nominalPh > PH_PLAUSIBLE_HIGH;
}
bool phFault() { return !adsPresent || isnan(phMv) || phRailFault() || phNoProbe(); }

// ---------------------------------------------------------------- pH: buffer temperature tables
// A buffer's pH depends on its temperature; the number on the bottle is at 25 C. For the usual buffers the
// value at the buffer's temperature is taken from these tables (0-40 C in 5 C steps, interpolated). Any other
// buffer value is used as typed.
struct BufferTable { float nominal; float at[9]; };
const BufferTable BUFFERS[] = {
  { 4.01f, { 4.003f, 3.999f, 3.998f, 3.999f, 4.002f, 4.008f, 4.015f, 4.024f, 4.035f } },     // NIST phthalate
  { 6.86f, { 6.984f, 6.951f, 6.923f, 6.900f, 6.881f, 6.865f, 6.853f, 6.844f, 6.838f } },     // NIST phosphate
  { 9.18f, { 9.464f, 9.395f, 9.332f, 9.276f, 9.225f, 9.180f, 9.139f, 9.102f, 9.068f } },     // NIST borax
  { 4.00f, { 4.01f, 4.00f, 4.00f, 4.00f, 4.00f, 4.00f, 4.01f, 4.02f, 4.03f } },              // technical buffers
  { 7.00f, { 7.12f, 7.09f, 7.06f, 7.04f, 7.02f, 7.00f, 6.99f, 6.98f, 6.97f } },
  { 10.01f, { 10.32f, 10.25f, 10.18f, 10.12f, 10.06f, 10.01f, 9.97f, 9.93f, 9.89f } },
};

float bufferAt(float nominal, float tC) {
  for (const BufferTable &b : BUFFERS) {
    if (fabs(b.nominal - nominal) > 0.004f) continue;
    float x = constrain(tC, 0.0f, 40.0f) / 5.0f;
    int i = min((int)x, 7);
    return b.at[i] + (b.at[i + 1] - b.at[i]) * (x - i);
  }
  return nominal;
}

// ---------------------------------------------------------------- pH: calibration
// Model: mV = E7 + S25 x (pH - 7) x (T + 273.15) / 298.15     (Nernst slope scales with absolute temperature)
// Calibration fits E7 and S25 by least squares to 1-3 buffer points; 1 point only moves E7.
struct PhCalibration {
  uint8_t version;  // 1
  uint8_t points;   // 0 = never calibrated (nominal values in use)
  float e7Mv, slope25;
  uint32_t when;    // board clock, 0 = the clock was not set
  float mv[CAL_MAX_POINTS], buffer[CAL_MAX_POINTS], tempC[CAL_MAX_POINTS];
};
PhCalibration cal;
struct CalPoint { float mv, buffer, nominal, tempC; };
CalPoint pending[CAL_MAX_POINTS];
uint8_t pendingCount = 0;
// the page's wizard: the buffers it asked for, in order (0 = serial calibration, no plan)
float phPlan[CAL_MAX_POINTS];
uint8_t phPlanCount = 0;
bool phPlanCorrect = true;  // use the temperature tables (false: custom values, used as typed)
String phCalMsg = "";       // the last pH calibration's outcome

void calDefaults() {
  memset(&cal, 0, sizeof(cal));
  cal.version = 1;
  cal.e7Mv = PH_NOMINAL_E7_MV;
  cal.slope25 = PH_NOMINAL_SLOPE_MV;
}

void loadCalibration() {
  Preferences p;
  p.begin("cws", true);
  size_t n = p.getBytesLength("phcal");
  PhCalibration c;
  if (n == sizeof(c) && p.getBytes("phcal", &c, sizeof(c)) == sizeof(c) && c.version == 1 && c.slope25 < 0) cal = c;
  else calDefaults();
  p.end();
}

void saveCalibration() {
  Preferences p;
  p.begin("cws", false);
  p.putBytes("phcal", &cal, sizeof(cal));
  p.end();
}

float slopeAt(float tC) { return cal.slope25 * (tC + 273.15f) / 298.15f; }
float slopePct() { return cal.slope25 / PH_NOMINAL_SLOPE_MV * 100.0f; }
float offsetPh(float e7) { return (e7 - PH_NOMINAL_E7_MV) / -PH_NOMINAL_SLOPE_MV; }  // how far pH 7 sits from nominal, in pH
float phFromMv(float mv, float tC) { return 7.0f + (mv - cal.e7Mv) / slopeAt(tC); }
float calAgeDays() { return (cal.points && cal.when && timeValid) ? ((time_t)nowEpoch() - (time_t)cal.when) / 86400.0f : NAN; }

void updatePh() {
  static uint32_t last = 0;
  if (millis() - last < PH_UPDATE_EVERY_MS) return;
  last = millis();
  chooseWaterTemperature();
  if (!adsPresent || phWindowCount == 0) { phMv = ph = NAN; return; }
  phMv = trimmedMeanMv();
  mvHistory[mvHistoryNext] = phMv;
  mvHistoryNext = (mvHistoryNext + 1) % STABLE_WINDOW_S;
  if (mvHistoryCount < STABLE_WINDOW_S) mvHistoryCount++;
  ph = phFault() ? NAN : phFromMv(phMv, waterC);
}

const char *phStatus() {
  if (!adsPresent) return "no_adc";
  if (isnan(phMv) || phRailFault()) return "fault";
  if (phNoProbe()) return "no_probe";
  if (cal.points == 0) return "uncalibrated";
  return "ok";
}

// The fit of the pending points, without saving it (the page shows it before Save). CalFit is in SketchTypes.h.

CalFit calFit() {
  CalFit f = { false, "", NAN, cal.slope25, NAN, 0 };
  if (pendingCount == 0) { f.msg = "no points: capture a buffer first"; return f; }
  if (pendingCount == 1) {
    float x = (pending[0].buffer - 7.0f) * (pending[0].tempC + 273.15f) / 298.15f;
    f.e7 = pending[0].mv - f.s25 * x;
  } else {
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    int n = pendingCount;
    for (int i = 0; i < n; i++) {
      float x = (pending[i].buffer - 7.0f) * (pending[i].tempC + 273.15f) / 298.15f;
      sx += x; sy += pending[i].mv; sxx += x * x; sxy += x * pending[i].mv;
    }
    float d = n * sxx - sx * sx;
    if (fabs(d) < 0.5f) { f.msg = "the buffers are too close together (need at least 1 pH apart)"; return f; }
    f.s25 = (n * sxy - sx * sy) / d;
    f.e7 = (sy - f.s25 * sx) / n;
    for (int i = 0; i < n; i++) {
      float x = (pending[i].buffer - 7.0f) * (pending[i].tempC + 273.15f) / 298.15f;
      f.worstPh = max(f.worstPh, (float)fabs((pending[i].mv - (f.e7 + f.s25 * x)) / f.s25));
    }
  }
  f.pct = f.s25 / PH_NOMINAL_SLOPE_MV * 100.0f;
  if (f.pct < SLOPE_MIN_PCT || f.pct > SLOPE_MAX_PCT) {
    f.msg = "slope " + String(f.pct, 1) + " % of nominal is outside " + String(SLOPE_MIN_PCT, 0) + "-" + String(SLOPE_MAX_PCT, 0) +
            " % (a wrong buffer, the probe not rinsed, or a dead probe)";
    return f;
  }
  f.ok = true;
  f.msg = String(pendingCount) + " point(s): slope " + String(f.pct, 1) + " %, offset " + String(offsetPh(f.e7), 2) + " pH";
  if (pendingCount == 1) f.msg += " (1 point moves only the offset; the slope is kept)";
  if (pendingCount == 3) f.msg += ", worst point off by " + String(f.worstPh, 3) + " pH";
  return f;
}

// Each returns a one-line answer: "Ok-..." or "Failure-...", for the serial port and the web page alike.
String calPoint(float nominal, float tempC, bool correct, bool force) {
  if (nominal < 1 || nominal > 13) return "Failure-CalPh-the buffer's pH, e.g. CalPh#6.86";
  if (isnan(tempC) || tempC < 0 || tempC > 45) return "Failure-CalPh-buffer temperature 0-45 C";
  if (phFault()) return "Failure-CalPh-no usable pH signal (" + String(phMv, 1) + " mV)";
  float r = mvRange();
  if (!force && !phStable())
    return "Failure-CalPh-not stable yet (" + (isnan(r) ? String("under 30 s of readings") : String(r, 1) + " mV over 30 s, want <= " + String(STABLE_MV, 1)) +
           "). Wait, or capture anyway";
  int slot = -1;
  for (int i = 0; i < pendingCount; i++) if (fabs(pending[i].nominal - nominal) < 0.5f) slot = i;  // retaking a buffer replaces it
  if (slot < 0) {
    if (pendingCount >= CAL_MAX_POINTS) return "Failure-CalPh-already 3 points: save or cancel";
    slot = pendingCount++;
  }
  float b = correct ? bufferAt(nominal, tempC) : nominal;
  pending[slot] = { phMv, b, nominal, tempC };
  return "Ok-CalPh-point " + String(slot + 1) + ": pH " + String(nominal, 2) + " buffer (" + String(b, 3) + " at " + String(tempC, 1) + " C) = " + String(phMv, 2) + " mV";
}

String calSave() {
  CalFit f = calFit();
  if (!f.ok) return "Failure-CalSave-" + f.msg + ". Nothing saved";
  cal.version = 1;
  cal.points = pendingCount;
  cal.e7Mv = f.e7;
  cal.slope25 = f.s25;
  cal.when = nowEpoch();
  for (int i = 0; i < CAL_MAX_POINTS; i++) {
    cal.mv[i] = i < pendingCount ? pending[i].mv : 0;
    cal.buffer[i] = i < pendingCount ? pending[i].buffer : 0;
    cal.tempC[i] = i < pendingCount ? pending[i].tempC : 0;
  }
  saveCalibration();
  pendingCount = 0;
  phPlanCount = 0;
  phCalMsg = (timeValid ? nowText() + ": " : String("")) + f.msg;
  String s = "Ok-CalSave-" + f.msg;
  if (!timeValid) s += ". The clock is not set, so the calibration has no date";
  return s;
}

String calClear() {
  pendingCount = 0;
  phPlanCount = 0;
  return "Ok-CalClear-calibration cancelled (the saved calibration is unchanged)";
}

String calReset() {
  calDefaults();
  saveCalibration();
  pendingCount = 0;
  phPlanCount = 0;
  phCalMsg = "reset to the nominal DFRobot V2 values";
  return "Ok-CalReset-back to the nominal DFRobot V2 values (uncalibrated)";
}

// the page's Start: buffers "6.86,4.01,9.18" in capture order; correct = use the temperature tables
String calStart(const String &list, bool correct) {
  float b[CAL_MAX_POINTS];
  int n = 0, from = 0;
  while (from <= (int)list.length() && n < CAL_MAX_POINTS) {
    int comma = list.indexOf(',', from);
    String part = comma < 0 ? list.substring(from) : list.substring(from, comma);
    part.trim();
    if (part.length()) {
      float v = part.toFloat();
      if (v < 1 || v > 13) return "Failure-CalStart-buffer values 1-13";
      b[n++] = v;
    }
    if (comma < 0) break;
    from = comma + 1;
  }
  if (n == 0) return "Failure-CalStart-no buffers";
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++)
      if (fabs(b[i] - b[j]) < 1.0f) return "Failure-CalStart-the buffers must be at least 1 pH apart";
  memcpy(phPlan, b, sizeof(float) * n);
  phPlanCount = n;
  phPlanCorrect = correct;
  pendingCount = 0;
  return "Ok-CalStart-" + String(n) + " buffer(s): rinse the probe and put it in the pH " + String(b[0], 2) + " buffer";
}

// the page's Capture: the next planned buffer
String calCaptureNext(float tempC, bool force) {
  if (phPlanCount == 0) return "Failure-CalCapture-press Start first";
  if (pendingCount >= phPlanCount) return "Failure-CalCapture-all buffers captured: save or cancel";
  return calPoint(phPlan[pendingCount], tempC, phPlanCorrect, force);
}

String calRedoLast() {
  if (pendingCount == 0) return "Failure-CalRedo-nothing captured yet";
  pendingCount--;
  return "Ok-CalRedo-put the probe back in the pH " + String(pending[pendingCount].nominal, 2) + " buffer and capture again";
}

// ---------------------------------------------------------------- WiFi + web
// As Chinampa (2026-12-01): ESPAsyncWebServer runs in its own task (AsyncTCP). Nothing slow or stateful happens
// there - a Modbus wait or a delay() inside a request would trip that task's watchdog and reset the board:
//   - the page comes straight from flash (WebPage.h, gzipped)
//   - /api/state is a copy of stateCache, which loop() rebuilds every 0.5 s (under webLock)
//   - a button only queues its action; loop() does it (Modbus, NVS, calibration) in runAction() and reports the
//     outcome in /api/state "action", which the page waits for.
AsyncWebServer server(80);
SemaphoreHandle_t webLock = nullptr;
String stateCache = "{}";

WebActionRequest queuedAction;
bool actionQueued = false;  // set by the web task, cleared by loop() once the action is done
uint32_t actionSeq = 0;
uint32_t lastActionId = 0;  // the last action loop() finished, and its outcome
bool lastActionOk = false;
String lastActionMsg = "";
uint32_t restartAtMs = 0;
volatile uint32_t lastPolledMs = 0, pollCount = 0;  // GETs of /api/state without ui=1 (Chinampa, curl)
uint32_t wifiLostMs = 0;
bool wifiWasUp = false;
String deviceName = "", deviceShortName = "";  // from Paula's SetDeviceName / SetDeviceShortName

// The network to join: NVS "WIFIData" (ConfigWifiSTA, the same keys Chinampa and the factory use); none saved = only
// the board's own network, as a Daffodil.
String wifiSsid = "", wifiPass = "", wifiHost = "chinampa-watersensor";
String apSsid = "ChinH2O", apPass = "";  // the board's own network: NVS softAPSSID / softAPPASS (set by the factory)
bool apOn = false;
uint32_t wifiJoinAtMs = 0;  // a join from the page, due at this time (0 = none)
// the page's network list: WiFi.scanNetworks(async) started by an action, collected in loop()
struct ScanNet { String ssid; int32_t rssi; bool lock; };
ScanNet scanNets[20];
int scanCount = 0;
bool scanRunning = false;
uint32_t scanDoneMs = 0;
bool wifiConfigured() { return wifiSsid.length() > 0; }

void loadWifiSettings() {
  Preferences w;
  w.begin("WIFIData", true);
  String ssid = w.isKey("ssid") ? w.getString("ssid", "") : "", pass = w.isKey("password") ? w.getString("password", "") : "";
  String host = w.isKey("hostName") ? w.getString("hostName", "") : "";
  bool station = w.isKey("stationmode") ? w.getBool("stationmode", false) : false;
  w.end();
  if (station && ssid.length()) { wifiSsid = ssid; wifiPass = pass; }
  else { wifiSsid = ""; wifiPass = ""; }
  wifiHost = host.length() ? host : String("chinampa-watersensor");
  Preferences a;
  a.begin("WIFIData", true);
  String ap = a.isKey("softAPSSID") ? a.getString("softAPSSID", "") : "", app = a.isKey("softAPPASS") ? a.getString("softAPPASS", "") : "";
  a.end();
  apSsid = ap.length() ? ap : (wifiHost.length() ? wifiHost : String("ChinH2O"));
  apPass = app.length() >= 8 ? app : String("");  // WPA2 needs 8 or more; shorter = open
}

void apStart() {
  if (apOn) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  WiFi.softAP(apSsid.c_str(), apPass.length() ? apPass.c_str() : nullptr);
  apOn = true;
  if (wifiConfigured()) Serial.printf("WiFi: cannot join %s - opened the board's own network %s, page at http://192.168.50.1/\n", wifiSsid.c_str(), apSsid.c_str());
  else Serial.printf("WiFi: no network saved - the board's own network %s is open, page at http://192.168.50.1/\n", apSsid.c_str());
}

void apStop() {
  if (!apOn) return;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apOn = false;
  Serial.println("WiFi: joined - the board's own network is closed again");
}

void startWifi() {
  if (!wifiConfigured()) { apStart(); return; }  // nothing to join: only the board's own network
  WiFi.disconnect(false);
  WiFi.mode(apOn ? WIFI_AP_STA : WIFI_STA);
  WiFi.setHostname(wifiHost.c_str());
  WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);  // DHCP
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
}

// ConfigWifiSTA#<ssid>#<password>#<hostname>: saved and joined at once (no restart); from the page (later = true)
// the join waits WIFI_JOIN_DELAY_MS so the page gets the answer first.
String configWifiSta(const String &ssid, const String &pass, const String &host, bool later = false) {
  if (!ssid.length()) return "Failure-ConfigWifiSTA-ConfigWifiSTA#<ssid>#<password>#<hostname>";
  Preferences w;
  w.begin("WIFIData", false);
  w.putString("ssid", ssid);
  w.putString("password", pass);
  if (host.length()) w.putString("hostName", host);
  w.putBool("stationmode", true);
  w.end();
  loadWifiSettings();
  if (later) { wifiJoinAtMs = millis() + WIFI_JOIN_DELAY_MS; return "Ok-WiFi-" + ssid; }
  startWifi();
  wifiLostMs = millis();
  return "Ok-ConfigWifiSTA-" + ssid + " (DHCP: http://" + wifiHost + ".local/ once joined, Status shows the address)";
}

// NTP once the board has a network with internet; the RTC follows each NTP time.
void serviceClock() {
  if (!ntpStarted && WiFi.status() == WL_CONNECTED) {
    sntp_set_time_sync_notification_cb(ntpCallback);
    configTzTime(tzRule.c_str(), "pool.ntp.org", "time.google.com");
    ntpStarted = true;
  }
  if (ntpGot) {
    ntpGot = false;
    timeValid = true;
    if (rtcPresent) {
      time_t now = time(nullptr);
      struct tm t;
      localtime_r(&now, &t);
      rtcWrite(t);
    }
  }
}

// The name a Teleonome shows for this board: the factory's device name, else the WiFi hostname
String announcedName() { return deviceName.length() ? deviceName : wifiHost; }

// mDNS after each join (a new address, or a new hostname from ConfigWifiSTA) and each SetDeviceName:
// http://<hostname>.local/, and (2026-12-21, Module-Discovery-Design.pdf) the one service every DigitalStables module
// announces, _digitalstables._tcp, whose TXT says what it is, so a Teleonome finds it by itself: proto (this TXT's
// version), function (field 0 of the data line), serial (the identity), name, hardware, firmware, data (where the
// readings are). Not on the board's own network: there is no Teleonome there.
void startMdns() {
  MDNS.end();
  if (!MDNS.begin(wifiHost.c_str())) { Serial.println("WiFi: mDNS did not start"); return; }
  MDNS.addService("http", "tcp", 80);
  Preferences p;
  p.begin("productdef", true);
  String pcbs = p.getString("pcbs", "");
  p.end();
  MDNS.addService("digitalstables", "tcp", 80);
  MDNS.addServiceTxt("digitalstables", "tcp", "proto", "1");
  MDNS.addServiceTxt("digitalstables", "tcp", "function", "ChinampaWaterSensor");
  MDNS.addServiceTxt("digitalstables", "tcp", "serial", serialNumber());
  MDNS.addServiceTxt("digitalstables", "tcp", "name", announcedName());
  MDNS.addServiceTxt("digitalstables", "tcp", "hardware", pcbs.length() ? pcbs : String("ChinampaWaterSensor"));
  MDNS.addServiceTxt("digitalstables", "tcp", "firmware", String(FIRMWARE_VERSION));
  MDNS.addServiceTxt("digitalstables", "tcp", "data", "/api/sensordata");
  Serial.println("WiFi: mDNS http://" + wifiHost + ".local/, announced as " + announcedName() + " (_digitalstables._tcp)");
}

void checkWifi() {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up != wifiWasUp) {
    if (debug || up) Serial.println(up ? "WiFi: connected to " + wifiSsid + " as " + WiFi.localIP().toString() : String("WiFi: lost"));
    if (up) startMdns();
    wifiWasUp = up;
    wifiLostMs = millis();
  }
  static uint32_t lastTry = 0;
  if (up) { apStop(); lastTry = millis(); }
  else {
    if (!apOn && (!wifiConfigured() || millis() - wifiLostMs > WIFI_AP_AFTER_MS)) apStart();
    if (!wifiConfigured()) lastTry = millis();  // nothing to retry
    if (millis() - lastTry > (apOn ? WIFI_RETRY_WITH_AP_MS : WIFI_RETRY_MS)) {
      if (debug) Serial.println("WiFi: retrying");
      startWifi();
      lastTry = millis();
    }
  }
  if (wifiJoinAtMs && (int32_t)(millis() - wifiJoinAtMs) >= 0) {  // the page's join, after its answer went out
    wifiJoinAtMs = 0;
    startWifi();
    wifiLostMs = lastTry = millis();
  }
  if (scanRunning) {  // collect the page's scan
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_FAILED) scanRunning = false;
    else if (n >= 0) {
      scanCount = 0;
      for (int i = 0; i < n; i++) {  // strongest first, one line per name, hidden networks left out
        String id = WiFi.SSID(i);
        if (!id.length()) continue;
        int k = 0;
        while (k < scanCount && scanNets[k].ssid != id) k++;
        if (k < scanCount) { if (WiFi.RSSI(i) > scanNets[k].rssi) scanNets[k].rssi = WiFi.RSSI(i); continue; }
        if (scanCount < 20) scanNets[scanCount++] = ScanNet{ id, WiFi.RSSI(i), WiFi.encryptionType(i) != WIFI_AUTH_OPEN };
      }
      for (int i = 1; i < scanCount; i++)
        for (int j = i; j > 0 && scanNets[j].rssi > scanNets[j - 1].rssi; j--) { ScanNet t = scanNets[j]; scanNets[j] = scanNets[j - 1]; scanNets[j - 1] = t; }
      WiFi.scanDelete();
      scanRunning = false;
      scanDoneMs = millis();
    }
  }
}

const char *resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_SW: return "restart command";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout (supply dipped)";
    case ESP_RST_EXT: return "reset button";
    default: return "other";
  }
}

template <typename T> void putNum(T &&d, const char *key, float v, int decimals) {
  if (isnan(v) || isinf(v)) d[key] = nullptr;
  else d[key] = serialized(String(v, decimals));
}

template <typename T> void putTime(T &&d, const char *key, uint32_t e) {
  if (e) d[key] = timeText(e);
  else d[key] = nullptr;
}

// ---------------------------------------------------------------- the camera on USB1
// USB1 is a USB-A socket that only carries 5 V (its D+ / D- are not connected): Q6, an SI2301 P-FET, switches the
// 5 V, and its gate is driven through R15 from GPIO23. GPIO low = on. GPIO high would not turn the SI2301 fully
// off, so off = the pin as an input (R16 pulls the gate to 5 V). See Chinampa2SensorBoard usbPower().
// The camera (an ESP32-CAM, FishTankCam) talks to the greenhouse Teleonome, not to this board: this only powers it.
// Camera power is a setting (NVS cws/cam): the page's Camera card, or Cam#on|off over serial.
bool camPower = false;
uint32_t camPowerSinceMs = 0;

void usbPower(bool on) {
  camPower = on;
  if (on) {
    digitalWrite(PIN_USB_POWER, LOW);  // the level first, so the pin never drives high on the way
    pinMode(PIN_USB_POWER, OUTPUT);
    camPowerSinceMs = millis();
  } else {
    pinMode(PIN_USB_POWER, INPUT);
  }
}

void loadCamPower() {
  Preferences p;
  p.begin("cws", true);
  bool on = p.isKey("cam") ? p.getBool("cam", false) : false;
  p.end();
  usbPower(on);
}

String setCamPower(bool on) {
  usbPower(on);
  Preferences p;
  p.begin("cws", false);
  p.putBool("cam", on);
  p.end();
 return on ? "Ok-Cam-camera on (USB1 5 V on)" : "Ok-Cam-camera off (USB1 5 V off)";
}

void addCamJson(JsonDocument &d) {
  JsonObject c = d["cam"].to<JsonObject>();
  c["power"] = camPower;
  if (camPower) c["on_s"] = (millis() - camPowerSinceMs) / 1000; else c["on_s"] = nullptr;
}

void printCamStatus() {
  if (!camPower) Serial.println("camera: off (USB1 5 V off; Cam#on)");
  else Serial.printf("camera: USB1 5 V on for %lu s\n", (millis() - camPowerSinceMs) / 1000);
}

void addFrontPanel(JsonDocument &d);  // further down, next to the displays and LEDs

String stateJson() {
  JsonDocument d;
  d["device"] = "ChinampaWaterSensor";
  d["name"] = deviceName.length() ? deviceName : String("Chinampa Water");
  d["firmware"] = FIRMWARE_VERSION;
  d["utc"] = utcEpoch();  // real Unix time, 0 = the clock is not set
  d["uptime_s"] = millis() / 1000;
  if (timeValid) d["time"] = nowText();
  else d["time"] = nullptr;
  d["reset"] = resetReasonText();
  d["rtc"] = rtcPresent;
  d["ads"] = adsPresent;
  d["rssi"] = WiFi.RSSI();
  d["ssid"] = wifiSsid;
  d["ip"] = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("");
  d["wifi_up"] = WiFi.status() == WL_CONNECTED;
  d["configured"] = wifiConfigured();
  d["host"] = wifiHost;
  d["ap"] = apOn ? apSsid : String("");
  JsonObject sc = d["wifi_scan"].to<JsonObject>();
  sc["running"] = scanRunning;
  if (scanDoneMs) sc["age_s"] = (millis() - scanDoneMs) / 1000; else sc["age_s"] = nullptr;
  JsonArray nets = sc["nets"].to<JsonArray>();
  for (int i = 0; i < scanCount; i++) {
    JsonObject o = nets.add<JsonObject>();
    o["ssid"] = scanNets[i].ssid;
    o["rssi"] = scanNets[i].rssi;
    o["lock"] = scanNets[i].lock;
  }
  d["polls"] = pollCount;
  if (lastPolledMs) d["polled_age_s"] = (millis() - lastPolledMs) / 1000;
  else d["polled_age_s"] = nullptr;

  // pH
  putNum(d, "ph", ph, 2);
  putNum(d, "ph_mv", phMv, 2);
  d["ph_status"] = phStatus();
  d["ph_stable"] = phStable();
  putNum(d, "ph_range_mv", mvRange(), 2);
  d["ph_history_s"] = mvHistoryCount;
  putNum(d, "water_c", waterC, 2);
  d["water_c_source"] = waterSource;
  putNum(d, "j15_c", waterProbeC, 2);
  // fish tank level: distance sensor -> water in cm (the FishTank Daffodil's measuredHeight); null = no reading
  d["tank_fitted"] = TANK_LEVEL_FITTED;
  putNum(d, "tank_cm", tankFresh() ? tankCm : NAN, 1);
  d["tank_ok"] = tankFresh();
  if (tankLastMs) d["tank_age_s"] = (millis() - tankLastMs) / 1000; else d["tank_age_s"] = nullptr;
  JsonObject c = d["ph_cal"].to<JsonObject>();
  c["points"] = cal.points;
  putNum(c, "e7_mv", cal.e7Mv, 2);
  putNum(c, "slope_mv_per_ph", cal.slope25, 2);
  putNum(c, "slope_pct", slopePct(), 1);
  putNum(c, "offset_ph", offsetPh(cal.e7Mv), 2);
  putTime(c, "date", cal.points ? cal.when : 0);
  putNum(c, "age_days", calAgeDays(), 1);
  JsonArray cp = c["pts"].to<JsonArray>();
  for (int i = 0; i < cal.points; i++) {
    JsonObject o = cp.add<JsonObject>();
    putNum(o, "b", cal.buffer[i], 3);
    putNum(o, "mv", cal.mv[i], 2);
    putNum(o, "t", cal.tempC[i], 1);
  }
  c["msg"] = phCalMsg;
  // the wizard in progress (also a serial calibration with pending points)
  if (phPlanCount || pendingCount) {
    JsonObject s = d["ph_session"].to<JsonObject>();
    JsonArray plan = s["plan"].to<JsonArray>();
    for (int i = 0; i < phPlanCount; i++) plan.add(serialized(String(phPlan[i], 2)));
    s["correct"] = phPlanCorrect;
    JsonArray got = s["captured"].to<JsonArray>();
    for (int i = 0; i < pendingCount; i++) {
      JsonObject o = got.add<JsonObject>();
      putNum(o, "nominal", pending[i].nominal, 2);
      putNum(o, "b", pending[i].buffer, 3);
      putNum(o, "mv", pending[i].mv, 2);
      putNum(o, "t", pending[i].tempC, 1);
    }
    if (pendingCount < phPlanCount) putNum(s, "next", phPlan[pendingCount], 2);
    else s["next"] = nullptr;
    if (pendingCount && pendingCount >= phPlanCount) {
      CalFit f = calFit();
      JsonObject p = s["preview"].to<JsonObject>();
      p["ok"] = f.ok;
      p["msg"] = f.msg;
      putNum(p, "slope_pct", f.pct, 1);
      putNum(p, "offset_ph", f.ok ? offsetPh(f.e7) : NAN, 2);
      putNum(p, "worst_ph", pendingCount == 3 ? f.worstPh : NAN, 3);
    }
  }

  // DO
  bool fresh = doFresh();
  putNum(d, "do_mgl", fresh ? doMgL : NAN, 2);
  putNum(d, "do_sat_pct", fresh ? doSatPct : NAN, 1);
  putNum(d, "do_sat_raw", fresh ? doSatRaw : NAN, 4);
  putNum(d, "do_water_c", fresh ? doTempC : NAN, 2);
  d["do_ok"] = fresh;
  if (doLastOkMs) d["do_age_s"] = (millis() - doLastOkMs) / 1000;
  else d["do_age_s"] = nullptr;
  d["do_ok_count"] = doOkCount;
  d["do_fail_count"] = doFailCount;
  d["do_error"] = modbusErrorText(doLastError);
  d["do_stable"] = doStable();
  putNum(d, "do_range_pct", doRange(), 2);
  d["do_history_n"] = doHistoryCount;
  if (doSalinity >= 0) d["do_salinity_ppt"] = doSalinity;
  else d["do_salinity_ppt"] = nullptr;
  putNum(d, "do_pressure_kpa", doPressureKpa, 2);
  JsonObject dc = d["do_cal"].to<JsonObject>();
  dc["air_done"] = doCalAirDone;
  putTime(dc, "air_date", doCalAirWhen);
  dc["zero_done"] = doCalZeroDone;
  putTime(dc, "zero_date", doCalZeroWhen);
  dc["msg"] = doCalMsg;
  if (doSessionActive()) {
    JsonObject s = d["do_session"].to<JsonObject>();
    s["point"] = doSessionPoint;
    s["left_s"] = (doSessionUntilMs - millis()) / 1000;
  }

  putNum(d, "board_c", boardC, 1);
  addCamJson(d);
  addFrontPanel(d);
  JsonObject act = d["action"].to<JsonObject>();
  act["id"] = lastActionId;
  act["ok"] = lastActionOk;
  act["msg"] = lastActionMsg;
  String out;
  serializeJson(d, out);
  return out;
}

// "Ok-CalSave-message" -> "message"
String messageOf(const String &result) {
  int dash = result.indexOf('-', result.indexOf('-') + 1);
  return dash > 0 ? result.substring(dash + 1) : result;
}

float floatOr(const String &v, float fallback) { return v.length() ? v.toFloat() : fallback; }

// loop(): does what a button asked for. Returns "Ok-..." or "Failure-...", as the serial commands do.
String runAction(const WebActionRequest &a) {
  bool force = a.force == "1";
  if (a.what == "phstart") return calStart(a.b, a.correct != "0");
  if (a.what == "phcapture") return calCaptureNext(floatOr(a.t, waterC), force);
  if (a.what == "phredo") return calRedoLast();
  if (a.what == "phsave") return calSave();
  if (a.what == "phcancel") return calClear();
  if (a.what == "phreset") return calReset();
  if (a.what == "dostart") return doSessionStart(a.point);
  if (a.what == "docal") return doCalibrate(a.point, force);
  if (a.what == "dostop") return doSessionStop();
  if (a.what == "dosalinity") return a.v.length() ? doSetSalinity(a.v.toInt()) : String("Failure-DoSalinity-enter a value");
  if (a.what == "dopressure") return doSetPressure(floatOr(a.v, 0));
  if (a.what == "doreadsettings") { doReadSettings(); return doSalinity >= 0 ? "Ok-DO-settings read from the probe" : "Failure-DO-the probe did not answer"; }
  if (a.what == "settime") return setClock(a.dt) ? "Ok-SetTime-clock set to " + nowText() : String("Failure-SetTime-not a valid date and time");
  if (a.what == "restart") { restartAtMs = millis() + 1500; return "Ok-Restart-restarting: reload the page in 10 s"; }
  if (a.what == "setfish") return setFish(a.v);
  if (a.what == "campower") return setCamPower(a.v == "1");
  if (a.what == "wifiscan") {
    if (!scanRunning) { WiFi.scanNetworks(true); scanRunning = true; }
    return "Ok-WiFi-scanning";
  }
  if (a.what == "wifijoin") return configWifiSta(a.ssid, a.pass, "", true);
  return "Failure-action-unknown action " + a.what;
}

void refreshStateCache(bool now) {
  static uint32_t last = 0;
  if (!now && millis() - last < 500) return;
  last = millis();
  String s = stateJson();  // built here in loop(), outside the lock
  xSemaphoreTake(webLock, portMAX_DELAY);
  stateCache = s;
  xSemaphoreGive(webLock);
}

// loop(): the queued action (if any), then the cached state
void serviceWeb() {
  WebActionRequest a;
  bool have = false;
  xSemaphoreTake(webLock, portMAX_DELAY);
  if (actionQueued) { a = queuedAction; have = true; }
  xSemaphoreGive(webLock);
  if (have) {
    String r = runAction(a);
    if (debug) Serial.println("web action " + a.what + ": " + r);
    lastActionId = a.id;
    lastActionOk = r.startsWith("Ok");
    lastActionMsg = messageOf(r);
    xSemaphoreTake(webLock, portMAX_DELAY);
    actionQueued = false;
    xSemaphoreGive(webLock);
    refreshStateCache(true);
  }
  refreshStateCache(false);
  if (restartAtMs && (int32_t)(millis() - restartAtMs) >= 0) ESP.restart();
}

// ---- the web task: these run in AsyncTCP's task, so they only copy and queue
String postArg(AsyncWebServerRequest *r, const char *name) { return r->hasParam(name, true) ? r->getParam(name, true)->value() : String(""); }

// GetSensorData: the readings as one '#' line, the same on the serial port (RS485 later) and at GET /api/sensordata.
// Fields, APPEND ONLY (never reorder): 0 deviceTypeId, 1 serialNumber, 2 utc (Unix seconds, empty = clock not set),
// 3 firmware, 4 pH, 5 pH mV, 6 water temperature C, 7 tank level cm, 8 DO mg/L, 9 DO % saturation, 10 board C,
// 11 WiFi RSSI, 12 IP address, 13 uptime s, 14 name (2026-12-21: the device name, else the WiFi hostname - what a
// telepathon is called). A reading that is not available is an empty field; '#' in the name becomes '-'.
String sensorDataLine(const String &json) {
  JsonDocument d;
  if (deserializeJson(d, json)) return "";
  auto num = [&d](const char *k, int dec) -> String { return d[k].isNull() ? String("") : String(d[k].as<float>(), dec); };
  String l = "ChinampaWaterSensor#" + serialNumber() + "#";
  l += d["utc"].as<unsigned long>() ? String(d["utc"].as<unsigned long>()) : String("");
  l += "#" + String(d["firmware"].as<int>()) + "#" + num("ph", 2) + "#" + num("ph_mv", 2) + "#" + num("water_c", 2) + "#" + num("tank_cm", 1) +
       "#" + num("do_mgl", 2) + "#" + num("do_sat_pct", 1) + "#" + num("board_c", 1) + "#" + String(d["rssi"].as<int>()) + "#" + d["ip"].as<String>() +
       "#" + String(d["uptime_s"].as<unsigned long>());
  String name = announcedName();
  name.replace("#", "-");
  l += "#" + name;
  return l;
}

void setupWeb() {
  webLock = xSemaphoreCreateMutex();
  refreshStateCache(true);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *r) {
    AsyncWebServerResponse *res = r->beginResponse(200, "text/html", WEB_PAGE_GZ, WEB_PAGE_GZ_LEN);
    res->addHeader("Content-Encoding", "gzip");
    res->addHeader("Cache-Control", "no-cache");
    r->send(res);
  });
  server.on("/api/state", HTTP_GET, [](AsyncWebServerRequest *r) {
    if (!r->hasParam("ui")) { lastPolledMs = millis(); pollCount = pollCount + 1; }  // the page adds ui=1
    String copy;
    xSemaphoreTake(webLock, portMAX_DELAY);
    copy = stateCache;
    xSemaphoreGive(webLock);
    AsyncWebServerResponse *res = r->beginResponse(200, "application/json", copy);
    res->addHeader("Cache-Control", "no-cache");
    r->send(res);
  });
  server.on("/api/sensordata", HTTP_GET, [](AsyncWebServerRequest *r) {
    String copy;
    xSemaphoreTake(webLock, portMAX_DELAY);
    copy = stateCache;
    xSemaphoreGive(webLock);
    AsyncWebServerResponse *res = r->beginResponse(200, "text/plain", sensorDataLine(copy));
    res->addHeader("Cache-Control", "no-cache");
    r->send(res);
  });
  server.on("/api/action", HTTP_POST, [](AsyncWebServerRequest *r) {
    String what = postArg(r, "do");
    if (!what.length()) { r->send(400, "application/json", "{\"ok\":false,\"msg\":\"no action\"}"); return; }
    uint32_t id = 0;
    xSemaphoreTake(webLock, portMAX_DELAY);
    if (!actionQueued) {
      id = ++actionSeq;
      queuedAction = WebActionRequest{ id, what, postArg(r, "b"), postArg(r, "t"), postArg(r, "force"), postArg(r, "point"), postArg(r, "v"), postArg(r, "dt"), postArg(r, "correct"),
                                       postArg(r, "ssid"), postArg(r, "pass") };
      actionQueued = true;
    }
    xSemaphoreGive(webLock);
    if (!id) { r->send(409, "application/json", "{\"ok\":false,\"msg\":\"busy with the last request - try again\"}"); return; }
    r->send(200, "application/json", "{\"ok\":true,\"id\":" + String(id) + "}");
  });
  server.onNotFound([](AsyncWebServerRequest *r) { r->send(404, "text/plain", "Not found. The page is at /, the readings at /api/state\n"); });
  server.begin();
}

// ---------------------------------------------------------------- displays (as Chinampa2SensorBoard)
struct DisplaySlot { uint8_t i2cAddress, firstCom; };
// The front panel is printed per sensor (as built, 2026-12-16): top row 0x70, middle 0x71, bottom 0x72; within a
// chip COM0-3 is the left display and COM4-7 the right one.
//   top     TDS  (not fitted) | DO
//   middle  EC   (not fitted) | pH
//   bottom  ORP  (not fitted) | water temperature
// Build 1's top-row driver (IC5, 0x70) has SDA and SCL swapped on the PCB (pins 26/27), so it never answers and the
// top row stays dark. DO is shown on the ORP display instead (bottom left; its label cycle reads "do"); the EC
// display (middle left) is kept for the RS485 EC probe. Fixed boards: put DO back on { 0x70, 4 }.
//                               pH          water C      DO mg/L      TDS          (dead DO)    EC
const DisplaySlot slots[6] = { { 0x71, 4 }, { 0x72, 4 }, { 0x72, 0 }, { 0x70, 0 }, { 0x70, 4 }, { 0x71, 0 } };
const uint8_t chipAddresses[3] = { 0x70, 0x71, 0x72 };
bool chipPresent[3] = { false, false, false };
uint8_t displayRam[3][8];
const uint8_t DIGITS[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };

uint8_t segmentsFor(char c) {
  if (c >= '0' && c <= '9') return DIGITS[c - '0'];
  switch (c) {
    case 'A': case 'a': return 0x77;
    case 'b': case 'B': return 0x7C;
    case 'C': return 0x39;
    case 'c': return 0x58;
    case 'd': case 'D': return 0x5E;
    case 'E': case 'e': return 0x79;
    case 'F': case 'f': return 0x71;
    case 'G': case 'g': return 0x3D;
    case 'H': return 0x76;
    case 'h': return 0x74;
    case 'I': case 'i': return 0x06;
    case 'L': case 'l': return 0x38;
    case 'n': case 'N': return 0x54;
    case 'O': return 0x3F;
    case 'o': return 0x5C;
    case 'P': case 'p': return 0x73;
    case 'r': case 'R': return 0x50;
    case 'S': case 's': return 0x6D;
    case 't': case 'T': return 0x78;
    case 'U': return 0x3E;
    case 'u': case 'v': return 0x1C;  // v: as close as 7 segments get
    case 'y': case 'Y': return 0x6E;
    case '-': return 0x40;
    case '_': return 0x08;
  }
  return 0;
}

bool ht16k33Command(uint8_t a, uint8_t cmd) {
  Wire.beginTransmission(a);
  Wire.write(cmd);
  return Wire.endTransmission() == 0;
}

void initDisplays() {
  for (int i = 0; i < 3; i++) {
    chipPresent[i] = ht16k33Command(chipAddresses[i], 0x21);  // oscillator on
    if (chipPresent[i]) {
      ht16k33Command(chipAddresses[i], 0xA0);
      ht16k33Command(chipAddresses[i], 0xE0 | 4);  // brightness 4 of 15: the site is off-grid
      ht16k33Command(chipAddresses[i], 0x81);      // display on, no blink
    }
    memset(displayRam[i], 0, 8);
  }
}

void flushDisplays() {
  for (int i = 0; i < 3; i++) {
    if (!chipPresent[i]) continue;
    Wire.beginTransmission(chipAddresses[i]);
    Wire.write(0x00);
    for (int c = 0; c < 8; c++) { Wire.write(displayRam[i][c]); Wire.write(0x00); }
    Wire.endTransmission();
  }
}

void showText(int slot, const char *text) {
  uint8_t seg[8];
  int n = 0;
  for (const char *p = text; *p && n < 8; p++) {
    if (*p == '.' && n > 0 && !(seg[n - 1] & 0x80)) seg[n - 1] |= 0x80;
    else if (*p == '.') seg[n++] = 0x80;
    else seg[n++] = segmentsFor(*p);
  }
  int chip = -1;
  for (int i = 0; i < 3; i++) if (chipAddresses[i] == slots[slot].i2cAddress) chip = i;
  if (chip < 0) return;
  for (int d = 0; d < 4; d++) {
    int src = n - 4 + d;
    displayRam[chip][slots[slot].firstCom + d] = src >= 0 ? seg[src] : 0;
  }
}

void showValue(int slot, float v, int decimals) {
  char b[12];
  if (isnan(v)) snprintf(b, sizeof(b), "----");
  else if (v >= 9999.5f || v <= -999.5f) snprintf(b, sizeof(b), v > 0 ? "HI" : "LO");
  else {
    while (decimals > 0 && fabs(v) >= powf(10, 4 - decimals) - 0.5f) decimals--;  // as many decimals as fit
    snprintf(b, sizeof(b), "%.*f", decimals, v);
  }
  showText(slot, b);
}

// Shown: DO mg/L (on the ORP display), pH, water C (see slots). EC reads "nA" (label "EC") until the RS485 EC probe
// is in; TDS dark (dead driver).
// Network, calibration state and clock are on the LEDs and the page. A pH problem shows on the pH display
// itself: noPr (nothing on J9) or Err (no ADC / amplifier at a rail).
void updateDisplays() {
  bool label = (millis() % LABEL_EVERY_MS) < LABEL_MS;
  showText(3, ""); showText(4, "");
  uint32_t inMinute = millis() % IP_SHOW_EVERY_MS;
  if (inMinute >= IP_SHOW_AT_MS && inMinute < IP_SHOW_AT_MS + IP_SHOW_MS) {
    // the IP address, one number per display in reading order: EC, pH (middle row), DO, temperature (bottom row)
    IPAddress ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP() : (apOn ? AP_IP : IPAddress(0, 0, 0, 0));
    const int order[4] = { 5, 0, 2, 1 };  // slots: EC, pH, DO, water C
    if ((uint32_t)ip == 0) { showText(order[0], "no"); showText(order[1], "IP"); showText(order[2], ""); showText(order[3], ""); }
    else {
      char b[8];
      for (int i = 0; i < 4; i++) { snprintf(b, sizeof(b), i < 3 ? "%u." : "%u", ip[i]); showText(order[i], b); }
    }
    flushDisplays();
    return;
  }
  if (label) {
    showText(0, "PH"); showText(1, "t"); showText(2, "do"); showText(5, "EC");
  } else {
    showText(5, "nA");  // no EC probe yet (Renke RS-ECW-N01 on order)
    if (adsPresent && !isnan(phMv) && !phRailFault() && phNoProbe()) showText(0, "noPr");
    else if (phFault()) showText(0, "Err");
    else showValue(0, ph, 2);
    showValue(1, waterC, 1);
    showValue(2, doFresh() ? doMgL : NAN, 2);
  }
  flushDisplays();
}

// ---------------------------------------------------------------- LEDs
Adafruit_NeoPixel leds(NUM_LEDS, PIN_LEDS, NEO_GRB + NEO_KHZ800);
// What each LED should show, worked out once: the LEDs and the page (/api/state "leds") use the same answer.
// The rule (Ari, 2026-12-16): green = a reading and it is good, yellow = a reading, borderline, red = a reading and
// it is bad, cyan = NO reading (sensor missing, not answering, no probe). Off = not fitted / nothing to say.
// LED1 is top left, LED2 top right, LED3 middle left ... (the chain order, the front's reading order):
//   LED1 TDS, LED2 DO (top row, dead on Build 1), LED3 EC (no probe yet): off
//   LED5 DO (on Build 1 DO is on the ORP display, bottom left): by the fish (see FISH): silver perch green >= 5 mg/L, yellow 3-5, red below 3; cyan no reading
//   LED4 pH:    green 6.8-7.2, yellow 6.5-6.8 and 7.2-8.5, red outside 6.5-8.5; cyan no probe / fault / no ADC
//   LED6 water: by the fish (see FISH): silver perch green 22-28 C, yellow 18-22 / 28-31; cyan no sensor (25 C assumed)
//   WATER LEVEL group, LED7 top left, LED8 top right, LED9 bottom left, LED10 bottom right:
//     LED7 level sensor (green reading, cyan none), LED8 WiFi (green joined / red not),
//     LED9 read by Chinampa in the last 2 min (blue / off), LED10 calibration open (blue), clock not set (yellow)
// LedColor (off/green/yellow/red/blue) is in SketchTypes.h
const char *LED_COLOR_NAMES[] = { "off", "green", "yellow", "red", "blue", "cyan" };
uint8_t ledState[NUM_LEDS];

LedColor band(float v, float greenLo, float greenHi, float yellowLo, float yellowHi) {
  if (isnan(v)) return LED_CYAN;  // no reading
  if (v >= greenLo && v <= greenHi) return LED_GREEN;
  if (v >= yellowLo && v <= yellowHi) return LED_YELLOW;
  return LED_RED;
}

void computeLeds() {
  for (int i = 0; i < NUM_LEDS; i++) ledState[i] = LED_OFF;
  // Build 1: DO is on the bottom-left (ORP) display, so its LED is LED5 there; LED2 (top row, dead) stays off
  ledState[4] = doFresh() ? band(doMgL, fish().doGreen, 1000, fish().doYellow, 1000) : LED_CYAN;
  ledState[3] = phFault() ? LED_CYAN : band(ph, LED_PH_GREEN_LO, LED_PH_GREEN_HI, LED_PH_YELLOW_LO, LED_PH_YELLOW_HI);
  ledState[5] = strcmp(waterSource, "default") == 0 ? LED_CYAN : band(waterC, fish().tGreenLo, fish().tGreenHi, fish().tYellowLo, fish().tYellowHi);
  ledState[6] = !TANK_LEVEL_FITTED ? LED_OFF : (tankFresh() ? LED_GREEN : LED_CYAN);
  ledState[7] = WiFi.status() == WL_CONNECTED ? LED_GREEN : LED_RED;
  ledState[8] = lastPolledMs && millis() - lastPolledMs < POLLED_RECENTLY_MS ? LED_BLUE : LED_OFF;
  ledState[9] = (phPlanCount || pendingCount || doSessionActive()) ? LED_BLUE : (timeValid ? LED_OFF : LED_YELLOW);
}

void updateLeds() {
  // Build 1's LED footprint lost its nets after routing: the copper puts VDD on the data line and DOUT on 5 V, so
  // on that board these never light (the page shows them instead). Fixed boards light as the page does.
  const uint32_t rgb[] = { 0, leds.Color(0, 30, 0), leds.Color(25, 18, 0), leds.Color(30, 0, 0), leds.Color(0, 0, 30), leds.Color(0, 22, 22) };
  computeLeds();
  for (int i = 0; i < NUM_LEDS; i++) leds.setPixelColor(i, rgb[ledState[i]]);
  leds.show();
}

// The front panel for the page, so it can draw the board as it is now: "segments" = the 4 digit bytes of each
// display (bit 0 = a ... bit 6 = g, bit 7 = dp) in the front's reading order (TDS, DO, EC, pH, ORP, temperature),
// "leds" = LED1-LED10's colours, "led_limits" = the bands behind them.
void addFrontPanel(JsonDocument &d) {
  computeLeds();
  JsonArray seg = d["segments"].to<JsonArray>();
  for (int row = 0; row < 3; row++)          // chips 0x70, 0x71, 0x72 = top, middle, bottom rows
    for (int com = 0; com < 8; com++) seg.add(displayRam[row][com]);  // COM0-3 left display, COM4-7 right
  JsonArray l = d["leds"].to<JsonArray>();
  for (int i = 0; i < NUM_LEDS; i++) l.add(LED_COLOR_NAMES[ledState[i]]);
  JsonObject lim = d["led_limits"].to<JsonObject>();
  lim["do_green_mgl"] = fish().doGreen;
  lim["do_yellow_mgl"] = fish().doYellow;
  JsonArray a;
  a = lim["ph_green"].to<JsonArray>(); a.add(LED_PH_GREEN_LO); a.add(LED_PH_GREEN_HI);
  a = lim["ph_yellow"].to<JsonArray>(); a.add(LED_PH_YELLOW_LO); a.add(LED_PH_YELLOW_HI);
  a = lim["t_green"].to<JsonArray>(); a.add(fish().tGreenLo); a.add(fish().tGreenHi);
  a = lim["t_yellow"].to<JsonArray>(); a.add(fish().tYellowLo); a.add(fish().tYellowHi);
  d["fish"] = fish().key;
  d["fish_name"] = fish().name;
  JsonArray fo = d["fish_options"].to<JsonArray>();
  for (int i = 0; i < FISH_COUNT; i++) { JsonObject o = fo.add<JsonObject>(); o["key"] = FISH[i].key; o["name"] = FISH[i].name; }
}

// ---------------------------------------------------------------- serial commands
String field(const String &s, int n) {
  int start = 0;
  for (int i = 0; i < n; i++) {
    start = s.indexOf('#', start);
    if (start < 0) return "";
    start++;
  }
  int end = s.indexOf('#', start);
  String f = end < 0 ? s.substring(start) : s.substring(start, end);
  f.trim();
  return f;
}

void printStatus() {
  Serial.printf("ChinampaWaterSensor firmware %d, up %lu s, last reset: %s\n", FIRMWARE_VERSION, millis() / 1000, resetReasonText());
  Serial.printf("fish: %s (water %.0f-%.0f C, DO %.0f mg/L and up)\n", fish().name, fish().tGreenLo, fish().tGreenHi, fish().doGreen);
  Serial.printf("clock: %s\n", timeValid ? nowText().c_str() : (rtcPresent ? "NOT SET (SetTime)" : "no RTC found, NOT SET (SetTime)"));
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("WiFi: %s as %s, RSSI %d dBm, read %lu times, last %s\n", wifiSsid.c_str(), WiFi.localIP().toString().c_str(), WiFi.RSSI(), (unsigned long)pollCount,
                  lastPolledMs ? (String((millis() - lastPolledMs) / 1000) + " s ago").c_str() : "never");
  else Serial.printf("WiFi: not connected to %s\n", wifiSsid.c_str());
  if (!adsPresent) Serial.println("pH: ADS1115 at 0x48 NOT FOUND");
  else Serial.printf("pH: %.2f (%s), %.2f mV, %s (range %.2f mV over 30 s), at %.2f C from %s\n", ph, phStatus(), phMv, phStable() ? "stable" : "settling", mvRange(), waterC, waterSource);
  Serial.printf("pH calibration: %u point(s), E7 %.2f mV, slope %.2f mV/pH at 25 C = %.1f%%, date %s, age %.1f days\n", cal.points, cal.e7Mv, cal.slope25, slopePct(),
                cal.points && cal.when ? timeText(cal.when).c_str() : "-", calAgeDays());
  for (int i = 0; i < cal.points; i++) Serial.printf("   point %d: pH %.3f = %.2f mV at %.1f C\n", i + 1, cal.buffer[i], cal.mv[i], cal.tempC[i]);
  for (int i = 0; i < pendingCount; i++) Serial.printf("   pending %d: pH %.2f buffer (%.3f) = %.2f mV at %.1f C\n", i + 1, pending[i].nominal, pending[i].buffer, pending[i].mv, pending[i].tempC);
  if (doFresh()) Serial.printf("DO: %.2f mg/L, %.1f%% saturation (raw %.4f), %.2f C, %lu ok / %lu failed\n", doMgL, doSatPct, doSatRaw, doTempC, (unsigned long)doOkCount, (unsigned long)doFailCount);
  else Serial.printf("DO: no reading (%s), %lu ok / %lu failed\n", modbusErrorText(doLastError), (unsigned long)doOkCount, (unsigned long)doFailCount);
  Serial.printf("DO settings: salinity %d ppt, air pressure %.2f kPa; 100%% point %s, zero point %s\n", doSalinity, doPressureKpa,
                doCalAirDone ? (doCalAirWhen ? timeText(doCalAirWhen).c_str() : "done (no date)") : "never", doCalZeroDone ? (doCalZeroWhen ? timeText(doCalZeroWhen).c_str() : "done (no date)") : "never");
  Serial.printf("temperatures: J15 probe %.2f C, board %.2f C\n", waterProbeC, boardC);
  if (!TANK_LEVEL_FITTED) Serial.println("tank level: not read here (TANK_LEVEL_FITTED false)");
  else if (tankFresh()) Serial.printf("tank level: %.1f cm to the water (%lu frames, %lu bad)\n", tankCm, (unsigned long)tankFrames, (unsigned long)tankBadFrames);
  else Serial.printf("tank level: no reading (%lu frames, %lu bad): A02YYUW TX on J5 E33, power on J15 V33/GND?\n", (unsigned long)tankFrames, (unsigned long)tankBadFrames);
  printCamStatus();
}

// ---- PaulaDeployer / factory (as Chinampa and Daffodil): the same NVS namespaces and keys as
// DigitalStablesEsp32Lib's Esp32SecretManager, so what the serial number extractor wrote during a deploy is read back here.
uint32_t buildStamp() {  // VitalSignsTracker::buildStamp: YYMMDDHH of the compile
  static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  const char *date = __DATE__, *tm = __TIME__;
  uint32_t month = 0;
  for (uint32_t i = 0; i < 12; i++) if (strncmp(date, months + i * 3, 3) == 0) { month = i + 1; break; }
  return (((uint32_t)atoi(date + 7) % 100 * 100 + month) * 100 + (uint32_t)atoi(date + 4)) * 100 + (uint32_t)atoi(tm);
}

String serialNumber() {
  char sn[13];
  snprintf(sn, sizeof(sn), "%012llx", ESP.getEfuseMac());
  return sn;
}

String nvsString(const char *ns, const char *key) {
  Preferences p;
  p.begin(ns, true);
  String v = p.isKey(key) ? p.getString(key, "") : String("");
  p.end();
  return v;
}

void nvsPutString(const char *ns, const char *key, const String &v) {
  Preferences p;
  p.begin(ns, false);
  p.putString(key, v);
  p.end();
}

void loadDeviceNames() {
  deviceName = nvsString("DeviceSenInf", "devicename");
  deviceShortName = nvsString("DeviceSenInf", "deviceshortname");
}

void setProductDefinition(const String &line) {  // SetProductDefinition#<name>#<powerSource>#<battery>#<pcbs>#<firmware>
  Preferences p;
  p.begin("productdef", false);
  p.putString("name", field(line, 1));
  p.putString("power", field(line, 2));
  p.putString("battery", field(line, 3));
  p.putString("pcbs", field(line, 4));
  p.putString("firmware", field(line, 5));
  p.putULong("labelBuild", buildStamp());
  p.putUChar("identPend", 2);  // DEVICE_IDENTITY_REASON_LABEL_CHANGED, as Esp32SecretManager
  p.end();
}

// the same reply as Daffodil's / Chinampa's, field for field, so PaulaDeployer reads it the same way
void printProductDefinition() {
  Preferences p;
  p.begin("productdef", false);
  String name = p.getString("name", ""), power = p.getString("power", ""), battery = p.getString("battery", ""), pcbs = p.getString("pcbs", ""),
         firmware = p.getString("firmware", "");
  uint32_t labelBuild = p.getULong("labelBuild", 0);
  unsigned long commission = p.getULong("commission", 0);
  if (commission < 1704067200UL && timeValid) {  // before 2024: never set
    commission = nowEpoch();
    p.putULong("commission", commission);
  }
  p.end();
  Preferences w;
  w.begin("WIFIData", true);
  String ssid = w.isKey("ssid") ? w.getString("ssid", "") : "", pass = w.isKey("password") ? w.getString("password", "") : "",
         apSsid = w.isKey("softAPSSID") ? w.getString("softAPSSID", "") : "", apPass = w.isKey("softAPPASS") ? w.getString("softAPPASS", "") : "",
         host = w.isKey("hostName") ? w.getString("hostName", "") : "";
  bool station = w.isKey("stationmode") ? w.getBool("stationmode", false) : false;
  w.end();
  Serial.println("Ok-GetProductDefinition#" + name + "#" + power + "#" + battery + "#" + pcbs + "#" + firmware + "#" + String(commission) + "#" + ssid + "#" + pass + "#" +
                 apSsid + "#" + apPass + "#" + host + "#" + (station ? "Station" : "AccessPoint") + "#" + String((unsigned long)nowEpoch()) + "#" + deviceName + "#" +
                 deviceShortName + "#" + serialNumber() + "#" + String(labelBuild) + "#" + String(buildStamp()));
}

// SetTime from PaulaDeployer: SetTime#<day>#<month>#<yy>#<day of week>#<hour>#<minute>#<second>
bool setClockPaula(const String &line) {
  char b[24];
  snprintf(b, sizeof(b), "20%02ld-%02ld-%02ld %02ld:%02ld:%02ld", field(line, 3).toInt(), field(line, 2).toInt(), field(line, 1).toInt(), field(line, 5).toInt(),
           field(line, 6).toInt(), field(line, 7).toInt());
  return setClock(b);
}

// ---------------------------------------------------------------- packet codes (TOTP)
// The customer's shared secret (SetSecret#<base32>#<digits>#<period>, stored as Esp32SecretManager does). Standard TOTP
// on real UTC: the same codes as Paula's GetCommandCode and the framework. VerifyUserCode accepts any step of the last
// 15 minutes and one ahead, and is locked for an hour after 5 wrong codes (as Cleotilde).
#define TOTP_STEP_SEC 30
#define VERIFY_STEPS_BACK 30
#define VERIFY_MAX_FAILURES 5
#define VERIFY_LOCKOUT_SEC 3600UL
uint32_t totpFailSec[VERIFY_MAX_FAILURES];
int totpFailPos = 0;

long totpAt(uint32_t utc) {
  String secret = nvsString("SecretManager", "Secret");
  if (!secret.length()) return -1;
  TOTP t(secret.c_str());
  return t.gen_code((long)utc);
}

bool totpLocked() {
  uint32_t now = millis() / 1000;
  int n = 0;
  for (int i = 0; i < VERIFY_MAX_FAILURES; i++)
    if (totpFailSec[i] && now - totpFailSec[i] < VERIFY_LOCKOUT_SEC) n++;
  return n >= VERIFY_MAX_FAILURES;
}

bool totpVerify(long code) {
  if (!timeValid || totpLocked()) return false;
  long step = (long)utcEpoch() / TOTP_STEP_SEC;
  for (long st = step - VERIFY_STEPS_BACK; st <= step + 1; st++)
    if (totpAt((uint32_t)(st * TOTP_STEP_SEC)) == code) return true;
  totpFailSec[totpFailPos] = max<uint32_t>(1, millis() / 1000);
  totpFailPos = (totpFailPos + 1) % VERIFY_MAX_FAILURES;
  return false;
}

void printHelp() {
  Serial.println("Status | debug#0|1 | Restart | Help | Ping | GetFirmware | GetSerialNumber | GetProductDefinition");
  Serial.println("Data: GetSensorData (one # line, also GET /api/sensordata) | SetSecret#<base32>#6#30 | GetCommandCode | VerifyUserCode#<code> | SetTimezone#<TZ rule>");
  Serial.println("SetTime#YYYY-MM-DD HH:MM:SS (local time)");
  Serial.println("pH calibration: CalPh#<buffer pH>[#<buffer temperature C>][#force] for each buffer (1-3), then CalSave | CalClear | CalReset");
  Serial.println("DO probe: DoRead | DoSalinity#<ppt> (0 for fresh water) | DoPressure#<kPa> | DoGetSettings | DoCalibrate#air|zero[#force] | DoFind (search every baud rate)");
  Serial.println("Fish: SetFish#silverperch | SetFish#trout (sets the water temperature and DO bands)");
  Serial.println("Camera on USB1: Cam#on | Cam#off (5 V on USB1 for the ESP32-CAM)");
  Serial.println("Any RS485 probe: MbRead#<address>#<register>#<count> | MbWrite#<address>#<register>#<value> (decimal or 0x..)");
  Serial.println("WiFi: ConfigWifiSTA#<ssid>#<password>#<hostname> (join a network, DHCP, mDNS <hostname>.local); no network saved = own network, http://192.168.50.1/");
  Serial.println("Web: http://" + wifiHost + ".local/ (page with the calibration wizards), /api/state (JSON), /api/sensordata (Chinampa's line)");
}

void handleCommand(String line) {
  line.trim();
  String c = field(line, 0);
  if (c.equalsIgnoreCase("Status")) {
    printStatus();
  } else if (c.equalsIgnoreCase("SetTime")) {
    bool ok = field(line, 7).length() ? setClockPaula(line) : setClock(field(line, 1));
    Serial.println(ok ? "Ok-SetTime-" + nowText() : String("Failure-SetTime-SetTime#YYYY-MM-DD HH:MM:SS"));
  } else if (c.equalsIgnoreCase("CalPh")) {
    // CalPh#6.86 | CalPh#6.86#18.5 | CalPh#6.86#force | CalPh#6.86#18.5#force
    String f2 = field(line, 2), f3 = field(line, 3);
    bool force = f2.equalsIgnoreCase("force") || f3.equalsIgnoreCase("force");
    float t = (f2.length() && !f2.equalsIgnoreCase("force")) ? f2.toFloat() : waterC;
    Serial.println(calPoint(field(line, 1).toFloat(), t, true, force));
  } else if (c.equalsIgnoreCase("CalSave")) {
    Serial.println(calSave());
  } else if (c.equalsIgnoreCase("CalClear")) {
    Serial.println(calClear());
  } else if (c.equalsIgnoreCase("CalReset")) {
    Serial.println(calReset());
  } else if (c.equalsIgnoreCase("DoRead")) {
    readDo(true);
    printStatus();
  } else if (c.equalsIgnoreCase("DoSalinity")) {
    String v = field(line, 1);
    Serial.println(v.length() ? doSetSalinity(v.toInt()) : String("Failure-DoSalinity-DoSalinity#<0-40 ppt>"));
  } else if (c.equalsIgnoreCase("DoPressure")) {
    Serial.println(doSetPressure(field(line, 1).toFloat()));
  } else if (c.equalsIgnoreCase("MbRead") || c.equalsIgnoreCase("MbWrite")) {
    // numbers in decimal or 0x hex
    long a = strtol(field(line, 1).c_str(), nullptr, 0), r = strtol(field(line, 2).c_str(), nullptr, 0), v = strtol(field(line, 3).c_str(), nullptr, 0);
    if (!field(line, 3).length()) Serial.println("Failure-" + c + "-" + c + "#<address>#<register>#<" + (c.equalsIgnoreCase("MbRead") ? "count" : "value") + ">");
    else Serial.println(c.equalsIgnoreCase("MbRead") ? mbRead(a, r, v) : mbWrite(a, r, v));
  } else if (c.equalsIgnoreCase("DoFind")) {
    bool wasDebug = debug;
    debug = true;  // print each raw reply
    Serial.println(doFind());
    debug = wasDebug;
  } else if (c.equalsIgnoreCase("DoGetSettings") || c.equalsIgnoreCase("DoGetSalinity")) {
    doReadSettings();
    Serial.printf("salinity %d ppt, air pressure %.2f kPa (-1 / nan = the probe did not answer)\n", doSalinity, doPressureKpa);
  } else if (c.equalsIgnoreCase("DoCalibrate")) {
    Serial.println(doCalibrate(field(line, 1), field(line, 2).equalsIgnoreCase("force")));
  } else if (c.equalsIgnoreCase("debug")) {
    debug = field(line, 1).toInt() > 0;
    Serial.println("Ok-debug");
  } else if (c.equalsIgnoreCase("Restart")) {
    Serial.println("Ok-Restart");
    delay(200);
    ESP.restart();
  } else if (c.equalsIgnoreCase("Ping")) {
    Serial.println("Ok-Ping");
  } else if (c.equalsIgnoreCase("GetFirmware")) {
    Serial.println("Version " + String(FIRMWARE_VERSION) + " " FIRMWARE_BUILD_TIME);
    Serial.println("Ok-GetFirmware");
  } else if (c.equalsIgnoreCase("GetSerialNumber")) {
    Serial.println(serialNumber());
    Serial.println("Ok-GetSerialNumber");
  } else if (c.equalsIgnoreCase("SetProductDefinition")) {
    setProductDefinition(line);
    Serial.println("Ok-SetProductDefinition");
  } else if (c.equalsIgnoreCase("GetProductDefinition")) {
    printProductDefinition();
  } else if (c.equalsIgnoreCase("SetSecret")) {  // SetSecret#<secret>#<digits>#<period s>, as Esp32SecretManager::saveSecret
    Preferences p;
    p.begin("SecretManager", false);
    p.putString("Secret", field(line, 1));
    p.putUInt("NumberDigits", field(line, 2).toInt());
    p.putUInt("PeriodSeconds", field(line, 3).toInt());
    p.end();
    Serial.println("Ok-SetSecret");
  } else if (c.equalsIgnoreCase("SetFish")) {
    Serial.println(setFish(field(line, 1)));
  } else if (c.equalsIgnoreCase("Cam") || c.equalsIgnoreCase("Usb")) {
    String v = field(line, 1);
    if (v.equalsIgnoreCase("on") || v == "1") Serial.println(setCamPower(true));
    else if (v.equalsIgnoreCase("off") || v == "0") Serial.println(setCamPower(false));
    else { printCamStatus(); Serial.println("Failure-Cam-Cam#on | Cam#off"); }
  } else if (c.equalsIgnoreCase("SetDeviceName")) {
    nvsPutString("DeviceSenInf", "devicename", field(line, 1));
    loadDeviceNames();
    if (WiFi.status() == WL_CONNECTED) startMdns();  // the Teleonomes see the new name at once
    Serial.println("Ok-SetDeviceName");
  } else if (c.equalsIgnoreCase("SetDeviceShortName")) {
    nvsPutString("DeviceSenInf", "deviceshortname", field(line, 1));
    loadDeviceNames();
    Serial.println("Ok-SetDeviceShortName");
  } else if (c.equalsIgnoreCase("ConfigWifiSTA")) {
    Serial.println(configWifiSta(field(line, 1), field(line, 2), field(line, 3)));
  } else if (c.equalsIgnoreCase("SetTimezone")) {
    String z = field(line, 1);
    if (!z.length()) { Serial.println("Failure-SetTimezone-SetTimezone#<TZ rule>, e.g. AEST-10AEDT,M10.1.0,M4.1.0/3 (now " + tzRule + ")"); }
    else {
      tzRule = z;
      Preferences zp;
      zp.begin("cws", false);
      zp.putString("tz", tzRule);
      zp.end();
      setenv("TZ", tzRule.c_str(), 1);
      tzset();
      Serial.println("Ok-SetTimezone-" + tzRule + " (local time now " + nowText() + ")");
    }
  } else if (c.equalsIgnoreCase("GetSensorData")) {
    Serial.println(sensorDataLine(stateJson()));
    Serial.println("Ok-GetSensorData");
  } else if (c.equalsIgnoreCase("GetCommandCode")) {
    long code = timeValid ? totpAt(utcEpoch()) : -2;
    if (code == -2) Serial.println("Failure-GetCommandCode-clock not set");
    else if (code < 0) Serial.println("Failure-NoSecret");
    else Serial.printf("%06ld\n", code);
  } else if (c.equalsIgnoreCase("VerifyUserCode")) {
    String cs = field(line, 1);
    Serial.println(cs.length() && totpVerify(cs.toInt()) ? "Ok-Valid Code" : "Failure-Invalid Code");
  } else if (c.equalsIgnoreCase("Help")) {
    printHelp();
    Serial.println("Ok-Help");
  } else {
    Serial.println("Failure-" + c + "-unknown command, type Help");
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.printf("\nChinampaWaterSensor firmware %d (last reset: %s)\n", FIRMWARE_VERSION, resetReasonText());

  esp_task_wdt_config_t wdt = { .timeout_ms = WATCHDOG_S * 1000, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(NULL);

  pinMode(PIN_USB_POWER, INPUT);  // USB1 off until the camera setting is read (loadCamPower(), after the web lock exists)
  pinMode(RS485_DERE, OUTPUT);
  digitalWrite(RS485_DERE, LOW);
  Serial2.begin(DO_BAUD, SERIAL_8N1, RS485_RX, RS485_TX);
  setupTank();

  Wire.begin(I2C_SDA, I2C_SCL);
  setupClock();
  loadCalibration();
  loadDoCalDates();
  loadFish();
  loadDeviceNames();
  setupPh();
  initDisplays();
  leds.begin();
  for (int i = 0; i < NUM_LEDS; i++) leds.setPixelColor(i, 0);
  leds.show();

  waterTemp.begin();
  boardTemp.begin();
  waterTemp.setWaitForConversion(false);
  boardTemp.setWaitForConversion(false);

  loadWifiSettings();
  startWifi();
  setupWeb();
  loadCamPower();  // the camera on USB1, if it was left on

  Serial.printf("ADS1115 0x48 %s, RTC %s, clock %s, pH calibration %u point(s). Type Help.\n", adsPresent ? "ok" : "NOT FOUND", rtcPresent ? "ok" : "NOT FOUND",
                timeValid ? nowText().c_str() : "not set", cal.points);
  Serial.println("Ok-Ready");  // PaulaDeployer: the board has just booted - it sends its command again
}

void loop() {
  esp_task_wdt_reset();
  static String line;
  static uint32_t lastCharMs = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    lastCharMs = millis();
    if (ch == '\n' || ch == '\r') { if (line.length()) handleCommand(line); line = ""; }
    else if (line.length() < 200) line += ch;
  }
  if (line.length() && millis() - lastCharMs > 150) { handleCommand(line); line = ""; }  // PaulaDeployer sends no newline
  serviceWeb();
  checkWifi();
  serviceClock();
  samplePh();
  updatePh();
  readTemperatures();
  readTank();
  readDo();  // blocks up to 1 s if the probe does not answer
  if (doSessionUntilMs && !doSessionActive()) doSessionStop();  // a forgotten DO calibration closes itself after 20 min
  static uint32_t lastDisplay = 0, lastDebug = 0;
  if (millis() - lastDisplay >= DISPLAY_EVERY_MS) {
    lastDisplay = millis();
    updateDisplays();
    updateLeds();
  }
  if (debug && millis() - lastDebug >= 5000) {
    lastDebug = millis();
    Serial.printf("pH %.3f  %.2f mV  range %.2f  %.2f C (%s)  DO %.2f mg/L %.1f%%  WiFi %s\n", ph, phMv, mvRange(), waterC, waterSource,
                  doFresh() ? doMgL : NAN, doFresh() ? doSatPct : NAN, WiFi.status() == WL_CONNECTED ? "up" : "down");
  }
}
