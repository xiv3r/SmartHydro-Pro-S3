#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <time.h>
#include <math.h>
#include <stdlib.h>
#include <esp_system.h>
#define HYDRO_ENABLE_MP3 1
#if HYDRO_ENABLE_MP3
  #include "AudioFileSourceLittleFS.h"
  #include "AudioGeneratorMP3.h"
  #include "AudioOutputI2S.h"
#endif
// ------------------------------ Build options ------------------------------
#define HYDRO_USE_PROBE_POWER_GATES 0
#define HYDRO_AP_STA_MODE 1
static const char *LOCAL_TZ = "UTC-8";
static const char *FW_VERSION = "SmartHydro Pro S3 Refactor 1.0.0";
// --------------------------------- Pin map ---------------------------------
static constexpr uint8_t PIN_I2C_SDA = 8;
static constexpr uint8_t PIN_I2C_SCL = 9;
static constexpr uint8_t PIN_RELAY_MIST   = 5;
static constexpr uint8_t PIN_RELAY_MIXER  = 6;
static constexpr uint8_t PIN_RELAY_NUTA   = 7;
static constexpr uint8_t PIN_RELAY_NUTB   = 15;
static constexpr uint8_t PIN_RELAY_PHUP   = 16;
static constexpr uint8_t PIN_RELAY_PHDOWN = 17;
static constexpr uint8_t PIN_RELAY_FAN    = 18;
static constexpr uint8_t PIN_RELAY_RESPUMP= 10;
static constexpr uint8_t PIN_RELAY_VALVE  = 11;
static constexpr uint8_t PIN_I2S_BCLK = 40;
static constexpr uint8_t PIN_I2S_LRC  = 41;
static constexpr uint8_t PIN_I2S_DIN  = 42;
static constexpr uint8_t PIN_TDS_POWER_GATE = 12;
static constexpr uint8_t PIN_PH_POWER_GATE  = 13;
static constexpr uint8_t ADS1_ADDR = 0x48;
static constexpr uint8_t ADS2_ADDR = 0x49;
static constexpr uint8_t RTC_ADDR  = 0x68;
static constexpr uint8_t LCD_ADDR_CANDIDATES[] = {0x27, 0x3F};
static constexpr uint8_t RELAY_ON_LEVEL  = LOW;
static constexpr uint8_t RELAY_OFF_LEVEL = HIGH;
static constexpr uint32_t SENSOR_MAX_AGE_MS = 7000;
static constexpr uint32_t STATUS_LOG_MS = 15000;
static constexpr uint32_t AUTO_TEST_BOOT_DELAY_MS = 30000;
static constexpr uint32_t MAX_VOICE_FILE_BYTES = 700UL * 1024UL;
static constexpr uint8_t MAX_BATCHES = 16;
static constexpr uint8_t MAX_VOICE_QUEUE = 4;
// ---------------------------- Data structures ------------------------------
enum RelayId : uint8_t {
  R_MIST = 0,
  R_MIXER,
  R_NUTA,
  R_NUTB,
  R_PHUP,
  R_PHDOWN,
  R_FAN,
  R_RESPUMP,
  R_VALVE,
  RELAY_COUNT
};
static const uint8_t RELAY_PINS[RELAY_COUNT] = {
  PIN_RELAY_MIST, PIN_RELAY_MIXER, PIN_RELAY_NUTA, PIN_RELAY_NUTB,
  PIN_RELAY_PHUP, PIN_RELAY_PHDOWN, PIN_RELAY_FAN, PIN_RELAY_RESPUMP,
  PIN_RELAY_VALVE
};
static const char *RELAY_NAMES[RELAY_COUNT] = {
  "mist", "mixer", "nuta", "nutb", "phup", "phdown", "fan", "respump", "valve"
};
struct Config {
  char wifiSsid[33];
  char wifiPass[65];
  char apSsid[33];
  char apPass[65];
  char adminUser[25];
  char adminPass[65];
  char deviceId[25];
  bool simMode;
  bool autoPH;
  bool autoEC;
  bool autoTest;
  bool voiceEnabled;
  bool resForceOff;
  float simPH;
  float simEC;
  float simTempC;
  float simHumidity;
  float phMin;
  float phMax;
  float ecMin;
  float ecMax;
  float ppmScale;
  float phBuffer[3];
  float phVoltage[3];
  bool phPointValid[3];
  float phOffset;
  float tdsCalibrationFactor;
  float tdsReferencePPM;
  bool tdsCalibrated;
  float waterTempC;
  float analogMaxV;
  float tempMinC;
  float tempMaxC;
  float humidityMinPct;
  float humidityMaxPct;
  float mqMinV;
  float mqMaxV;
  float fanOnC;
  float fanOffC;
  float mistOnPct;
  float mistOffPct;
  uint16_t sensorIntervalSec;
  uint16_t nutrientDoseSec;
  uint16_t phUpDoseSec;
  uint16_t phDownDoseSec;
  uint16_t mixSec;
  uint16_t settleSec;
  uint16_t manualLockoutMin;
  uint16_t mistSpraySec;
  uint16_t mistCooldownSec;
  uint16_t fanOverrideSec;
  uint16_t valveIntervalMin;
  uint16_t valveDelaySec;
  uint16_t valveSampleSec;
  uint16_t maxDoseCycles;
  uint16_t reservoirOnMin;
  uint16_t reservoirOffMin;
  uint16_t reservoirStartMin;
  uint16_t reservoirEndMin;
  uint16_t valveManualSec;
};
struct SensorState {
  bool ads1Ok;
  bool ads2Ok;
  bool lcdOk;
  bool rtcOk;
  bool fsOk;
  bool phValid;
  bool ecValid;
  bool tempValid;
  bool humidityValid;
  bool mqValid;
  bool phCalibrated;
  bool tdsCalibrated;
  bool simulated;
  float phVoltage;
  float tdsVoltage;
  float tempAdcVoltage;
  float humidityAdcVoltage;
  float mqAdcVoltage;
  float ph;
  float ec;
  float tdsPpm;
  float tempC;
  float humidityPct;
  float mqRawPct;
  uint32_t lastUpdateMs;
};
struct CropBatch {
  uint32_t id;
  char code[24];
  char crop[48];
  uint16_t quantity;
  time_t sownEpoch;
  bool transplantNotified;
  bool harvestNotified;
};
enum TaskKind : uint8_t {
  TASK_NONE = 0,
  TASK_AUTO_TEST,
  TASK_MANUAL_NUT_A,
  TASK_MANUAL_NUT_B,
  TASK_MANUAL_PH_UP,
  TASK_MANUAL_PH_DOWN,
  TASK_MANUAL_MIX
};
enum Stage : uint8_t {
  ST_IDLE = 0,
  ST_EC_PRE_DELAY,
  ST_EC_SAMPLE,
  ST_EC_DECIDE,
  ST_EC_DOSE_A,
  ST_EC_MIX_A,
  ST_EC_DOSE_B,
  ST_EC_MIX_B,
  ST_PH_GAP,
  ST_PH_PRE_DELAY,
  ST_PH_SAMPLE,
  ST_PH_DECIDE,
  ST_PH_DOSE_UP,
  ST_PH_DOSE_DOWN,
  ST_PH_MIX,
  ST_PH_RETEST_DELAY,
  ST_MANUAL_DOSE_FIRST,
  ST_MANUAL_MIX_FIRST,
  ST_MANUAL_DOSE_SECOND,
  ST_MANUAL_MIX_SECOND,
  ST_MANUAL_PH_DOSE,
  ST_MANUAL_PH_MIX,
  ST_MANUAL_MIX_ONLY
};
struct TimedOverride {
  bool active;
  bool desired;
  uint32_t untilMs;
};
struct SampleWindow {
  bool isPH;
  float sum;
  uint16_t count;
  uint32_t startedMs;
  uint32_t lastSampleMs;
};
// --------------------------------- Globals ---------------------------------
Config cfg;
SensorState sensors = {};
CropBatch batches[MAX_BATCHES];
uint8_t batchCount = 0;
Preferences preferences;
WebServer web(80);
bool relayState[RELAY_COUNT] = {false};
bool emergencyStopLatched = false;
bool emergencyStopPersisted = true;
bool lcdDetected = false;
uint8_t lcdAddress = 0;
bool rtcDetected = false;
TaskKind taskKind = TASK_NONE;
Stage stage = ST_IDLE;
uint32_t stageDeadlineMs = 0;
uint32_t nextTestMs = 0;
uint32_t autoDoseLockUntilMs = 0;
uint32_t reservoirCycleStartMs = 0;
uint32_t lastSensorReadMs = 0;
uint32_t lastLcdUpdateMs = 0;
uint32_t lastStatusLogMs = 0;
uint32_t lastCropCheckMs = 0;
uint32_t lastWifiRetryMs = 0;
uint32_t wifiRestartAtMs = 0;
uint32_t lastNtpSetupMs = 0;
uint32_t lastRtcSyncMs = 0;
uint32_t lastRtcSyncAttemptMs = 0;
uint32_t lastIrrigationEvalMs = 0;
uint8_t ecDoseCycles = 0;
uint8_t phDoseCycles = 0;
float sampledEC = NAN;
float sampledPH = NAN;
bool sampledECValid = false;
bool sampledPHValid = false;
SampleWindow sampleWindow = {};
bool fanAutoState = false;
bool mistAutoState = false;
bool mistBurstActive = false;
uint32_t mistBurstEndsMs = 0;
uint32_t mistCooldownEndsMs = 0;
TimedOverride fanOverride = {false, false, 0};
TimedOverride mistOverride = {false, false, 0};
bool valveManualActive = false;
uint32_t valveManualEndsMs = 0;
bool valveTestRoute = false;
String stateMessage = "Booting";
String lastAlert = "";
String lastAction = "";
String voiceQueue[MAX_VOICE_QUEUE];
uint8_t voiceQueueRead = 0;
uint8_t voiceQueueWrite = 0;
#if HYDRO_ENABLE_MP3
AudioOutputI2S *audioOutput = nullptr;
AudioGeneratorMP3 *audioGenerator = nullptr;
AudioFileSourceLittleFS *audioSource = nullptr;
String activeVoiceSlot;
#endif
File voiceUploadFile;
String voiceUploadTarget;
String voiceUploadTemp;
String voiceUploadSlot;
size_t voiceUploadBytes = 0;
bool voiceUploadStarted = false;
bool voiceUploadComplete = false;
bool voiceUploadFailed = false;
String voiceUploadError;
static void queueVoice(const String &slot);
static void stopAudioAndClearQueue();
// ----------------------------- Small utilities -----------------------------
static inline bool deadlineReached(uint32_t now, uint32_t deadline) {
  return (int32_t)(now - deadline) >= 0;
}
static inline bool elapsedAtLeast(uint32_t now, uint32_t then, uint32_t span) {
  return (uint32_t)(now - then) >= span;
}
static float clampFloat(float value, float lo, float hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}
static bool finiteInRange(float value, float lo, float hi) {
  return isfinite(value) && value >= lo && value <= hi;
}
static bool jsonIsNumber(JsonVariantConst value) {
  return value.is<float>() || value.is<int32_t>() || value.is<uint32_t>();
}
static void copyText(char *dst, size_t dstSize, const char *src) {
  if (!dst || dstSize == 0) return;
  if (!src) { dst[0] = '\0'; return; }
  strlcpy(dst, src, dstSize);
}
static bool sensorDataFresh() {
  uint32_t maxAgeMs = SENSOR_MAX_AGE_MS;
  uint32_t intervalAgeMs = ((uint32_t)cfg.sensorIntervalSec + 2UL) * 1000UL;
  if (intervalAgeMs > maxAgeMs) maxAgeMs = intervalAgeMs;
  return sensors.lastUpdateMs != 0 && (sensors.simulated == cfg.simMode) &&
         !elapsedAtLeast(millis(), sensors.lastUpdateMs, maxAgeMs);
}
static bool anyDoseRelayOn() {
  return relayState[R_NUTA] || relayState[R_NUTB] || relayState[R_PHUP] || relayState[R_PHDOWN];
}
static bool autoDoseLockActive() {
  return autoDoseLockUntilMs != 0 && !deadlineReached(millis(), autoDoseLockUntilMs);
}
static String formatClock(uint16_t minuteOfDay) {
  char out[8];
  snprintf(out, sizeof(out), "%02u:%02u", minuteOfDay / 60, minuteOfDay % 60);
  return String(out);
}
static bool parseClock(const char *text, uint16_t &minuteOfDay) {
  if (!text || strlen(text) != 5 || text[2] != ':') return false;
  if (!isdigit((unsigned char)text[0]) || !isdigit((unsigned char)text[1]) ||
      !isdigit((unsigned char)text[3]) || !isdigit((unsigned char)text[4])) return false;
  unsigned h = (unsigned)(text[0] - '0') * 10U + (unsigned)(text[1] - '0');
  unsigned m = (unsigned)(text[3] - '0') * 10U + (unsigned)(text[4] - '0');
  if (h > 23 || m > 59) return false;
  minuteOfDay = (uint16_t)(h * 60U + m);
  return true;
}
// -------------------------- Safe active-LOW relays --------------------------
static void configureAllRelaysOff() {
  for (uint8_t i = 0; i < RELAY_COUNT; ++i) {
    digitalWrite(RELAY_PINS[i], RELAY_OFF_LEVEL);
    pinMode(RELAY_PINS[i], OUTPUT);
    digitalWrite(RELAY_PINS[i], RELAY_OFF_LEVEL);
    relayState[i] = false;
  }
}
static void setRelay(RelayId id, bool requestedOn) {
  if (id >= RELAY_COUNT) return;
  const bool physicalOn = requestedOn && !cfg.simMode && !emergencyStopLatched;
  if (relayState[id] == physicalOn) return;
  digitalWrite(RELAY_PINS[id], physicalOn ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL);
  relayState[id] = physicalOn;
}
static void allRelaysOffDirect() {
  for (uint8_t i = 0; i < RELAY_COUNT; ++i) {
    digitalWrite(RELAY_PINS[i], RELAY_OFF_LEVEL);
    relayState[i] = false;
  }
  valveTestRoute = false;
}
static void setValveRouteTest(bool testRoute) {
  valveTestRoute = testRoute;
  setRelay(R_VALVE, testRoute);
}
static void setProbeGates(bool tdsOn, bool phOn) {
#if HYDRO_USE_PROBE_POWER_GATES
  const bool permitted = !cfg.simMode && !emergencyStopLatched;
  digitalWrite(PIN_TDS_POWER_GATE, permitted && tdsOn ? HIGH : LOW);
  digitalWrite(PIN_PH_POWER_GATE, permitted && phOn ? HIGH : LOW);
#else
  (void)tdsOn;
  (void)phOn;
#endif
}
static void latchEmergencyStop() {
  const bool wasLatched = emergencyStopLatched;
  emergencyStopLatched = true;
  taskKind = TASK_NONE;
  stage = ST_IDLE;
  valveManualActive = false;
  fanOverride.active = false;
  mistOverride.active = false;
  mistBurstActive = false;
  fanAutoState = false;
  mistAutoState = false;
  setProbeGates(false, false);
  allRelaysOffDirect();
  if (!wasLatched || !emergencyStopPersisted)
    emergencyStopPersisted = preferences.putBool("estop", true) == 1;
  stateMessage = "EMERGENCY STOP LATCHED";
  lastAlert = emergencyStopPersisted
      ? "Emergency stop: all relays OFF; latch saved across restart. Inspect equipment, then clear stop."
      : "Emergency stop: all relays OFF. WARNING: latch could not be saved; a reboot may clear it.";
  lastAction = "Emergency stop activated";
  Serial.println(lastAlert);
  stopAudioAndClearQueue();
}
static bool clearEmergencyStop(String &message) {
  if (!emergencyStopLatched) {
    message = "Emergency stop was not latched; all outputs remain under normal control.";
    return true;
  }
  if (preferences.putBool("estop", false) != 1) {
    emergencyStopPersisted = false;
    message = "Could not save the stop-clear request; emergency stop remains latched.";
    return false;
  }
  emergencyStopPersisted = true;
  emergencyStopLatched = false;
  allRelaysOffDirect();
  setProbeGates(!cfg.simMode, !cfg.simMode);
  taskKind = TASK_NONE;
  stage = ST_IDLE;
  nextTestMs = millis() + (uint32_t)cfg.valveIntervalMin * 60000UL;
  stateMessage = "STOP CLEARED — OUTPUTS SAFE";
  lastAction = "Emergency stop cleared; outputs remain off until scheduler/command";
  message = lastAction;
  return true;
}
// -------------------------- I2C bus / ADS1115 -------------------------------
static bool i2cProbe(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}
static void recoverI2CBusIfStuck() {
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, INPUT_PULLUP);
  delay(2);
  if (digitalRead(PIN_I2C_SDA) == LOW) {
    pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    for (uint8_t i = 0; i < 9 && digitalRead(PIN_I2C_SDA) == LOW; ++i) {
      digitalWrite(PIN_I2C_SCL, LOW);
      delayMicroseconds(5);
      digitalWrite(PIN_I2C_SCL, HIGH);
      delayMicroseconds(5);
    }
    pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SDA, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(5);
    digitalWrite(PIN_I2C_SDA, HIGH);
    delayMicroseconds(5);
    pinMode(PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(PIN_I2C_SCL, INPUT_PULLUP);
    Serial.println(F("[I2C] Bus recovery pulses executed."));
  }
}
static bool adsReadRaw(uint8_t address, uint8_t channel, int16_t &raw) {
  if (channel > 3) return false;
  uint16_t mux = (uint16_t)(0x04U + channel) << 12;
  uint16_t config = 0x8000U | mux | 0x0200U | 0x0100U | 0x0080U | 0x0003U;
  Wire.beginTransmission(address);
  Wire.write((uint8_t)0x01);
  Wire.write((uint8_t)(config >> 8));
  Wire.write((uint8_t)(config & 0xFF));
  if (Wire.endTransmission() != 0) return false;
  const uint32_t started = millis();
  bool ready = false;
  while (!elapsedAtLeast(millis(), started, 30)) {
    Wire.beginTransmission(address);
    Wire.write((uint8_t)0x01);
    if (Wire.endTransmission() != 0) return false;
    if (Wire.requestFrom(address, (uint8_t)2) != 2) return false;
    uint16_t reg = ((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read();
    if (reg & 0x8000U) { ready = true; break; }
    delay(1);
  }
  if (!ready) return false;
  Wire.beginTransmission(address);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(address, (uint8_t)2) != 2) return false;
  raw = (int16_t)(((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read());
  return true;
}
static bool adsReadVolts(uint8_t address, uint8_t channel, float &volts) {
  int16_t raw = 0;
  if (!adsReadRaw(address, channel, raw)) return false;
  volts = (float)raw * 0.000125f;
  if (!isfinite(volts) || volts < -0.01f || volts > 4.10f) return false;
  return true;
}
static bool adsAddressPresent(uint8_t address) {
  return i2cProbe(address);
}
// ------------------------------ LCD2004 driver ------------------------------
class LCD2004 {
public:
  bool begin(uint8_t address) {
    address_ = address;
    backlight_ = true;
    delay(40);
    write4(0x03, false); delay(5);
    write4(0x03, false); delayMicroseconds(150);
    write4(0x03, false); delayMicroseconds(150);
    write4(0x02, false); delayMicroseconds(150);
    command(0x28);
    command(0x0C);
    command(0x06);
    command(0x01); delay(2);
    return healthy_;
  }
  void setCursor(uint8_t col, uint8_t row) {
    static const uint8_t rowOffsets[4] = {0x00, 0x40, 0x14, 0x54};
    if (row > 3) row = 3;
    command((uint8_t)(0x80 | (rowOffsets[row] + (col > 19 ? 19 : col))));
  }
  void print(const char *text) {
    if (!text) return;
    while (*text) writeData((uint8_t)*text++);
  }
  void printRow(uint8_t row, const String &text) {
    setCursor(0, row);
    for (uint8_t i = 0; i < 20; ++i) {
      char c = i < text.length() ? text[i] : ' ';
      writeData((uint8_t)c);
    }
  }
  bool healthy() const { return healthy_; }
private:
  uint8_t address_ = 0x27;
  bool backlight_ = true;
  bool healthy_ = true;
  bool writeExpander(uint8_t value) {
    Wire.beginTransmission(address_);
    Wire.write(value | (backlight_ ? 0x08 : 0x00));
    if (Wire.endTransmission() != 0) healthy_ = false;
    return healthy_;
  }
  void write4(uint8_t nibble, bool rs) {
    uint8_t base = (uint8_t)((nibble & 0x0F) << 4);
    if (rs) base |= 0x01;
    writeExpander((uint8_t)(base | 0x04));
    delayMicroseconds(1);
    writeExpander((uint8_t)(base & (uint8_t)~0x04));
    delayMicroseconds(45);
  }
  void send(uint8_t value, bool rs) {
    write4((uint8_t)(value >> 4), rs);
    write4((uint8_t)(value & 0x0F), rs);
  }
  void command(uint8_t value) { send(value, false); }
  void writeData(uint8_t value) { send(value, true); }
};
LCD2004 lcd;
// ------------------------- DS3231 / Manila clock ----------------------------
static uint8_t bcdToDec(uint8_t value) {
  return (uint8_t)(((value >> 4) * 10) + (value & 0x0F));
}
static uint8_t decToBcd(uint8_t value) {
  return (uint8_t)(((value / 10) << 4) | (value % 10));
}
static bool validBcd(uint8_t value) {
  return (value & 0x0FU) <= 9 && ((value >> 4) & 0x0FU) <= 9;
}
static bool ds3231ReadLocal(struct tm &out) {
  if (!rtcDetected) return false;
  Wire.beginTransmission(RTC_ADDR);
  Wire.write((uint8_t)0x0F);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(RTC_ADDR, (uint8_t)1) != 1) return false;
  uint8_t status = (uint8_t)Wire.read();
  if (status & 0x80U) return false;
  Wire.beginTransmission(RTC_ADDR);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(RTC_ADDR, (uint8_t)7) != 7) return false;
  uint8_t secRaw = (uint8_t)Wire.read() & 0x7F;
  uint8_t minRaw = (uint8_t)Wire.read() & 0x7F;
  uint8_t hrRaw = (uint8_t)Wire.read();
  uint8_t dayOfWeek = (uint8_t)Wire.read() & 0x07;
  uint8_t dayRaw = (uint8_t)Wire.read() & 0x3F;
  uint8_t monthRaw = (uint8_t)Wire.read();
  uint8_t monthBcd = monthRaw & 0x1F;
  uint8_t yearRaw = (uint8_t)Wire.read();
  if (!validBcd(secRaw) || !validBcd(minRaw) || !validBcd(dayRaw) ||
      !validBcd(monthBcd) || !validBcd(yearRaw) || dayOfWeek < 1 || dayOfWeek > 7) return false;
  uint8_t sec = bcdToDec(secRaw);
  uint8_t min = bcdToDec(minRaw);
  uint8_t hour;
  if (hrRaw & 0x40) {
    uint8_t h12Raw = hrRaw & 0x1F;
    if (!validBcd(h12Raw)) return false;
    uint8_t h12 = bcdToDec(h12Raw);
    if (h12 < 1 || h12 > 12) return false;
    bool pm = (hrRaw & 0x20) != 0;
    if (h12 == 12) h12 = 0;
    hour = (uint8_t)(h12 + (pm ? 12 : 0));
  } else {
    uint8_t hourRaw = hrRaw & 0x3F;
    if (!validBcd(hourRaw)) return false;
    hour = bcdToDec(hourRaw);
  }
  uint8_t day = bcdToDec(dayRaw);
  uint8_t month = bcdToDec(monthBcd);
  uint8_t year = bcdToDec(yearRaw);
  if (sec > 59 || min > 59 || hour > 23 || day < 1 || day > 31 || month < 1 || month > 12) return false;
  int fullYear = 2000 + year + ((monthRaw & 0x80) ? 100 : 0);
  if (fullYear < 2024 || fullYear > 2199) return false;
  static const uint8_t daysPerMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  uint8_t maxDay = daysPerMonth[month - 1];
  bool leapYear = (fullYear % 4 == 0 && fullYear % 100 != 0) || (fullYear % 400 == 0);
  if (month == 2 && leapYear) ++maxDay;
  if (day > maxDay) return false;
  memset(&out, 0, sizeof(out));
  out.tm_sec = sec;
  out.tm_min = min;
  out.tm_hour = hour;
  out.tm_mday = day;
  out.tm_mon = month - 1;
  out.tm_year = fullYear - 1900;
  out.tm_isdst = 0;
  return true;
}
static bool ds3231WriteLocal(const struct tm &local) {
  if (!rtcDetected) return false;
  int fullYear = local.tm_year + 1900;
  if (fullYear < 2000 || fullYear > 2199) return false;
  Wire.beginTransmission(RTC_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.write(decToBcd((uint8_t)local.tm_sec));
  Wire.write(decToBcd((uint8_t)local.tm_min));
  Wire.write(decToBcd((uint8_t)local.tm_hour));
  Wire.write(decToBcd((uint8_t)(local.tm_wday + 1)));
  Wire.write(decToBcd((uint8_t)local.tm_mday));
  uint8_t monthRegister = decToBcd((uint8_t)(local.tm_mon + 1));
  if (fullYear >= 2100) monthRegister |= 0x80U;
  Wire.write(monthRegister);
  Wire.write(decToBcd((uint8_t)(fullYear % 100)));
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(RTC_ADDR);
  Wire.write((uint8_t)0x0F);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(RTC_ADDR, (uint8_t)1) != 1) return false;
  uint8_t status = (uint8_t)Wire.read() & 0x7FU;
  Wire.beginTransmission(RTC_ADDR);
  Wire.write((uint8_t)0x0F);
  Wire.write(status);
  return Wire.endTransmission() == 0;
}
static bool readWallClock(struct tm &local, time_t *epochOut = nullptr) {
  const time_t ntpEpoch = time(nullptr);
  if (rtcDetected && ds3231ReadLocal(local)) {
    local.tm_isdst = 0;
    time_t rtcEpoch = mktime(&local);
    if (rtcEpoch > 1700000000) {
      if (ntpEpoch > 1700000000 && llabs((long long)ntpEpoch - (long long)rtcEpoch) > 300) {
        localtime_r(&ntpEpoch, &local);
        if (epochOut) *epochOut = ntpEpoch;
      } else if (epochOut) {
        *epochOut = rtcEpoch;
      }
      return true;
    }
  }
  if (ntpEpoch < 1700000000) return false;
  if (!localtime_r(&ntpEpoch, &local)) return false;
  if (epochOut) *epochOut = ntpEpoch;
  return true;
}
static String wallClockText() {
  struct tm local;
  if (!readWallClock(local)) return "Time not set";
  char buf[24];
  strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M", &local);
  return String(buf);
}
// -------------------------- Preferences / config ----------------------------
static void makeFirstBootSecrets() {
  uint64_t mac = ESP.getEfuseMac();
  uint32_t salt1 = esp_random();
  uint32_t salt2 = esp_random();
  snprintf(cfg.deviceId, sizeof(cfg.deviceId), "HS_%06lX", (unsigned long)(mac & 0xFFFFFFULL));
  snprintf(cfg.apSsid, sizeof(cfg.apSsid), "SmartHydro-%04lX", (unsigned long)(mac & 0xFFFFULL));
  snprintf(cfg.apPass, sizeof(cfg.apPass), "SH-%06lX-%08lX-%08lX",
           (unsigned long)(mac & 0xFFFFFFULL), (unsigned long)salt1, (unsigned long)salt2);
  copyText(cfg.adminUser, sizeof(cfg.adminUser), "admin");
  snprintf(cfg.adminPass, sizeof(cfg.adminPass), "Hydro-%06lX-%08lX-%08lX",
           (unsigned long)((mac >> 8) & 0xFFFFFFULL), (unsigned long)salt1, (unsigned long)salt2);
}
static void loadDefaultConfig() {
  memset(&cfg, 0, sizeof(cfg));
  makeFirstBootSecrets();
  cfg.simMode = true;
  cfg.autoPH = false;
  cfg.autoEC = false;
  cfg.autoTest = true;
  cfg.voiceEnabled = true;
  cfg.resForceOff = false;
  cfg.simPH = 6.05f;
  cfg.simEC = 1.20f;
  cfg.simTempC = 28.0f;
  cfg.simHumidity = 66.0f;
  cfg.phMin = 5.9f;
  cfg.phMax = 6.2f;
  cfg.ecMin = 1.1f;
  cfg.ecMax = 1.3f;
  cfg.ppmScale = 700.0f;
  cfg.phBuffer[0] = 6.86f;
  cfg.phBuffer[1] = 4.01f;
  cfg.phBuffer[2] = 9.18f;
  cfg.phVoltage[0] = cfg.phVoltage[1] = cfg.phVoltage[2] = 0.0f;
  cfg.phPointValid[0] = cfg.phPointValid[1] = cfg.phPointValid[2] = false;
  cfg.phOffset = 0.0f;
  cfg.tdsCalibrationFactor = 1.0f;
  cfg.tdsReferencePPM = 0.0f;
  cfg.tdsCalibrated = false;
  cfg.waterTempC = 25.0f;
  cfg.analogMaxV = 2.50f;
  cfg.tempMinC = -40.0f;
  cfg.tempMaxC = 80.0f;
  cfg.humidityMinPct = 0.0f;
  cfg.humidityMaxPct = 100.0f;
  cfg.mqMinV = 0.0f;
  cfg.mqMaxV = 2.50f;
  cfg.fanOnC = 29.0f;
  cfg.fanOffC = 27.0f;
  cfg.mistOnPct = 35.0f;
  cfg.mistOffPct = 55.0f;
  cfg.sensorIntervalSec = 2;
  cfg.nutrientDoseSec = 3;
  cfg.phUpDoseSec = 2;
  cfg.phDownDoseSec = 2;
  cfg.mixSec = 240;
  cfg.settleSec = 20;
  cfg.manualLockoutMin = 10;
  cfg.mistSpraySec = 5;
  cfg.mistCooldownSec = 60;
  cfg.fanOverrideSec = 300;
  cfg.valveIntervalMin = 60;
  cfg.valveDelaySec = 8;
  cfg.valveSampleSec = 30;
  cfg.maxDoseCycles = 5;
  cfg.reservoirOnMin = 30;
  cfg.reservoirOffMin = 10;
  cfg.reservoirStartMin = 9 * 60 + 30;
  cfg.reservoirEndMin = 15 * 60 + 30;
  cfg.valveManualSec = 60;
}
static bool loadConfigFromJson(const String &serialized) {
  loadDefaultConfig();
  if (serialized.length() == 0) return false;
  DynamicJsonDocument doc(3072);
  if (deserializeJson(doc, serialized) || !doc.is<JsonObject>()) return false;
  const char *stringKeys[] = {"wifiSsid", "wifiPass", "apSsid", "apPass", "adminUser", "adminPass", "deviceId"};
  for (const char *key : stringKeys) {
    if ((doc.containsKey(key) && !doc[key].is<const char *>()) ||
        ((!strcmp(key, "apSsid") || !strcmp(key, "apPass") || !strcmp(key, "adminUser") ||
          !strcmp(key, "adminPass") || !strcmp(key, "deviceId")) && !doc.containsKey(key))) return false;
  }
  auto putString = [&](const char *key, char *dst, size_t n) {
    if (doc.containsKey(key) && doc[key].is<const char *>()) copyText(dst, n, doc[key].as<const char *>());
  };
  putString("wifiSsid", cfg.wifiSsid, sizeof(cfg.wifiSsid));
  putString("wifiPass", cfg.wifiPass, sizeof(cfg.wifiPass));
  putString("apSsid", cfg.apSsid, sizeof(cfg.apSsid));
  putString("apPass", cfg.apPass, sizeof(cfg.apPass));
  putString("adminUser", cfg.adminUser, sizeof(cfg.adminUser));
  putString("adminPass", cfg.adminPass, sizeof(cfg.adminPass));
  putString("deviceId", cfg.deviceId, sizeof(cfg.deviceId));
#define LOAD_BOOL(KEY, FIELD) do { if (doc.containsKey(KEY)) { JsonVariantConst v = doc[KEY]; if (!v.is<bool>()) return false; cfg.FIELD = v.as<bool>(); } } while (0)
#define LOAD_FLOAT(KEY, FIELD) do { if (doc.containsKey(KEY)) { JsonVariantConst v = doc[KEY]; if (!jsonIsNumber(v) || !isfinite(v.as<float>())) return false; cfg.FIELD = v.as<float>(); } } while (0)
#define LOAD_UINT(KEY, FIELD) do { if (doc.containsKey(KEY)) { JsonVariantConst v = doc[KEY]; if (!v.is<uint32_t>() || v.as<uint32_t>() > 65535UL) return false; cfg.FIELD = (uint16_t)v.as<uint32_t>(); } } while (0)
  LOAD_BOOL("simMode", simMode);
  LOAD_BOOL("autoPH", autoPH);
  LOAD_BOOL("autoEC", autoEC);
  LOAD_BOOL("autoTest", autoTest);
  LOAD_BOOL("voiceEnabled", voiceEnabled);
  LOAD_BOOL("resForceOff", resForceOff);
  LOAD_FLOAT("simPH", simPH);
  LOAD_FLOAT("simEC", simEC);
  LOAD_FLOAT("simTempC", simTempC);
  LOAD_FLOAT("simHumidity", simHumidity);
  LOAD_FLOAT("phMin", phMin);
  LOAD_FLOAT("phMax", phMax);
  LOAD_FLOAT("ecMin", ecMin);
  LOAD_FLOAT("ecMax", ecMax);
  LOAD_FLOAT("ppmScale", ppmScale);
  LOAD_FLOAT("phOffset", phOffset);
  LOAD_FLOAT("tdsCalibrationFactor", tdsCalibrationFactor);
  LOAD_FLOAT("tdsReferencePPM", tdsReferencePPM);
  LOAD_BOOL("tdsCalibrated", tdsCalibrated);
  LOAD_FLOAT("waterTempC", waterTempC);
  LOAD_FLOAT("analogMaxV", analogMaxV);
  LOAD_FLOAT("tempMinC", tempMinC);
  LOAD_FLOAT("tempMaxC", tempMaxC);
  LOAD_FLOAT("humidityMinPct", humidityMinPct);
  LOAD_FLOAT("humidityMaxPct", humidityMaxPct);
  LOAD_FLOAT("mqMinV", mqMinV);
  LOAD_FLOAT("mqMaxV", mqMaxV);
  LOAD_FLOAT("fanOnC", fanOnC);
  LOAD_FLOAT("fanOffC", fanOffC);
  LOAD_FLOAT("mistOnPct", mistOnPct);
  LOAD_FLOAT("mistOffPct", mistOffPct);
  LOAD_UINT("sensorIntervalSec", sensorIntervalSec);
  LOAD_UINT("nutrientDoseSec", nutrientDoseSec);
  LOAD_UINT("phUpDoseSec", phUpDoseSec);
  LOAD_UINT("phDownDoseSec", phDownDoseSec);
  LOAD_UINT("mixSec", mixSec);
  LOAD_UINT("settleSec", settleSec);
  LOAD_UINT("manualLockoutMin", manualLockoutMin);
  LOAD_UINT("mistSpraySec", mistSpraySec);
  LOAD_UINT("mistCooldownSec", mistCooldownSec);
  LOAD_UINT("fanOverrideSec", fanOverrideSec);
  LOAD_UINT("valveIntervalMin", valveIntervalMin);
  LOAD_UINT("valveDelaySec", valveDelaySec);
  LOAD_UINT("valveSampleSec", valveSampleSec);
  LOAD_UINT("maxDoseCycles", maxDoseCycles);
  LOAD_UINT("reservoirOnMin", reservoirOnMin);
  LOAD_UINT("reservoirOffMin", reservoirOffMin);
  LOAD_UINT("reservoirStartMin", reservoirStartMin);
  LOAD_UINT("reservoirEndMin", reservoirEndMin);
  LOAD_UINT("valveManualSec", valveManualSec);
#undef LOAD_BOOL
#undef LOAD_FLOAT
#undef LOAD_UINT
  for (uint8_t i = 0; i < 3; ++i) {
    char key[20];
    snprintf(key, sizeof(key), "phBuffer%u", i);
    if (doc.containsKey(key)) { JsonVariantConst v = doc[key]; if (!jsonIsNumber(v) || !isfinite(v.as<float>())) return false; cfg.phBuffer[i] = v.as<float>(); }
    snprintf(key, sizeof(key), "phVoltage%u", i);
    if (doc.containsKey(key)) { JsonVariantConst v = doc[key]; if (!jsonIsNumber(v) || !isfinite(v.as<float>())) return false; cfg.phVoltage[i] = v.as<float>(); }
    snprintf(key, sizeof(key), "phValid%u", i);
    if (doc.containsKey(key)) { JsonVariantConst v = doc[key]; if (!v.is<bool>()) return false; cfg.phPointValid[i] = v.as<bool>(); }
  }
  return true;
}
static void saveConfig() {
  DynamicJsonDocument doc(3072);
  doc["wifiSsid"] = cfg.wifiSsid;
  doc["wifiPass"] = cfg.wifiPass;
  doc["apSsid"] = cfg.apSsid;
  doc["apPass"] = cfg.apPass;
  doc["adminUser"] = cfg.adminUser;
  doc["adminPass"] = cfg.adminPass;
  doc["deviceId"] = cfg.deviceId;
#define SAVE_FIELD(FIELD) doc[#FIELD] = cfg.FIELD
  SAVE_FIELD(simMode); SAVE_FIELD(autoPH); SAVE_FIELD(autoEC); SAVE_FIELD(autoTest);
  SAVE_FIELD(voiceEnabled); SAVE_FIELD(resForceOff);
  SAVE_FIELD(simPH); SAVE_FIELD(simEC); SAVE_FIELD(simTempC); SAVE_FIELD(simHumidity);
  SAVE_FIELD(phMin); SAVE_FIELD(phMax); SAVE_FIELD(ecMin); SAVE_FIELD(ecMax); SAVE_FIELD(ppmScale);
  SAVE_FIELD(phOffset); SAVE_FIELD(tdsCalibrationFactor); SAVE_FIELD(tdsReferencePPM); SAVE_FIELD(tdsCalibrated);
  SAVE_FIELD(waterTempC); SAVE_FIELD(analogMaxV); SAVE_FIELD(tempMinC); SAVE_FIELD(tempMaxC);
  SAVE_FIELD(humidityMinPct); SAVE_FIELD(humidityMaxPct); SAVE_FIELD(mqMinV); SAVE_FIELD(mqMaxV);
  SAVE_FIELD(fanOnC); SAVE_FIELD(fanOffC); SAVE_FIELD(mistOnPct); SAVE_FIELD(mistOffPct);
  SAVE_FIELD(sensorIntervalSec); SAVE_FIELD(nutrientDoseSec); SAVE_FIELD(phUpDoseSec); SAVE_FIELD(phDownDoseSec);
  SAVE_FIELD(mixSec); SAVE_FIELD(settleSec); SAVE_FIELD(manualLockoutMin); SAVE_FIELD(mistSpraySec);
  SAVE_FIELD(mistCooldownSec); SAVE_FIELD(fanOverrideSec); SAVE_FIELD(valveIntervalMin); SAVE_FIELD(valveDelaySec);
  SAVE_FIELD(valveSampleSec); SAVE_FIELD(maxDoseCycles); SAVE_FIELD(reservoirOnMin); SAVE_FIELD(reservoirOffMin);
  SAVE_FIELD(reservoirStartMin); SAVE_FIELD(reservoirEndMin); SAVE_FIELD(valveManualSec);
#undef SAVE_FIELD
  for (uint8_t i = 0; i < 3; ++i) {
    char key[20];
    snprintf(key, sizeof(key), "phBuffer%u", i); doc[key] = cfg.phBuffer[i];
    snprintf(key, sizeof(key), "phVoltage%u", i); doc[key] = cfg.phVoltage[i];
    snprintf(key, sizeof(key), "phValid%u", i); doc[key] = cfg.phPointValid[i];
  }
  String serialized;
  serializeJson(doc, serialized);
  preferences.putString("config", serialized);
}
static bool phCalibrationReady() {
  uint8_t valid = (cfg.phPointValid[0] ? 1 : 0) + (cfg.phPointValid[1] ? 1 : 0) + (cfg.phPointValid[2] ? 1 : 0);
  return valid >= 2;
}
static bool configValid(const Config &c, String &why) {
  if (!finiteInRange(c.simPH, 0.0f, 14.0f) || !finiteInRange(c.simEC, 0.0f, 2.5f) ||
      !finiteInRange(c.simTempC, -40.0f, 80.0f) || !finiteInRange(c.simHumidity, 0.0f, 100.0f)) {
    why = "Simulation values are out of range."; return false;
  }
  if (!finiteInRange(c.phMin, 0.5f, 13.5f) || !finiteInRange(c.phMax, 0.5f, 13.5f) || c.phMin >= c.phMax || c.phMax - c.phMin < 0.1f) {
    why = "pH targets must be finite, 0.5–13.5, and min < max."; return false;
  }
  if (!finiteInRange(c.ecMin, 0.0f, 2.5f) || !finiteInRange(c.ecMax, 0.0f, 2.5f) || c.ecMin >= c.ecMax) {
    why = "EC targets must be finite, 0–2.5 mS/cm, and min < max."; return false;
  }
  if (!finiteInRange(c.ppmScale, 300.0f, 1000.0f)) { why = "PPM scale must be 300–1000."; return false; }
  if (!finiteInRange(c.phOffset, -5.0f, 5.0f)) { why = "pH offset is outside the safe calibration range."; return false; }
  if (!finiteInRange(c.tdsCalibrationFactor, 0.10f, 10.0f) ||
      !finiteInRange(c.tdsReferencePPM, 0.0f, 1000.0f) ||
      (c.tdsCalibrated && c.tdsReferencePPM < 20.0f)) {
    why = "SEN0244 calibration factors are invalid."; return false;
  }
  for (uint8_t i = 0; i < 3; ++i) {
    if (c.phPointValid[i] && (!finiteInRange(c.phBuffer[i], 1.0f, 13.0f) || !finiteInRange(c.phVoltage[i], 0.05f, 3.20f))) {
      why = "Stored pH buffer calibration point is invalid."; return false;
    }
  }
  if (strlen(c.adminUser) == 0 || strlen(c.adminPass) < 12 || strlen(c.apSsid) == 0 || strlen(c.apPass) < 12) {
    why = "Admin/AP credentials are missing or too short."; return false;
  }
  if (!finiteInRange(c.fanOnC, -10.0f, 70.0f) || !finiteInRange(c.fanOffC, -10.0f, 70.0f) || c.fanOffC >= c.fanOnC) {
    why = "Fan OFF temperature must be lower than Fan ON temperature."; return false;
  }
  if (!finiteInRange(c.mistOnPct, 2.0f, 95.0f) || !finiteInRange(c.mistOffPct, 2.0f, 100.0f) || c.mistOnPct >= c.mistOffPct) {
    why = "Mist OFF humidity must be higher than Mist ON humidity."; return false;
  }
  if (!finiteInRange(c.waterTempC, 0.0f, 55.0f)) { why = "Water temperature must be 0–55 C for SEN0244 compensation."; return false; }
  if (!finiteInRange(c.analogMaxV, 0.5f, 3.0f)) { why = "ADS2 divider-side max voltage must be 0.5–3.0V (default 2.50V)."; return false; }
  if (!finiteInRange(c.tempMinC, -50.0f, 100.0f) || !finiteInRange(c.tempMaxC, -50.0f, 100.0f) || c.tempMinC >= c.tempMaxC) {
    why = "Temperature transmitter scale is invalid."; return false;
  }
  if (!finiteInRange(c.humidityMinPct, 0.0f, 100.0f) || !finiteInRange(c.humidityMaxPct, 0.0f, 100.0f) || c.humidityMinPct >= c.humidityMaxPct) {
    why = "Humidity transmitter scale is invalid."; return false;
  }
  if (!finiteInRange(c.mqMinV, 0.0f, 3.0f) || !finiteInRange(c.mqMaxV, 0.5f, 3.0f) || c.mqMinV >= c.mqMaxV) {
    why = "MQ-135 relative-voltage scale is invalid."; return false;
  }
  if (c.sensorIntervalSec < 1 || c.sensorIntervalSec > 30) { why = "Sensor interval must be 1–30 seconds."; return false; }
  if (c.nutrientDoseSec > 10 || c.phUpDoseSec > 10 || c.phDownDoseSec > 10) { why = "Dose bursts are limited to 10 seconds; use short calibrated pulses."; return false; }
  if (c.mixSec < 1 || c.mixSec > 900 || c.settleSec > 600) { why = "Mix/settle settings exceed safe limits."; return false; }
  if (c.manualLockoutMin > 180) { why = "Manual lockout must be 0–180 minutes."; return false; }
  if (c.mistSpraySec < 1 || c.mistSpraySec > 60 || c.mistCooldownSec < 5 || c.mistCooldownSec > 3600) { why = "Mist burst/cooldown out of range."; return false; }
  if (c.fanOverrideSec < 1 || c.fanOverrideSec > 3600) { why = "Manual fan/mist override must be 1–3600 seconds."; return false; }
  if (c.valveIntervalMin < 5 || c.valveIntervalMin > 1440 || c.valveDelaySec > 120 || c.valveSampleSec < 5 || c.valveSampleSec > 120) {
    why = "Valve interval/delay/sample setting out of range."; return false;
  }
  if (c.maxDoseCycles < 1 || c.maxDoseCycles > 10) { why = "Max dose cycles must be 1–10."; return false; }
  if (c.reservoirOnMin < 1 || c.reservoirOnMin > 240 || c.reservoirOffMin < 1 || c.reservoirOffMin > 240) {
    why = "Reservoir cycle on/off values must be 1–240 minutes."; return false;
  }
  if (c.reservoirStartMin > 1439 || c.reservoirEndMin > 1439) { why = "Reservoir time window must be 00:00–23:59."; return false; }
  if (c.valveManualSec < 1 || c.valveManualSec > 120) { why = "Manual valve override is limited to 1–120 seconds."; return false; }
  why = "OK";
  return true;
}
// ---------------------------- Crop calendar ---------------------------------
static void saveBatches() {
  StaticJsonDocument<4096> doc;
  JsonArray arr = doc.to<JsonArray>();
  for (uint8_t i = 0; i < batchCount; ++i) {
    JsonObject o = arr.createNestedObject();
    o["id"] = batches[i].id;
    o["code"] = batches[i].code;
    o["crop"] = batches[i].crop;
    o["qty"] = batches[i].quantity;
    o["sown"] = (long long)batches[i].sownEpoch;
    o["transplantNotified"] = batches[i].transplantNotified;
    o["harvestNotified"] = batches[i].harvestNotified;
  }
  String out;
  serializeJson(doc, out);
  preferences.putString("batches", out);
}
static void loadBatches() {
  batchCount = 0;
  String serialized = preferences.getString("batches", "");
  if (!serialized.length()) return;
  DynamicJsonDocument doc(4096);
  if (deserializeJson(doc, serialized) || !doc.is<JsonArray>()) return;
  JsonArray arr = doc.as<JsonArray>();
  for (JsonObjectConst o : arr) {
    if (batchCount >= MAX_BATCHES) break;
    CropBatch &b = batches[batchCount++];
    memset(&b, 0, sizeof(b));
    b.id = o["id"] | 0UL;
    copyText(b.code, sizeof(b.code), o["code"] | "");
    copyText(b.crop, sizeof(b.crop), o["crop"] | "");
    b.quantity = o["qty"] | 0;
    b.sownEpoch = (time_t)(o["sown"] | 0LL);
    b.transplantNotified = o["transplantNotified"] | false;
    b.harvestNotified = o["harvestNotified"] | false;
  }
}
static int32_t batchAgeDays(const CropBatch &batch, time_t now) {
  if (now <= batch.sownEpoch) return 0;
  return (int32_t)((now - batch.sownEpoch) / 86400);
}
static const char *batchStageText(int32_t age) {
  if (age < 14) return "SEEDLING";
  if (age < 30) return "GROW / TRANSPLANT";
  if (age <= 35) return "HARVEST WINDOW";
  return "PAST DAY 35";
}
static void checkCropMilestones() {
  if (elapsedAtLeast(millis(), lastCropCheckMs, 60000)) {
    lastCropCheckMs = millis();
  } else return;
  struct tm local;
  time_t now;
  if (!readWallClock(local, &now)) return;
  bool changed = false;
  for (uint8_t i = 0; i < batchCount; ++i) {
    int32_t age = batchAgeDays(batches[i], now);
    if (age >= 14 && !batches[i].transplantNotified) {
      batches[i].transplantNotified = true;
      changed = true;
      String msg = String("Batch ") + batches[i].code + " reached Day 14: transplant milestone.";
      lastAlert = msg;
      lastAction = msg;
      Serial.println(msg);
      queueVoice("transplant");
    }
    if (age >= 30 && !batches[i].harvestNotified) {
      batches[i].harvestNotified = true;
      changed = true;
      String msg = String("Batch ") + batches[i].code + " entered the Day 30–35 harvest window.";
      lastAlert = msg;
      lastAction = msg;
      Serial.println(msg);
      queueVoice("harvest");
    }
  }
  if (changed) saveBatches();
}
// ----------------------- Sensor calibration / reads -------------------------
static float dfrobotTdsPpmFromVolts(float sensorVolts, float waterTempC) {
  float compensation = 1.0f + 0.02f * (waterTempC - 25.0f);
  if (compensation < 0.1f) return NAN;
  float v = sensorVolts / compensation;
  return (133.42f * v * v * v - 255.86f * v * v + 857.39f * v) * 0.5f;
}
static uint8_t countPhCalPoints() {
  return (uint8_t)((cfg.phPointValid[0] ? 1 : 0) + (cfg.phPointValid[1] ? 1 : 0) + (cfg.phPointValid[2] ? 1 : 0));
}
static bool calculatePhFromVoltage(float voltage, float &phOut) {
  float sumV = 0, sumPH = 0;
  uint8_t n = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    if (!cfg.phPointValid[i]) continue;
    sumV += cfg.phVoltage[i];
    sumPH += cfg.phBuffer[i];
    ++n;
  }
  if (n < 2) return false;
  const float meanV = sumV / n;
  const float meanPH = sumPH / n;
  float covariance = 0, variance = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    if (!cfg.phPointValid[i]) continue;
    float dv = cfg.phVoltage[i] - meanV;
    covariance += dv * (cfg.phBuffer[i] - meanPH);
    variance += dv * dv;
  }
  if (variance < 0.0001f) return false;
  float slope = covariance / variance;
  if (!isfinite(slope) || fabsf(slope) < 0.05f || fabsf(slope) > 20.0f) return false;
  phOut = meanPH + slope * (voltage - meanV) + cfg.phOffset;
  return finiteInRange(phOut, 0.0f, 14.0f);
}
static bool calculateTdsAndEC(float voltage, float &ppmOut, float &ecOut) {
  if (!finiteInRange(voltage, 0.0f, 2.40f)) return false;
  float rawPpm = dfrobotTdsPpmFromVolts(voltage, cfg.waterTempC);
  if (!finiteInRange(rawPpm, 20.0f, 1300.0f)) return false;
  rawPpm = clampFloat(rawPpm, 20.0f, 1300.0f);
  ppmOut = rawPpm * cfg.tdsCalibrationFactor;
  if (!finiteInRange(ppmOut, 20.0f, 1300.0f) || cfg.ppmScale <= 0) return false;
  ecOut = ppmOut / cfg.ppmScale;
  return finiteInRange(ecOut, 0.0f, 2.5f);
}
static float ema(float oldValue, float newValue, float alpha) {
  if (!isfinite(oldValue)) return newValue;
  return oldValue + alpha * (newValue - oldValue);
}
static void readSensorsNow() {
  const uint32_t now = millis();
  const bool wasSimulated = sensors.simulated;
  bool hadPh = sensors.phValid;
  bool hadEc = sensors.ecValid;
  bool hadTemp = sensors.tempValid;
  bool hadHumidity = sensors.humidityValid;
  if (wasSimulated != cfg.simMode) {
    hadPh = hadEc = hadTemp = hadHumidity = false;
    sensors.ph = sensors.ec = sensors.tdsPpm = NAN;
    sensors.tempC = sensors.humidityPct = sensors.mqRawPct = NAN;
  }
  sensors.ads1Ok = adsAddressPresent(ADS1_ADDR);
  sensors.ads2Ok = adsAddressPresent(ADS2_ADDR);
  sensors.phCalibrated = phCalibrationReady();
  sensors.tdsCalibrated = cfg.tdsCalibrated;
  sensors.simulated = cfg.simMode;
  sensors.phValid = sensors.ecValid = sensors.tempValid = sensors.humidityValid = sensors.mqValid = false;
  if (cfg.simMode) {
    sensors.ph = cfg.simPH;
    sensors.ec = cfg.simEC;
    sensors.tdsPpm = cfg.simEC * cfg.ppmScale;
    sensors.tempC = cfg.simTempC;
    sensors.humidityPct = cfg.simHumidity;
    sensors.mqRawPct = 0.0f;
    sensors.phValid = sensors.ecValid = sensors.tempValid = sensors.humidityValid = sensors.mqValid = true;
    sensors.phVoltage = NAN;
    sensors.tdsVoltage = NAN;
    sensors.tempAdcVoltage = NAN;
    sensors.humidityAdcVoltage = NAN;
    sensors.mqAdcVoltage = NAN;
    sensors.lastUpdateMs = now;
    return;
  }
  float v = 0;
  if (sensors.ads1Ok && adsReadVolts(ADS1_ADDR, 0, v)) {
    sensors.phVoltage = v;
    float phValue = NAN;
    if (v >= 0.05f && v <= 3.20f && calculatePhFromVoltage(v, phValue)) {
      sensors.ph = hadPh && isfinite(sensors.ph) ? ema(sensors.ph, phValue, 0.35f) : phValue;
      sensors.phValid = true;
    }
  }
  if (sensors.ads1Ok && adsReadVolts(ADS1_ADDR, 1, v)) {
    sensors.tdsVoltage = v;
    float ppmValue = NAN, ecValue = NAN;
    if (calculateTdsAndEC(v, ppmValue, ecValue)) {
      sensors.tdsPpm = hadEc && isfinite(sensors.tdsPpm) ? ema(sensors.tdsPpm, ppmValue, 0.35f) : ppmValue;
      sensors.ec = hadEc && isfinite(sensors.ec) ? ema(sensors.ec, ecValue, 0.35f) : ecValue;
      sensors.ecValid = true;
    }
  }
  if (sensors.ads2Ok && adsReadVolts(ADS2_ADDR, 0, v)) {
    sensors.tempAdcVoltage = v;
    if (v >= 0.0f && v <= cfg.analogMaxV + 0.10f) {
      float normalized = clampFloat(v / cfg.analogMaxV, 0.0f, 1.0f);
      float value = cfg.tempMinC + normalized * (cfg.tempMaxC - cfg.tempMinC);
      if (finiteInRange(value, -50.0f, 100.0f)) {
        sensors.tempC = hadTemp && isfinite(sensors.tempC) ? ema(sensors.tempC, value, 0.30f) : value;
        sensors.tempValid = true;
      }
    }
  }
  if (sensors.ads2Ok && adsReadVolts(ADS2_ADDR, 1, v)) {
    sensors.humidityAdcVoltage = v;
    if (v >= 0.0f && v <= cfg.analogMaxV + 0.10f) {
      float normalized = clampFloat(v / cfg.analogMaxV, 0.0f, 1.0f);
      float value = cfg.humidityMinPct + normalized * (cfg.humidityMaxPct - cfg.humidityMinPct);
      if (finiteInRange(value, 0.0f, 100.0f)) {
        sensors.humidityPct = hadHumidity && isfinite(sensors.humidityPct) ? ema(sensors.humidityPct, value, 0.30f) : value;
        sensors.humidityValid = true;
      }
    }
  }
  if (sensors.ads2Ok && adsReadVolts(ADS2_ADDR, 2, v)) {
    sensors.mqAdcVoltage = v;
    if (v >= 0.0f && v <= cfg.analogMaxV + 0.10f && cfg.mqMaxV > cfg.mqMinV) {
      sensors.mqRawPct = clampFloat((v - cfg.mqMinV) * 100.0f / (cfg.mqMaxV - cfg.mqMinV), 0.0f, 100.0f);
      sensors.mqValid = true;
    }
  }
  sensors.lastUpdateMs = now;
}
static bool capturePHCalibration(uint8_t point, float knownPH, String &message) {
  if (point > 2 || !finiteInRange(knownPH, 1.0f, 13.0f)) { message = "pH calibration point must be 1.0–13.0."; return false; }
  if (taskKind != TASK_NONE || anyDoseRelayOn()) { message = "Calibration locked during test/dose/mix."; return false; }
  float voltage;
  if (!adsAddressPresent(ADS1_ADDR) || !adsReadVolts(ADS1_ADDR, 0, voltage) || voltage < 0.05f || voltage > 3.20f) {
    message = "pH input invalid; check ADS1115 #1 A0, probe, and buffer solution."; return false;
  }
  for (uint8_t i = 0; i < 3; ++i) {
    if (i != point && cfg.phPointValid[i] && fabsf(cfg.phVoltage[i] - voltage) < 0.025f) {
      message = "Calibration voltage too close to an existing point; rinse probe and use the correct buffer."; return false;
    }
  }
  cfg.phBuffer[point] = knownPH;
  cfg.phVoltage[point] = voltage;
  cfg.phPointValid[point] = true;
  if (countPhCalPoints() >= 2) {
    float check;
    if (!calculatePhFromVoltage(voltage, check)) {
      cfg.phPointValid[point] = false;
      message = "pH calibration slope is implausible; check wiring/buffer and retry.";
      return false;
    }
  }
  saveConfig();
  readSensorsNow();
  message = String("pH buffer ") + String(knownPH, 2) + " recorded at " + String(voltage, 3) + "V.";
  lastAction = message;
  queueVoice("cal_ok");
  return true;
}
static bool matchPHToKnown(float knownPH, String &message) {
  if (!finiteInRange(knownPH, 1.0f, 13.0f)) { message = "Desired pH must be 1.0–13.0."; return false; }
  if (taskKind != TASK_NONE || anyDoseRelayOn()) { message = "Calibration locked during test/dose/mix."; return false; }
  readSensorsNow();
  if (!sensors.phValid) { message = "Live pH is unavailable; complete at least two pH buffer calibrations first."; return false; }
  float proposedOffset = cfg.phOffset + knownPH - sensors.ph;
  if (!finiteInRange(proposedOffset, -5.0f, 5.0f)) { message = "pH offset correction exceeds ±5.00; recalibrate with buffers instead."; return false; }
  cfg.phOffset = proposedOffset;
  saveConfig();
  readSensorsNow();
  message = String("Live pH offset matched to ") + String(knownPH, 2) + ".";
  lastAction = message;
  return true;
}
static bool calibrateTdsPPM(float knownPPM, String &message) {
  if (!finiteInRange(knownPPM, 20.0f, 1000.0f)) { message = "SEN0244 calibration reference must be 20–1000 ppm."; return false; }
  if (taskKind != TASK_NONE || anyDoseRelayOn()) { message = "Calibration locked during test/dose/mix."; return false; }
  float voltage;
  if (!adsAddressPresent(ADS1_ADDR) || !adsReadVolts(ADS1_ADDR, 1, voltage) || voltage < 0.02f || voltage > 2.40f) {
    message = "TDS input invalid/too low; check ADS1115 #1 A1 and place probe in known solution."; return false;
  }
  float rawPpm = dfrobotTdsPpmFromVolts(voltage, cfg.waterTempC);
  if (!finiteInRange(rawPpm, 20.0f, 1300.0f)) { message = "Raw TDS response is outside the calibration range."; return false; }
  float factor = knownPPM / rawPpm;
  if (!finiteInRange(factor, 0.10f, 10.0f)) { message = "Calculated SEN0244 factor is implausible; check the probe and standard solution."; return false; }
  cfg.tdsCalibrationFactor = factor;
  cfg.tdsReferencePPM = knownPPM;
  cfg.tdsCalibrated = true;
  saveConfig();
  readSensorsNow();
  message = String("SEN0244 matched to ") + String(knownPPM, 0) + " ppm. EC is derived as PPM / selected scale.";
  lastAction = message;
  queueVoice("cal_ok");
  return true;
}
// -------------------------- MP3 alert / speaker ------------------------------
static bool validVoiceSlot(const String &slot) {
  static const char *allowed[] = {
    "boot", "test", "stop", "voice_on", "res_on", "res_off", "valve_on", "valve_off",
    "test_ec", "test_ph", "ec_low", "ec_ok", "ec_limit", "ph_low", "ph_high", "ph_limit",
    "test_done", "retest_ec", "retest_ph", "dose_nuta", "dose_nutb", "dose_phup", "dose_phdn",
    "mixing", "mix_off", "mix_done", "mist_on", "mist_auto", "mist_off", "fan_on", "fan_off",
    "cal_ok", "batch_new", "transplant", "harvest"
  };
  for (const char *name : allowed) if (slot == name) return true;
  return false;
}
#if HYDRO_ENABLE_MP3
static void stopAudioPlayback() {
  if (audioGenerator) {
    if (audioGenerator->isRunning()) audioGenerator->stop();
    delete audioGenerator;
    audioGenerator = nullptr;
  }
  if (audioSource) {
    audioSource->close();
    delete audioSource;
    audioSource = nullptr;
  }
  activeVoiceSlot = "";
}
static bool startVoiceNow(const String &slot) {
  if (!cfg.voiceEnabled || !sensors.fsOk || !validVoiceSlot(slot)) return false;
  String path = String("/voice/") + slot + ".mp3";
  if (!LittleFS.exists(path.c_str())) return false;
  stopAudioPlayback();
  audioSource = new AudioFileSourceLittleFS(path.c_str());
  if (!audioSource || !audioSource->isOpen()) {
    if (audioSource) { delete audioSource; audioSource = nullptr; }
    return false;
  }
  if (!audioOutput) {
    audioOutput = new AudioOutputI2S();
    if (!audioOutput) { delete audioSource; audioSource = nullptr; return false; }
    audioOutput->SetPinout(PIN_I2S_BCLK, PIN_I2S_LRC, PIN_I2S_DIN);
    audioOutput->SetGain(0.35f);
  }
  audioGenerator = new AudioGeneratorMP3();
  if (!audioGenerator || !audioGenerator->begin(audioSource, audioOutput)) {
    stopAudioPlayback();
    return false;
  }
  activeVoiceSlot = slot;
  return true;
}
#endif
static void queueVoice(const String &slot) {
  if (emergencyStopLatched || !cfg.voiceEnabled || !validVoiceSlot(slot)) return;
#if HYDRO_ENABLE_MP3
  if (!audioGenerator) {
    if (startVoiceNow(slot)) return;
  }
#endif
  uint8_t next = (uint8_t)((voiceQueueWrite + 1) % MAX_VOICE_QUEUE);
  if (next == voiceQueueRead) return;
  voiceQueue[voiceQueueWrite] = slot;
  voiceQueueWrite = next;
}
static void stopAudioAndClearQueue() {
#if HYDRO_ENABLE_MP3
  stopAudioPlayback();
#endif
  voiceQueueRead = voiceQueueWrite = 0;
}
static void tickAudio() {
#if HYDRO_ENABLE_MP3
  if (emergencyStopLatched || !cfg.voiceEnabled) { stopAudioAndClearQueue(); return; }
  if (audioGenerator) {
    if (audioGenerator->isRunning()) {
      if (!audioGenerator->loop()) stopAudioPlayback();
      return;
    }
    stopAudioPlayback();
  }
  if (voiceQueueRead != voiceQueueWrite) {
    String slot = voiceQueue[voiceQueueRead];
    voiceQueueRead = (uint8_t)((voiceQueueRead + 1) % MAX_VOICE_QUEUE);
    startVoiceNow(slot);
  }
#endif
}
// ---------------------- Automation finite-state machine ---------------------
static const char *stageText(Stage s) {
  switch (s) {
    case ST_EC_PRE_DELAY: return "VALVE TEST SETTLE";
    case ST_EC_SAMPLE: return "TESTING EC";
    case ST_EC_DECIDE: return "EC DECISION";
    case ST_EC_DOSE_A: return "DOSING NUTRIENT A";
    case ST_EC_MIX_A: return "MIXING AFTER NUTRIENT A";
    case ST_EC_DOSE_B: return "DOSING NUTRIENT B";
    case ST_EC_MIX_B: return "MIXING AFTER NUTRIENT B";
    case ST_PH_GAP: return "EC -> pH 3s GAP";
    case ST_PH_PRE_DELAY: return "VALVE pH SETTLE";
    case ST_PH_SAMPLE: return "TESTING pH";
    case ST_PH_DECIDE: return "pH DECISION";
    case ST_PH_DOSE_UP: return "DOSING pH UP";
    case ST_PH_DOSE_DOWN: return "DOSING pH DOWN";
    case ST_PH_MIX: return "MIXING AFTER pH";
    case ST_PH_RETEST_DELAY: return "pH RETEST SETTLE";
    case ST_MANUAL_DOSE_FIRST: return "MANUAL NUTRIENT 1/2";
    case ST_MANUAL_MIX_FIRST: return "MANUAL MIX 1/2";
    case ST_MANUAL_DOSE_SECOND: return "MANUAL NUTRIENT 2/2";
    case ST_MANUAL_MIX_SECOND: return "MANUAL MIX 2/2";
    case ST_MANUAL_PH_DOSE: return "MANUAL pH DOSE";
    case ST_MANUAL_PH_MIX: return "MANUAL pH MIX";
    case ST_MANUAL_MIX_ONLY: return "MANUAL WATER MIX";
    default: return "IDLE";
  }
}
static void notifyEvent(const String &message, const char *voiceSlot = nullptr) {
  lastAlert = message;
  lastAction = message;
  Serial.println(message);
  if (voiceSlot && voiceSlot[0]) queueVoice(voiceSlot);
}
static void enterTimedStage(Stage nextStage, uint32_t durationMs) {
  stage = nextStage;
  stageDeadlineMs = millis() + durationMs;
  stateMessage = stageText(stage);
}
static void startDoseRelay(RelayId relay, Stage doseStage, uint16_t seconds) {
  setValveRouteTest(false);
  setProbeGates(false, false);
  setRelay(R_MIXER, false);
  setRelay(R_NUTA, false); setRelay(R_NUTB, false); setRelay(R_PHUP, false); setRelay(R_PHDOWN, false);
  if (seconds == 0) {
    stage = ST_IDLE;
    return;
  }
  setRelay(relay, true);
  enterTimedStage(doseStage, (uint32_t)seconds * 1000UL);
}
static void startMixStage(Stage mixStage) {
  setRelay(R_NUTA, false); setRelay(R_NUTB, false); setRelay(R_PHUP, false); setRelay(R_PHDOWN, false);
  setValveRouteTest(false);
  setRelay(R_MIXER, true);
  enterTimedStage(mixStage, (uint32_t)cfg.mixSec * 1000UL);
}
static void startSampleWindow(bool ph) {
  sampleWindow.isPH = ph;
  sampleWindow.sum = 0.0f;
  sampleWindow.count = 0;
  sampleWindow.startedMs = millis();
  sampleWindow.lastSampleMs = millis();
  stage = ph ? ST_PH_SAMPLE : ST_EC_SAMPLE;
  stateMessage = stageText(stage);
  if (ph) queueVoice("test_ph"); else queueVoice("test_ec");
}
static bool sampleWindowTick(float &result) {
  const uint32_t now = millis();
  uint32_t samplePeriod = (uint32_t)cfg.sensorIntervalSec * 1000UL;
  if (samplePeriod < 1000UL) samplePeriod = 1000UL;
  if (elapsedAtLeast(now, sampleWindow.lastSampleMs, samplePeriod)) {
    sampleWindow.lastSampleMs = now;
    if (sensorDataFresh()) {
      bool valid = sampleWindow.isPH ? sensors.phValid : sensors.ecValid;
      float value = sampleWindow.isPH ? sensors.ph : sensors.ec;
      if (valid && isfinite(value)) {
        sampleWindow.sum += value;
        ++sampleWindow.count;
      }
    }
  }
  if (!elapsedAtLeast(now, sampleWindow.startedMs, (uint32_t)cfg.valveSampleSec * 1000UL)) return false;
  if (sampleWindow.count < 3) {
    result = NAN;
    return true;
  }
  result = sampleWindow.sum / (float)sampleWindow.count;
  return true;
}
static void finishTask(const String &message, bool success) {
  TaskKind finishedKind = taskKind;
  setRelay(R_NUTA, false); setRelay(R_NUTB, false); setRelay(R_PHUP, false); setRelay(R_PHDOWN, false);
  setRelay(R_MIXER, false);
  setValveRouteTest(false);
  setProbeGates(!cfg.simMode, !cfg.simMode);
  taskKind = TASK_NONE;
  stage = ST_IDLE;
  stateMessage = success ? "AUTO AI READY" : "TASK STOPPED";
  notifyEvent(message, success ? "test_done" : nullptr);
  nextTestMs = millis() + (uint32_t)cfg.valveIntervalMin * 60000UL;
  if (finishedKind != TASK_AUTO_TEST && finishedKind != TASK_NONE && cfg.manualLockoutMin > 0) {
    autoDoseLockUntilMs = millis() + (uint32_t)cfg.manualLockoutMin * 60000UL;
  }
}
static bool beginTest(bool automatic, String &message) {
  if (emergencyStopLatched) { message = "Emergency stop is latched; clear it first."; return false; }
  if (taskKind != TASK_NONE) { message = "A test, dosing, or mixing sequence is already active."; return false; }
  if (valveManualActive) { message = "Manual valve test-route is active; turn it off or let it expire before starting a chemistry test."; return false; }
  if (!cfg.simMode && !adsAddressPresent(ADS1_ADDR)) { message = "ADS1115 #1 (0x48) is not connected."; return false; }
  if (automatic && (!phCalibrationReady() || !cfg.tdsCalibrated)) { message = "Automatic test/dosing requires calibrated pH and SEN0244 TDS."; return false; }
  taskKind = TASK_AUTO_TEST;
  ecDoseCycles = phDoseCycles = 0;
  sampledEC = sampledPH = NAN;
  sampledECValid = sampledPHValid = false;
  setProbeGates(true, false);
  setValveRouteTest(true);
  enterTimedStage(ST_EC_PRE_DELAY, (uint32_t)(cfg.valveDelaySec + (HYDRO_USE_PROBE_POWER_GATES ? 5 : 0)) * 1000UL);
  nextTestMs = millis() + (uint32_t)cfg.valveIntervalMin * 60000UL;
  message = automatic ? "Automatic EC → 3s → pH test started." : (cfg.simMode ? "Simulation test started; all physical outputs are inhibited." : "Manual EC → 3s → pH test started.");
  lastAction = message;
  return true;
}
static void beginPHPhase() {
  setProbeGates(false, true);
  setValveRouteTest(true);
  enterTimedStage(ST_PH_GAP, 3000UL);
}
static void startECRecheck() {
  setProbeGates(true, false);
  setValveRouteTest(true);
  enterTimedStage(ST_EC_PRE_DELAY, (uint32_t)(cfg.valveDelaySec + cfg.settleSec) * 1000UL);
}
static void startPHRecheck() {
  setProbeGates(false, true);
  setValveRouteTest(true);
  enterTimedStage(ST_PH_RETEST_DELAY, (uint32_t)(cfg.valveDelaySec + cfg.settleSec) * 1000UL);
}
static bool isAutoECDoseStage(Stage s) {
  return s == ST_EC_DOSE_A || s == ST_EC_MIX_A || s == ST_EC_DOSE_B || s == ST_EC_MIX_B;
}
static bool isAutoPHDoseStage(Stage s) {
  return s == ST_PH_DOSE_UP || s == ST_PH_DOSE_DOWN || s == ST_PH_MIX;
}
static void beginManualNutrient(bool startWithA, String &message) {
  if (emergencyStopLatched) { message = "Emergency stop is latched."; return; }
  if (taskKind != TASK_NONE) { message = "Locked: test/dose/mix is already active."; return; }
  if (valveManualActive) { message = "Turn off or wait for the manual valve test-route before dosing."; return; }
  if (cfg.nutrientDoseSec == 0) { message = "Nutrient dose burst is zero; no pump started."; return; }
  taskKind = startWithA ? TASK_MANUAL_NUT_A : TASK_MANUAL_NUT_B;
  setValveRouteTest(false);
  if (startWithA) {
    startDoseRelay(R_NUTA, ST_MANUAL_DOSE_FIRST, cfg.nutrientDoseSec);
    message = "Manual balanced nutrient sequence: A → mix → B → mix.";
    queueVoice("dose_nuta");
  } else {
    startDoseRelay(R_NUTB, ST_MANUAL_DOSE_FIRST, cfg.nutrientDoseSec);
    message = "Manual balanced nutrient sequence: B → mix → A → mix.";
    queueVoice("dose_nutb");
  }
  lastAction = message;
}
static void beginManualPH(bool up, String &message) {
  if (emergencyStopLatched) { message = "Emergency stop is latched."; return; }
  if (taskKind != TASK_NONE) { message = "Locked: test/dose/mix is already active."; return; }
  if (valveManualActive) { message = "Turn off or wait for the manual valve test-route before dosing."; return; }
  uint16_t seconds = up ? cfg.phUpDoseSec : cfg.phDownDoseSec;
  if (seconds == 0) { message = up ? "pH UP is disabled (burst=0s)." : "pH DOWN is disabled (burst=0s)."; return; }
  taskKind = up ? TASK_MANUAL_PH_UP : TASK_MANUAL_PH_DOWN;
  startDoseRelay(up ? R_PHUP : R_PHDOWN, ST_MANUAL_PH_DOSE, seconds);
  message = up ? "Manual pH UP pulse then mix started." : "Manual pH DOWN pulse then mix started.";
  lastAction = message;
  queueVoice(up ? "dose_phup" : "dose_phdn");
}
static void beginManualMixer(String &message) {
  if (emergencyStopLatched) { message = "Emergency stop is latched."; return; }
  if (taskKind != TASK_NONE) { message = "Water mixer locked during active test/dose/mix."; return; }
  if (valveManualActive) { message = "Turn off or wait for the manual valve test-route before mixing."; return; }
  taskKind = TASK_MANUAL_MIX;
  setValveRouteTest(false);
  setRelay(R_MIXER, true);
  enterTimedStage(ST_MANUAL_MIX_ONLY, (uint32_t)cfg.mixSec * 1000UL);
  message = "Manual reservoir mixing started.";
  lastAction = message;
  queueVoice("mixing");
}
static void tickAutomation() {
  const uint32_t now = millis();
  if (emergencyStopLatched) {
    if (taskKind != TASK_NONE) {
      taskKind = TASK_NONE;
      stage = ST_IDLE;
    }
    return;
  }
  if (taskKind == TASK_NONE) {
    if (cfg.autoTest && !cfg.simMode && !valveManualActive && deadlineReached(now, nextTestMs) &&
        sensors.ads1Ok && phCalibrationReady() && cfg.tdsCalibrated) {
      String ignored;
      beginTest(true, ignored);
    }
    return;
  }
  switch (stage) {
    case ST_EC_PRE_DELAY:
      if (deadlineReached(now, stageDeadlineMs)) startSampleWindow(false);
      break;
    case ST_EC_SAMPLE: {
      float value;
      if (sampleWindowTick(value)) {
        sampledEC = value;
        sampledECValid = isfinite(value);
        stage = ST_EC_DECIDE;
        stateMessage = stageText(stage);
      }
      break;
    }
    case ST_EC_DECIDE:
      if (!sampledECValid || !sensors.ads1Ok || !sensors.ecValid || !sensorDataFresh()) {
        notifyEvent("EC sample invalid/missing/stale; nutrient dosing inhibited.");
        beginPHPhase();
      } else if (sampledEC > cfg.ecMax) {
        notifyEvent(String("EC high (") + String(sampledEC, 2) + " mS/cm); no automatic dilution pump is installed.");
        beginPHPhase();
      } else if (sampledEC < cfg.ecMin && cfg.autoEC && !cfg.simMode && cfg.tdsCalibrated && !autoDoseLockActive()) {
        if (ecDoseCycles >= cfg.maxDoseCycles) {
          notifyEvent("EC maximum dose-cycle limit reached; check nutrient tanks/probe.", "ec_limit");
          beginPHPhase();
        } else if (!sensorDataFresh()) {
          notifyEvent("EC reading became stale; dosing inhibited.");
          beginPHPhase();
        } else if (cfg.nutrientDoseSec == 0) {
          notifyEvent("EC is low but nutrient dose burst is set to 0 seconds.");
          beginPHPhase();
        } else {
          notifyEvent(String("EC low (") + String(sampledEC, 2) + "); dosing balanced Nut A/B pair.", "ec_low");
          startDoseRelay(R_NUTA, ST_EC_DOSE_A, cfg.nutrientDoseSec);
        }
      } else {
        if (sampledEC < cfg.ecMin && !cfg.tdsCalibrated) notifyEvent("EC is low, but SEN0244 is not calibrated; nutrient dosing is inhibited.");
        else if (sampledEC < cfg.ecMin && cfg.simMode) notifyEvent("EC is low in simulation; no physical nutrient dose was run.");
        else if (sampledEC < cfg.ecMin && autoDoseLockActive()) notifyEvent("EC is low; automatic dose lockout is active after a manual dose.");
        else if (sampledEC < cfg.ecMin && !cfg.autoEC) notifyEvent("EC is low; Auto EC is disabled, so no nutrient dose was run.");
        else notifyEvent(String("EC OK: ") + String(sampledEC, 2) + " mS/cm.");
        beginPHPhase();
      }
      break;
    case ST_EC_DOSE_A:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_NUTA, false);
        startMixStage(ST_EC_MIX_A);
      }
      break;
    case ST_EC_MIX_A:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_MIXER, false);
        startDoseRelay(R_NUTB, ST_EC_DOSE_B, cfg.nutrientDoseSec);
      }
      break;
    case ST_EC_DOSE_B:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_NUTB, false);
        startMixStage(ST_EC_MIX_B);
      }
      break;
    case ST_EC_MIX_B:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_MIXER, false);
        ++ecDoseCycles;
        notifyEvent(String("Nutrient pair mixed; EC retest ") + String(ecDoseCycles) + "/" + String(cfg.maxDoseCycles) + ".", "retest_ec");
        startECRecheck();
      }
      break;
    case ST_PH_GAP:
      if (deadlineReached(now, stageDeadlineMs)) {
        setValveRouteTest(true);
        enterTimedStage(ST_PH_PRE_DELAY, (uint32_t)(cfg.valveDelaySec + (HYDRO_USE_PROBE_POWER_GATES ? 5 : 0)) * 1000UL);
      }
      break;
    case ST_PH_PRE_DELAY:
      if (deadlineReached(now, stageDeadlineMs)) startSampleWindow(true);
      break;
    case ST_PH_RETEST_DELAY:
      if (deadlineReached(now, stageDeadlineMs)) startSampleWindow(true);
      break;
    case ST_PH_SAMPLE: {
      float value;
      if (sampleWindowTick(value)) {
        sampledPH = value;
        sampledPHValid = isfinite(value);
        stage = ST_PH_DECIDE;
        stateMessage = stageText(stage);
      }
      break;
    }
    case ST_PH_DECIDE:
      if (!sampledPHValid || !sensors.ads1Ok || !sensors.phValid || !sensorDataFresh()) {
        finishTask("pH sample invalid/missing/stale; test ended with outputs safe.", false);
      } else if (sampledPH < cfg.phMin && cfg.autoPH && !cfg.simMode && phCalibrationReady() && !autoDoseLockActive()) {
        if (phDoseCycles >= cfg.maxDoseCycles) {
          notifyEvent("pH maximum dose-cycle limit reached; check pH UP tank/probe.", "ph_limit");
          finishTask("pH safety limit reached; valve returned to normal state.", false);
        } else if (!sensorDataFresh() || cfg.phUpDoseSec == 0) {
          notifyEvent("pH is low but reading is stale or pH UP burst is zero; no dose.");
          finishTask("pH correction skipped; outputs safe.", false);
        } else {
          notifyEvent(String("pH low (") + String(sampledPH, 2) + "); dosing pH UP.", "ph_low");
          startDoseRelay(R_PHUP, ST_PH_DOSE_UP, cfg.phUpDoseSec);
        }
      } else if (sampledPH > cfg.phMax && cfg.autoPH && !cfg.simMode && phCalibrationReady() && !autoDoseLockActive()) {
        if (phDoseCycles >= cfg.maxDoseCycles) {
          notifyEvent("pH maximum dose-cycle limit reached; check pH DOWN tank/probe.", "ph_limit");
          finishTask("pH safety limit reached; valve returned to normal state.", false);
        } else if (!sensorDataFresh() || cfg.phDownDoseSec == 0) {
          notifyEvent("pH is high but reading is stale or pH DOWN burst is zero; no dose.");
          finishTask("pH correction skipped; outputs safe.", false);
        } else {
          notifyEvent(String("pH high (") + String(sampledPH, 2) + "); dosing pH DOWN.", "ph_high");
          startDoseRelay(R_PHDOWN, ST_PH_DOSE_DOWN, cfg.phDownDoseSec);
        }
      } else {
        if ((sampledPH < cfg.phMin || sampledPH > cfg.phMax) && cfg.simMode) notifyEvent("pH is out of target in simulation; no physical pH dose was run.");
        else if ((sampledPH < cfg.phMin || sampledPH > cfg.phMax) && autoDoseLockActive()) notifyEvent("pH is out of target; automatic dose lockout is active.");
        else if ((sampledPH < cfg.phMin || sampledPH > cfg.phMax) && !cfg.autoPH) notifyEvent("pH is out of target; Auto pH is disabled, so no pH dose was run.");
        else notifyEvent(String("pH OK: ") + String(sampledPH, 2) + ".");
        finishTask("Sequential EC → 3s → pH test complete; valve returned to normal state.", true);
      }
      break;
    case ST_PH_DOSE_UP:
    case ST_PH_DOSE_DOWN:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(stage == ST_PH_DOSE_UP ? R_PHUP : R_PHDOWN, false);
        startMixStage(ST_PH_MIX);
      }
      break;
    case ST_PH_MIX:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_MIXER, false);
        ++phDoseCycles;
        notifyEvent(String("pH dose mixed; retest ") + String(phDoseCycles) + "/" + String(cfg.maxDoseCycles) + ".", "retest_ph");
        startPHRecheck();
      }
      break;
    case ST_MANUAL_DOSE_FIRST:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_NUTA, false); setRelay(R_NUTB, false);
        startMixStage(ST_MANUAL_MIX_FIRST);
      }
      break;
    case ST_MANUAL_MIX_FIRST:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_MIXER, false);
        RelayId second = (taskKind == TASK_MANUAL_NUT_A) ? R_NUTB : R_NUTA;
        startDoseRelay(second, ST_MANUAL_DOSE_SECOND, cfg.nutrientDoseSec);
      }
      break;
    case ST_MANUAL_DOSE_SECOND:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_NUTA, false); setRelay(R_NUTB, false);
        startMixStage(ST_MANUAL_MIX_SECOND);
      }
      break;
    case ST_MANUAL_MIX_SECOND:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_MIXER, false);
        finishTask("Manual balanced nutrient sequence finished; outputs safe.", true);
      }
      break;
    case ST_MANUAL_PH_DOSE:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_PHUP, false); setRelay(R_PHDOWN, false);
        startMixStage(ST_MANUAL_PH_MIX);
      }
      break;
    case ST_MANUAL_PH_MIX:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_MIXER, false);
        finishTask("Manual pH pulse and mixing finished; outputs safe.", true);
      }
      break;
    case ST_MANUAL_MIX_ONLY:
      if (deadlineReached(now, stageDeadlineMs)) {
        setRelay(R_MIXER, false);
        finishTask("Manual mixing finished; outputs safe.", true);
      }
      break;
    default:
      finishTask("Unknown automation state; all sequence outputs stopped.", false);
      break;
  }
}
// -------------------------- Climate & irrigation ----------------------------
static bool inMinuteWindow(uint16_t start, uint16_t end, uint16_t nowMinute) {
  if (start == end) return false;
  if (start < end) return nowMinute >= start && nowMinute < end;
  return nowMinute >= start || nowMinute < end;
}
static void tickClimate() {
  const uint32_t now = millis();
  if (emergencyStopLatched) {
    setRelay(R_FAN, false);
    setRelay(R_MIST, false);
    return;
  }
  if (fanOverride.active && deadlineReached(now, fanOverride.untilMs)) fanOverride.active = false;
  if (mistOverride.active && deadlineReached(now, mistOverride.untilMs)) mistOverride.active = false;
  bool fresh = sensorDataFresh();
  if (fresh && sensors.tempValid) {
    if (sensors.tempC >= cfg.fanOnC) fanAutoState = true;
    else if (sensors.tempC <= cfg.fanOffC) fanAutoState = false;
  } else {
    fanAutoState = false;
  }
  if (!fresh || !sensors.humidityValid || sensors.humidityPct < 2.0f) {
    mistAutoState = false;
    mistBurstActive = false;
  } else if (sensors.humidityPct >= cfg.mistOffPct) {
    mistAutoState = false;
    mistBurstActive = false;
  } else if (mistBurstActive) {
    if (deadlineReached(now, mistBurstEndsMs)) {
      mistBurstActive = false;
      mistAutoState = false;
      mistCooldownEndsMs = now + (uint32_t)cfg.mistCooldownSec * 1000UL;
    } else {
      mistAutoState = true;
    }
  } else if (sensors.humidityPct <= cfg.mistOnPct && deadlineReached(now, mistCooldownEndsMs)) {
    mistBurstActive = true;
    mistBurstEndsMs = now + (uint32_t)cfg.mistSpraySec * 1000UL;
    mistAutoState = true;
    notifyEvent(String("Humidity dry (") + String(sensors.humidityPct, 0) + "%); starting a bounded mist burst.", "mist_auto");
  }
  bool fanWanted = fanOverride.active ? fanOverride.desired : fanAutoState;
  bool mistWanted = mistOverride.active ? mistOverride.desired : mistAutoState;
  setRelay(R_FAN, fanWanted);
  setRelay(R_MIST, mistWanted);
}
static void tickReservoirPump() {
  if (!elapsedAtLeast(millis(), lastIrrigationEvalMs, 1000UL)) return;
  lastIrrigationEvalMs = millis();
  bool wanted = false;
  struct tm local;
  if (readWallClock(local)) {
    uint16_t minute = (uint16_t)(local.tm_hour * 60 + local.tm_min);
    if (inMinuteWindow(cfg.reservoirStartMin, cfg.reservoirEndMin, minute)) wanted = true;
  }
  if (!wanted) {
    uint32_t onMs = (uint32_t)cfg.reservoirOnMin * 60000UL;
    uint32_t offMs = (uint32_t)cfg.reservoirOffMin * 60000UL;
    uint32_t period = onMs + offMs;
    if (period > 0) wanted = ((millis() - reservoirCycleStartMs) % period) < onMs;
  }
  if (cfg.resForceOff) wanted = false;
  if (emergencyStopLatched) wanted = false;
  setRelay(R_RESPUMP, wanted);
}
static void tickManualValve() {
  if (valveManualActive && deadlineReached(millis(), valveManualEndsMs)) {
    valveManualActive = false;
    if (taskKind == TASK_NONE) setValveRouteTest(false);
    notifyEvent("Manual valve override expired; valve returned to normal state.", "valve_off");
  }
}
// ------------------------- Network / web dashboard --------------------------
static bool requireAuth() {
  if (web.authenticate(cfg.adminUser, cfg.adminPass)) return true;
  web.requestAuthentication(BASIC_AUTH, "SmartHydro S3");
  return false;
}
static bool sameOriginIfProvided() {
  String origin = web.header("Origin");
  if (!origin.length()) return true;
  String host = web.hostHeader();
  if (!host.length()) return false;
  String expected = String("http://") + host;
  return origin == expected || (host.indexOf(':') < 0 && origin == expected + ":80");
}
static void sendJson(int code, const String &payload) {
  web.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  web.sendHeader("Pragma", "no-cache");
  web.send(code, "application/json; charset=utf-8", payload);
}
static void sendMessage(int code, bool ok, const String &message) {
  StaticJsonDocument<512> doc;
  doc["ok"] = ok;
  doc["message"] = message;
  String out;
  serializeJson(doc, out);
  sendJson(code, out);
}
static bool parseRequestJson(DynamicJsonDocument &doc) {
  if (!sameOriginIfProvided()) return false;
  if (!web.header("Content-Type").startsWith("application/json")) return false;
  if (!web.hasArg("plain")) return false;
  DeserializationError err = deserializeJson(doc, web.arg("plain"));
  return !err && doc.is<JsonObject>();
}
static String currentStateText() {
  if (emergencyStopLatched) return "EMERGENCY STOP LATCHED";
  if (taskKind != TASK_NONE) return String(stageText(stage));
  if (cfg.simMode) return "SIMULATION — OUTPUTS INHIBITED";
  if (autoDoseLockActive()) return "AUTO DOSE LOCKOUT";
  return "AUTO AI READY";
}
static void handleApiStatus() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(3072);
  doc["version"] = FW_VERSION;
  doc["deviceId"] = cfg.deviceId;
  doc["simMode"] = cfg.simMode;
  doc["autoPH"] = cfg.autoPH;
  doc["autoEC"] = cfg.autoEC;
  doc["autoTest"] = cfg.autoTest;
  doc["emergencyStop"] = emergencyStopLatched;
  doc["stateText"] = currentStateText();
  doc["alert"] = lastAlert;
  doc["lastAction"] = lastAction;
  doc["time"] = wallClockText();
  doc["timeValid"] = (wallClockText() != "Time not set");
  doc["uptimeSec"] = millis() / 1000UL;
  doc["wifiConnected"] = WiFi.status() == WL_CONNECTED;
  doc["staIp"] = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "";
  doc["apIp"] = WiFi.softAPIP().toString();
  doc["ads1Ok"] = sensors.ads1Ok;
  doc["ads2Ok"] = sensors.ads2Ok;
  doc["lcdOk"] = sensors.lcdOk;
  doc["rtcOk"] = rtcDetected;
  doc["fsOk"] = sensors.fsOk;
  doc["phCalibrated"] = sensors.phCalibrated;
  doc["tdsCalibrated"] = sensors.tdsCalibrated;
  doc["sensorFresh"] = sensorDataFresh();
  if (isfinite(sensors.phVoltage)) doc["phVoltage"] = sensors.phVoltage; else doc["phVoltage"] = nullptr;
  if (sensors.phValid) doc["ph"] = sensors.ph; else doc["ph"] = nullptr;
  if (sensors.ecValid) doc["ec"] = sensors.ec; else doc["ec"] = nullptr;
  if (sensors.ecValid) doc["tdsPpm"] = (uint16_t)roundf(sensors.tdsPpm); else doc["tdsPpm"] = nullptr;
  if (sensors.tempValid) doc["tempC"] = sensors.tempC; else doc["tempC"] = nullptr;
  if (sensors.humidityValid) doc["humidityPct"] = sensors.humidityPct; else doc["humidityPct"] = nullptr;
  if (sensors.mqValid) doc["mqRawPct"] = sensors.mqRawPct; else doc["mqRawPct"] = nullptr;
  doc["phMin"] = cfg.phMin; doc["phMax"] = cfg.phMax;
  doc["ecMin"] = cfg.ecMin; doc["ecMax"] = cfg.ecMax;
  doc["ppmScale"] = cfg.ppmScale;
  doc["fanOnC"] = cfg.fanOnC; doc["fanOffC"] = cfg.fanOffC;
  doc["mistOnPct"] = cfg.mistOnPct; doc["mistOffPct"] = cfg.mistOffPct;
  doc["resForceOff"] = cfg.resForceOff;
  doc["resStart"] = formatClock(cfg.reservoirStartMin);
  doc["resEnd"] = formatClock(cfg.reservoirEndMin);
  doc["resOnMin"] = cfg.reservoirOnMin; doc["resOffMin"] = cfg.reservoirOffMin;
  doc["valveTestRoute"] = valveTestRoute;
  doc["manualValveActive"] = valveManualActive;
  doc["nextTestSec"] = (int32_t)(nextTestMs - millis()) > 0 ? (nextTestMs - millis()) / 1000UL : 0;
  doc["ecDoseCycles"] = ecDoseCycles; doc["phDoseCycles"] = phDoseCycles;
  doc["autoDoseLockout"] = autoDoseLockActive();
  JsonObject outputs = doc.createNestedObject("outputs");
  for (uint8_t i = 0; i < RELAY_COUNT; ++i) outputs[RELAY_NAMES[i]] = relayState[i];
  JsonObject validity = doc.createNestedObject("valid");
  validity["ph"] = sensors.phValid; validity["ec"] = sensors.ecValid;
  validity["temp"] = sensors.tempValid; validity["humidity"] = sensors.humidityValid;
  validity["mq135Raw"] = sensors.mqValid;
  String out;
  serializeJson(doc, out);
  sendJson(200, out);
}
static void addSettingsJson(JsonDocument &doc, bool includeSecrets) {
  doc["simMode"] = cfg.simMode; doc["autoPH"] = cfg.autoPH; doc["autoEC"] = cfg.autoEC;
  doc["autoTest"] = cfg.autoTest; doc["voiceEnabled"] = cfg.voiceEnabled;
  doc["simPH"] = cfg.simPH; doc["simEC"] = cfg.simEC; doc["simTempC"] = cfg.simTempC; doc["simHumidity"] = cfg.simHumidity;
  doc["resForceOff"] = cfg.resForceOff;
  doc["phMin"] = cfg.phMin; doc["phMax"] = cfg.phMax;
  doc["ecMin"] = cfg.ecMin; doc["ecMax"] = cfg.ecMax; doc["ppmScale"] = cfg.ppmScale;
  doc["waterTempC"] = cfg.waterTempC; doc["tdsCalibrated"] = cfg.tdsCalibrated;
  doc["tdsReferencePPM"] = cfg.tdsReferencePPM;
  doc["phCalibrated"] = phCalibrationReady();
  doc["analogMaxV"] = cfg.analogMaxV; doc["tempMinC"] = cfg.tempMinC; doc["tempMaxC"] = cfg.tempMaxC;
  doc["humidityMinPct"] = cfg.humidityMinPct; doc["humidityMaxPct"] = cfg.humidityMaxPct;
  doc["mqMinV"] = cfg.mqMinV; doc["mqMaxV"] = cfg.mqMaxV;
  doc["fanOnC"] = cfg.fanOnC; doc["fanOffC"] = cfg.fanOffC;
  doc["mistOnPct"] = cfg.mistOnPct; doc["mistOffPct"] = cfg.mistOffPct;
  doc["sensorIntervalSec"] = cfg.sensorIntervalSec;
  doc["nutrientDoseSec"] = cfg.nutrientDoseSec; doc["phUpDoseSec"] = cfg.phUpDoseSec; doc["phDownDoseSec"] = cfg.phDownDoseSec;
  doc["mixSec"] = cfg.mixSec; doc["settleSec"] = cfg.settleSec; doc["manualLockoutMin"] = cfg.manualLockoutMin;
  doc["mistSpraySec"] = cfg.mistSpraySec; doc["mistCooldownSec"] = cfg.mistCooldownSec; doc["fanOverrideSec"] = cfg.fanOverrideSec;
  doc["valveIntervalMin"] = cfg.valveIntervalMin; doc["valveDelaySec"] = cfg.valveDelaySec;
  doc["valveSampleSec"] = cfg.valveSampleSec; doc["maxDoseCycles"] = cfg.maxDoseCycles;
  doc["reservoirOnMin"] = cfg.reservoirOnMin; doc["reservoirOffMin"] = cfg.reservoirOffMin;
  doc["reservoirStart"] = formatClock(cfg.reservoirStartMin); doc["reservoirEnd"] = formatClock(cfg.reservoirEndMin);
  doc["valveManualSec"] = cfg.valveManualSec;
  doc["wifiConfigured"] = strlen(cfg.wifiSsid) > 0;
  doc["deviceId"] = cfg.deviceId;
  JsonArray buffers = doc.createNestedArray("phBuffers");
  for (uint8_t i = 0; i < 3; ++i) {
    JsonObject p = buffers.createNestedObject();
    p["ph"] = cfg.phBuffer[i]; p["voltage"] = cfg.phVoltage[i]; p["valid"] = cfg.phPointValid[i];
  }
  if (includeSecrets) {
    doc["wifiSsid"] = cfg.wifiSsid;
    doc["apSsid"] = cfg.apSsid;
    doc["adminUser"] = cfg.adminUser;
  }
}
static void handleApiSettingsGet() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(4096);
  addSettingsJson(doc, true);
  String out; serializeJson(doc, out); sendJson(200, out);
}
static void handleApiSettingsPost() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(4096);
  if (!parseRequestJson(doc)) { sendMessage(400, false, "Invalid JSON body."); return; }
  Config proposed = cfg;
#define READ_BOOL(KEY, FIELD) do { if (doc.containsKey(KEY)) { JsonVariantConst v = doc[KEY]; if (!v.is<bool>()) { sendMessage(400, false, String(KEY) + " must be a boolean."); return; } proposed.FIELD = v.as<bool>(); } } while (0)
#define READ_FLOAT(KEY, FIELD) do { if (doc.containsKey(KEY)) { JsonVariantConst v = doc[KEY]; if (!jsonIsNumber(v) || !isfinite(v.as<float>())) { sendMessage(400, false, String(KEY) + " must be a finite number."); return; } proposed.FIELD = v.as<float>(); } } while (0)
#define READ_UINT(KEY, FIELD) do { if (doc.containsKey(KEY)) { JsonVariantConst v = doc[KEY]; if (!v.is<uint32_t>() || v.as<uint32_t>() > 65535UL) { sendMessage(400, false, String(KEY) + " must be a whole number from 0 to 65535."); return; } proposed.FIELD = (uint16_t)v.as<uint32_t>(); } } while (0)
  READ_BOOL("simMode", simMode); READ_BOOL("autoPH", autoPH); READ_BOOL("autoEC", autoEC);
  READ_BOOL("autoTest", autoTest); READ_BOOL("voiceEnabled", voiceEnabled); READ_BOOL("resForceOff", resForceOff);
  READ_FLOAT("simPH", simPH); READ_FLOAT("simEC", simEC); READ_FLOAT("simTempC", simTempC); READ_FLOAT("simHumidity", simHumidity);
  READ_FLOAT("phMin", phMin); READ_FLOAT("phMax", phMax); READ_FLOAT("ecMin", ecMin); READ_FLOAT("ecMax", ecMax);
  READ_FLOAT("ppmScale", ppmScale); READ_FLOAT("waterTempC", waterTempC);
  READ_FLOAT("analogMaxV", analogMaxV); READ_FLOAT("tempMinC", tempMinC); READ_FLOAT("tempMaxC", tempMaxC);
  READ_FLOAT("humidityMinPct", humidityMinPct); READ_FLOAT("humidityMaxPct", humidityMaxPct);
  READ_FLOAT("mqMinV", mqMinV); READ_FLOAT("mqMaxV", mqMaxV);
  READ_FLOAT("fanOnC", fanOnC); READ_FLOAT("fanOffC", fanOffC);
  READ_FLOAT("mistOnPct", mistOnPct); READ_FLOAT("mistOffPct", mistOffPct);
  READ_UINT("sensorIntervalSec", sensorIntervalSec); READ_UINT("nutrientDoseSec", nutrientDoseSec);
  READ_UINT("phUpDoseSec", phUpDoseSec); READ_UINT("phDownDoseSec", phDownDoseSec);
  READ_UINT("mixSec", mixSec); READ_UINT("settleSec", settleSec); READ_UINT("manualLockoutMin", manualLockoutMin);
  READ_UINT("mistSpraySec", mistSpraySec); READ_UINT("mistCooldownSec", mistCooldownSec); READ_UINT("fanOverrideSec", fanOverrideSec);
  READ_UINT("valveIntervalMin", valveIntervalMin); READ_UINT("valveDelaySec", valveDelaySec);
  READ_UINT("valveSampleSec", valveSampleSec); READ_UINT("maxDoseCycles", maxDoseCycles);
  READ_UINT("reservoirOnMin", reservoirOnMin); READ_UINT("reservoirOffMin", reservoirOffMin);
  READ_UINT("valveManualSec", valveManualSec);
#undef READ_BOOL
#undef READ_FLOAT
#undef READ_UINT
  if (doc.containsKey("reservoirStart") && (!doc["reservoirStart"].is<const char *>() || !parseClock(doc["reservoirStart"].as<const char *>(), proposed.reservoirStartMin))) {
    sendMessage(400, false, "reservoirStart must be HH:MM."); return;
  }
  if (doc.containsKey("reservoirEnd") && (!doc["reservoirEnd"].is<const char *>() || !parseClock(doc["reservoirEnd"].as<const char *>(), proposed.reservoirEndMin))) {
    sendMessage(400, false, "reservoirEnd must be HH:MM."); return;
  }
  if (!finiteInRange(proposed.simPH, 0.0f, 14.0f) || !finiteInRange(proposed.simEC, 0.0f, 2.5f) ||
      !finiteInRange(proposed.simTempC, -40.0f, 80.0f) || !finiteInRange(proposed.simHumidity, 0.0f, 100.0f)) {
    sendMessage(400, false, "Simulation values are out of range."); return;
  }
  String why;
  if (!configValid(proposed, why)) { sendMessage(400, false, why); return; }
  bool simChanged = proposed.simMode != cfg.simMode;
  if (taskKind != TASK_NONE && ((!cfg.autoEC && proposed.autoEC) || (!cfg.autoPH && proposed.autoPH))) {
    sendMessage(409, false, "Enable Auto EC/pH only after the active test or dose sequence has finished."); return;
  }
  bool autoECDisabled = cfg.autoEC && !proposed.autoEC;
  bool autoPHDisabled = cfg.autoPH && !proposed.autoPH;
  bool voiceWasEnabled = cfg.voiceEnabled;
  bool autoCorrectionStopped = false;
  cfg = proposed;
  if (simChanged) {
    taskKind = TASK_NONE; stage = ST_IDLE;
    valveManualActive = false; fanOverride.active = false; mistOverride.active = false;
    allRelaysOffDirect();
    setProbeGates(!cfg.simMode, !cfg.simMode);
  } else if (taskKind == TASK_AUTO_TEST &&
             ((autoECDisabled && isAutoECDoseStage(stage)) ||
              (autoPHDisabled && isAutoPHDoseStage(stage)))) {
    finishTask("Automatic dosing was disabled in settings; the active correction was stopped.", false);
    autoCorrectionStopped = true;
  }
  if (voiceWasEnabled && !cfg.voiceEnabled) stopAudioAndClearQueue();
  saveConfig();
  nextTestMs = millis() + (uint32_t)cfg.valveIntervalMin * 60000UL;
  sendMessage(200, true, autoCorrectionStopped
      ? "Settings saved; the active automatic correction was stopped."
      : "Settings validated and saved. Auto dosing remains calibration-gated.");
}
static void handleApiCommand() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(512);
  if (!parseRequestJson(doc) || !doc["cmd"].is<const char *>()) { sendMessage(400, false, "JSON body must include cmd."); return; }
  String cmd = doc["cmd"].as<String>();
  String message;
  if (cmd == "stop") {
    latchEmergencyStop();
    sendMessage(200, true, lastAlert);
    return;
  }
  if (cmd == "resume" || cmd == "clearStop") {
    clearEmergencyStop(message);
    sendMessage(200, true, message);
    return;
  }
  if (emergencyStopLatched) { sendMessage(423, false, "Emergency stop is latched; clear it before operating."); return; }
  if (cmd == "testnow" || cmd == "runTest") {
    bool ok = beginTest(false, message);
    sendMessage(ok ? 200 : 409, ok, message);
    return;
  }
  if (cmd == "respump") {
    cfg.resForceOff = !cfg.resForceOff;
    saveConfig();
    message = cfg.resForceOff ? "Reservoir pump forced OFF; schedule overridden." : "Reservoir pump returned to AUTO schedule.";
    lastAction = message;
    sendMessage(200, true, message);
    return;
  }
  if (cmd == "valve") {
    if (taskKind != TASK_NONE) { sendMessage(409, false, "Valve locked during test/dosing/mixing."); return; }
    if (valveTestRoute && valveManualActive) {
      valveManualActive = false;
      setValveRouteTest(false);
      message = "Manual valve override OFF; normal valve state restored.";
    } else {
      valveManualActive = true;
      valveManualEndsMs = millis() + (uint32_t)cfg.valveManualSec * 1000UL;
      setValveRouteTest(true);
      message = "Manual test-box route ON for a bounded interval.";
    }
    lastAction = message;
    sendMessage(200, true, message);
    return;
  }
  if (cmd == "mist" || cmd == "fan") {
    if (doc.containsKey("on") && !doc["on"].is<bool>()) { sendMessage(400, false, "Optional on field must be a boolean."); return; }
    if (cfg.simMode) { sendMessage(200, true, "Simulation only: no physical relay was energized."); return; }
    RelayId relay = cmd == "mist" ? R_MIST : R_FAN;
    TimedOverride &ov = cmd == "mist" ? mistOverride : fanOverride;
    bool current = ov.active ? ov.desired : relayState[relay];
    bool desired = doc.containsKey("on") ? doc["on"].as<bool>() : !current;
    ov.active = true;
    ov.desired = desired;
    ov.untilMs = millis() + (uint32_t)cfg.fanOverrideSec * 1000UL;
    message = String(cmd == "mist" ? "Misting" : "Exhaust fan") + (desired ? " forced ON" : " held OFF") + " temporarily.";
    lastAction = message;
    sendMessage(200, true, message);
    return;
  }
  if (cmd == "mixer") {
    if (valveManualActive) { sendMessage(409, false, "Turn off or wait for the manual valve test-route before mixing."); return; }
    bool ok = taskKind == TASK_NONE;
    if (ok) beginManualMixer(message);
    else message = "Water mixer locked during active sequence.";
    if (ok && cfg.simMode) message += " Simulation only: physical mixer remains OFF.";
    sendMessage(ok ? 200 : 409, ok, message);
    return;
  }
  if (cmd == "nuta" || cmd == "nutb") {
    if (taskKind != TASK_NONE) { sendMessage(409, false, "Locked: test/dose/mix is already active."); return; }
    if (valveManualActive) { sendMessage(409, false, "Turn off or wait for the manual valve test-route before dosing."); return; }
    if (cfg.nutrientDoseSec == 0) { sendMessage(409, false, "Nutrient dose burst is zero; no pump started."); return; }
    beginManualNutrient(cmd == "nuta", message);
    if (cfg.simMode) message += " Simulation only: physical dosing outputs remain OFF.";
    sendMessage(200, true, message);
    return;
  }
  if (cmd == "phup" || cmd == "phdown") {
    if (taskKind != TASK_NONE) { sendMessage(409, false, "Locked: test/dose/mix is already active."); return; }
    if (valveManualActive) { sendMessage(409, false, "Turn off or wait for the manual valve test-route before dosing."); return; }
    if ((cmd == "phup" && cfg.phUpDoseSec == 0) || (cmd == "phdown" && cfg.phDownDoseSec == 0)) {
      sendMessage(409, false, "Selected pH dose is disabled (burst=0s)."); return;
    }
    beginManualPH(cmd == "phup", message);
    if (cfg.simMode) message += " Simulation only: physical dosing outputs remain OFF.";
    sendMessage(200, true, message);
    return;
  }
  if (cmd == "voice") {
    cfg.voiceEnabled = !cfg.voiceEnabled;
    if (!cfg.voiceEnabled) stopAudioAndClearQueue(); else queueVoice("voice_on");
    saveConfig();
    message = cfg.voiceEnabled ? "Voice alerts enabled." : "Voice alerts muted.";
    sendMessage(200, true, message);
    return;
  }
  if (cmd == "testvoice") {
#if HYDRO_ENABLE_MP3
    if (!cfg.voiceEnabled) { sendMessage(409, false, "Voice alerts are muted; enable them first."); return; }
    if (!sensors.fsOk) { sendMessage(503, false, "LittleFS unavailable; no MP3 can be played."); return; }
    if (!LittleFS.exists("/voice/test.mp3")) { sendMessage(404, false, "Upload an MP3 to the test slot first."); return; }
    queueVoice("test");
    sendMessage(200, true, "Speaker test queued.");
#else
    sendMessage(503, false, "MP3 support was disabled at compile time.");
#endif
    return;
  }
  if (cmd == "sim") {
    cfg.simMode = !cfg.simMode;
    taskKind = TASK_NONE; stage = ST_IDLE;
    valveManualActive = false; fanOverride.active = false; mistOverride.active = false;
    allRelaysOffDirect();
    setProbeGates(!cfg.simMode, !cfg.simMode);
    nextTestMs = millis() + AUTO_TEST_BOOT_DELAY_MS;
    saveConfig();
    message = cfg.simMode ? "Simulation enabled; all physical relays inhibited." : "Simulation disabled. Verify calibration and load wiring before AUTO.";
    lastAction = message;
    sendMessage(200, true, message);
    return;
  }
  if (cmd == "autoPH" || cmd == "autoEC" || cmd == "autoTest") {
    if (!doc["on"].is<bool>()) { sendMessage(400, false, "Include boolean field on."); return; }
    bool on = doc["on"].as<bool>();
    bool wasOn = cmd == "autoPH" ? cfg.autoPH : (cmd == "autoEC" ? cfg.autoEC : cfg.autoTest);
    if (on && !wasOn && taskKind != TASK_NONE && (cmd == "autoPH" || cmd == "autoEC")) {
      sendMessage(409, false, "Enable Auto EC/pH only after the active test or dose sequence has finished."); return;
    }
    bool correctionStopped = false;
    if (cmd == "autoPH") cfg.autoPH = on;
    else if (cmd == "autoEC") cfg.autoEC = on;
    else cfg.autoTest = on;
    if (!on && wasOn && taskKind == TASK_AUTO_TEST &&
        ((cmd == "autoEC" && isAutoECDoseStage(stage)) ||
         (cmd == "autoPH" && isAutoPHDoseStage(stage)))) {
      finishTask(String(cmd) + " disabled; the active automated correction was stopped.", false);
      correctionStopped = true;
    }
    if (on) nextTestMs = millis() + (uint32_t)cfg.valveIntervalMin * 60000UL;
    saveConfig();
    message = cmd + (on ? " enabled." : " disabled.");
    if (correctionStopped) message += " The active correction was stopped.";
    if (cmd == "autoPH" && on && !phCalibrationReady()) message += " It will remain inhibited until pH calibration is complete.";
    if (cmd == "autoEC" && on && !cfg.tdsCalibrated) message += " It will remain inhibited until SEN0244 calibration is complete.";
    sendMessage(200, true, message);
    return;
  }
  sendMessage(404, false, "Unknown command.");
}
static void handleApiCalibrate() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(512);
  if (!parseRequestJson(doc) || !doc["kind"].is<const char *>()) { sendMessage(400, false, "JSON body must include kind."); return; }
  String kind = doc["kind"].as<String>();
  if (taskKind != TASK_NONE || anyDoseRelayOn() || valveManualActive) {
    sendMessage(409, false, "Calibration/reset locked during a test, dose, mixing, or manual valve route.");
    return;
  }
  float value = NAN;
  if (doc.containsKey("value")) {
    JsonVariantConst rawValue = doc["value"];
    if (!jsonIsNumber(rawValue) || !isfinite(rawValue.as<float>())) {
      sendMessage(400, false, "Calibration value must be a finite number."); return;
    }
    value = rawValue.as<float>();
  }
  String message;
  bool ok = false;
  if (kind == "ph-neutral") ok = capturePHCalibration(0, doc.containsKey("value") ? value : cfg.phBuffer[0], message);
  else if (kind == "ph-acid") ok = capturePHCalibration(1, doc.containsKey("value") ? value : cfg.phBuffer[1], message);
  else if (kind == "ph-alkaline") ok = capturePHCalibration(2, doc.containsKey("value") ? value : cfg.phBuffer[2], message);
  else if (kind == "ph-match") ok = matchPHToKnown(value, message);
  else if (kind == "tds-match") ok = calibrateTdsPPM(value, message);
  else if (kind == "ec-match") {
    float knownEC = value;
    if (!finiteInRange(knownEC, 0.05f, 2.0f)) { message = "Known EC must be 0.05–2.0 mS/cm."; }
    else ok = calibrateTdsPPM(knownEC * cfg.ppmScale, message);
  } else if (kind == "tds-reset") {
    cfg.tdsCalibrationFactor = 1.0f; cfg.tdsReferencePPM = 0; cfg.tdsCalibrated = false;
    saveConfig(); message = "SEN0244 calibration reset; automatic EC dosing is now inhibited."; ok = true;
  } else if (kind == "ph-reset") {
    for (uint8_t i = 0; i < 3; ++i) cfg.phPointValid[i] = false;
    cfg.phOffset = 0; saveConfig(); message = "pH calibration reset; automatic pH dosing is now inhibited."; ok = true;
  } else {
    message = "Unknown calibration kind.";
  }
  sendMessage(ok ? 200 : 400, ok, message);
}
static void handleApiWifi() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(512);
  if (!parseRequestJson(doc) || !doc["ssid"].is<const char *>()) { sendMessage(400, false, "JSON body must include ssid."); return; }
  String ssid = doc["ssid"].as<String>();
  if (doc.containsKey("pass") && !doc["pass"].is<const char *>()) { sendMessage(400, false, "Wi-Fi password must be a string."); return; }
  String pass = doc["pass"] | "";
  if (ssid.length() < 1 || ssid.length() > 32 || pass.length() > 64 || (pass.length() > 0 && pass.length() < 8)) {
    sendMessage(400, false, "SSID must be 1–32 chars; Wi-Fi password must be blank or 8–64 chars."); return;
  }
  copyText(cfg.wifiSsid, sizeof(cfg.wifiSsid), ssid.c_str());
  if (pass.length()) copyText(cfg.wifiPass, sizeof(cfg.wifiPass), pass.c_str());
  saveConfig();
  WiFi.disconnect(false, false);
  WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
  lastWifiRetryMs = millis();
  sendMessage(200, true, "Saved router credentials. AP stays available while STA connects.");
}
static void handleApiSecurity() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(512);
  if (!parseRequestJson(doc)) { sendMessage(400, false, "Invalid JSON body."); return; }
  Config proposed = cfg;
  bool apChanged = false;
  const char *securityKeys[] = {"adminUser", "adminPass", "apSsid", "apPass"};
  for (const char *key : securityKeys) {
    if (doc.containsKey(key) && !doc[key].is<const char *>()) {
      sendMessage(400, false, String(key) + " must be a string."); return;
    }
  }
  if (doc.containsKey("adminUser")) {
    String user = doc["adminUser"].as<String>();
    if (user.length() < 1 || user.length() > 24) { sendMessage(400, false, "Admin username must be 1–24 characters."); return; }
    copyText(proposed.adminUser, sizeof(proposed.adminUser), user.c_str());
  }
  if (doc.containsKey("adminPass")) {
    String pass = doc["adminPass"].as<String>();
    if (pass.length() < 12 || pass.length() > 64) { sendMessage(400, false, "Admin password must be 12–64 characters."); return; }
    copyText(proposed.adminPass, sizeof(proposed.adminPass), pass.c_str());
  }
  if (doc.containsKey("apSsid")) {
    String ap = doc["apSsid"].as<String>();
    if (ap.length() < 1 || ap.length() > 32) { sendMessage(400, false, "AP SSID must be 1–32 characters."); return; }
    copyText(proposed.apSsid, sizeof(proposed.apSsid), ap.c_str()); apChanged = true;
  }
  if (doc.containsKey("apPass")) {
    String pass = doc["apPass"].as<String>();
    if (pass.length() < 12 || pass.length() > 63) { sendMessage(400, false, "AP password must be 12–63 characters."); return; }
    copyText(proposed.apPass, sizeof(proposed.apPass), pass.c_str()); apChanged = true;
  }
  cfg = proposed;
  saveConfig();
  if (apChanged) wifiRestartAtMs = millis() + 3000UL;
  sendMessage(200, true, apChanged ? "Security saved. AP will restart in 3 seconds; reconnect with the new credentials." : "Admin credentials saved; re-authenticate with the new values.");
}
static const char *HTML_PAGE PROGMEM = R"HTML(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>SmartHydro Pro S3</title>
<style>
:root{color-scheme:dark;--bg:#06150e;--panel:#0b2418;--line:#1b6343;--green:#37d98a;--muted:#a9c5b6;--red:#ff6565;--amber:#ffd166}*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at top,#0d3b28,var(--bg) 62%);color:#effff6;font:15px system-ui,Segoe UI,Arial,sans-serif}.wrap{max-width:1050px;margin:auto;padding:16px}.top{display:flex;align-items:center;justify-content:space-between;gap:12px;border-bottom:1px solid var(--line);padding:10px 0 16px}.top h1{font-size:1.25rem;margin:0}.muted{color:var(--muted);font-size:.82rem}.badge{border:1px solid var(--line);border-radius:99px;padding:7px 10px;color:var(--green);font-size:.78rem}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:12px;margin:14px 0}.card{background:linear-gradient(145deg,rgba(13,49,32,.95),rgba(5,23,15,.95));border:1px solid var(--line);border-radius:16px;padding:14px;box-shadow:0 12px 30px #0003}.k{font-size:.78rem;color:var(--muted)}.v{font-size:1.7rem;font-weight:800;margin:4px 0}.sub{font-size:.76rem;color:var(--muted)}h2{font-size:1rem;margin:0 0 10px}.section{margin:14px 0}button{border:1px solid #26895a;background:#0f5035;color:#fff;border-radius:10px;padding:10px 12px;font-weight:700;cursor:pointer;margin:4px 4px 4px 0}button.danger{background:#6b1c20;border-color:#b64349}button.secondary{background:#142d20;border-color:#426b55}.row{display:flex;flex-wrap:wrap;gap:10px}.field{display:flex;flex-direction:column;gap:4px;flex:1;min-width:130px}.field label{font-size:.75rem;color:var(--muted)}input,select{background:#06150e;color:#fff;border:1px solid #2d704e;border-radius:8px;padding:9px;width:100%}.status{padding:10px;border-radius:10px;background:#04110b;border:1px solid #24543a;white-space:pre-wrap;font-size:.82rem}.on{color:#4af09a}.off{color:#ffb7b7}.warn{color:var(--amber)}table{width:100%;border-collapse:collapse;font-size:.8rem}th,td{text-align:left;padding:8px;border-bottom:1px solid #1c5038}.small{font-size:.72rem}.footer{padding:14px 0 28px;color:var(--muted);font-size:.75rem}details{margin:8px 0}summary{cursor:pointer;color:#9be9bf;font-weight:700}.switchrow{display:flex;align-items:center;gap:8px}.switchrow input{width:auto}.tileactions{display:flex;flex-wrap:wrap;gap:4px}.error{color:#ff9999}.ok{color:#75e9a4}</style></head><body><main class="wrap">
<header class="top"><div><h1>🌱 SmartHydro Pro S3</h1><div class="muted">Offline-first controller · local protected console</div></div><div id="mode" class="badge">Connecting…</div></header>
<div class="grid"><article class="card"><div class="k">Acidity</div><div id="ph" class="v">--</div><div id="phTarget" class="sub">Target --</div></article><article class="card"><div class="k">Nutrient (SEN0244)</div><div id="ec" class="v">--</div><div id="tds" class="sub">-- ppm</div></article><article class="card"><div class="k">Room Temperature</div><div id="temp" class="v">--</div><div id="fanTarget" class="sub">Fan --</div></article><article class="card"><div class="k">Relative Humidity</div><div id="hum" class="v">--</div><div id="mistTarget" class="sub">Mist --</div></article><article class="card"><div class="k">MQ-135 analog (relative)</div><div id="mq" class="v">--</div><div class="sub">Not AQI or ppm</div></article></div>
<section class="card section"><h2>System state & hardware</h2><div id="state" class="status">Loading status…</div><div class="tileactions"><button onclick="cmd('testnow')">Run EC → 3s → pH test</button><button onclick="cmd('respump')">Reservoir: force OFF / resume AUTO</button><button onclick="cmd('valve')">Valve test-route (timed)</button><button class="danger" onclick="cmd('stop')">EMERGENCY STOP</button><button class="secondary" onclick="cmd('resume')">Clear stop (outputs stay safe)</button></div><div class="muted small">All buttons are authenticated. Simulation mode inhibits physical outputs. A manual test can run enabled Auto EC/pH correction; turn those options off if you want measurement-only testing.</div></section>
<section class="card section"><h2>Manual / timed overrides</h2><div class="tileactions"><button onclick="cmd('mist')">Toggle mist override</button><button onclick="cmd('fan')">Toggle fan override</button><button onclick="cmd('mixer')">Mix reservoir</button><button onclick="cmd('nuta')">Balanced Nut A → B</button><button onclick="cmd('nutb')">Balanced Nut B → A</button><button onclick="cmd('phup')">pH UP pulse + mix</button><button onclick="cmd('phdown')">pH DOWN pulse + mix</button><button onclick="cmd('voice')">Toggle voice alerts</button><button onclick="cmd('testvoice')">Test speaker</button></div><div class="muted small">Dose pulses are bounded to 10s maximum; chemistry additions are locked during any test/mix task.</div></section>
<section class="card section"><h2>Calibration</h2><div class="muted small">Use fresh standards. Auto dosing stays inhibited until pH has ≥2 buffer points and SEN0244 has a known-standard match. EC is derived as TDS ÷ PPM scale, not measured directly: the DFRobot 1413 µS/cm / 707 ppm standard corresponds to scale ≈500. The default 700 scale mirrors the example dashboard; adjust it before matching EC if using the DFRobot standard.</div><div class="row" style="margin-top:10px"><button onclick="cal('ph-acid',4.01)">Capture pH 4.01 buffer</button><button onclick="cal('ph-neutral',6.86)">Capture pH 6.86 buffer</button><button onclick="cal('ph-alkaline',9.18)">Capture pH 9.18 buffer</button><button class="secondary" onclick="cal('ph-reset')">Reset pH calibration</button></div><div class="row"><div class="field"><label>Known TDS ppm in standard solution (20–1000)</label><input id="knownPpm" type="number" value="707"></div><div class="field"><label>Known EC in mS/cm (optional, converted using selected PPM scale)</label><input id="knownEc" type="number" step="0.01" value="1.413"></div></div><div class="row"><button onclick="cal('tds-match',Number(document.getElementById('knownPpm').value))">Match SEN0244 to known ppm</button><button onclick="cal('ec-match',Number(document.getElementById('knownEc').value))">Match to known EC</button><button class="secondary" onclick="cal('tds-reset')">Reset SEN0244 calibration</button><button onclick="cmd('autoPH',{on:true})">Enable Auto pH</button><button onclick="cmd('autoEC',{on:true})">Enable Auto EC</button></div></section>
<section class="card section"><h2>Automation settings</h2><div class="row"><label class="switchrow"><input id="simMode" type="checkbox">Simulation mode (physical outputs OFF)</label><label class="switchrow"><input id="autoPH" type="checkbox">Auto pH</label><label class="switchrow"><input id="autoEC" type="checkbox">Auto nutrient EC</label><label class="switchrow"><input id="autoTest" type="checkbox">Automatic test</label></div><div class="row"><div class="field"><label>Simulated pH</label><input id="simPH" type="number" step="0.01"></div><div class="field"><label>Simulated EC mS/cm</label><input id="simEC" type="number" step="0.01"></div><div class="field"><label>Simulated temperature °C</label><input id="simTempC" type="number" step="0.1"></div><div class="field"><label>Simulated RH%</label><input id="simHumidity" type="number" step="1"></div></div><div class="row"><div class="field"><label>pH min</label><input id="phMin" type="number" step="0.01"></div><div class="field"><label>pH max</label><input id="phMax" type="number" step="0.01"></div><div class="field"><label>EC min mS/cm</label><input id="ecMin" type="number" step="0.01"></div><div class="field"><label>EC max mS/cm</label><input id="ecMax" type="number" step="0.01"></div><div class="field"><label>PPM per mS/cm</label><input id="ppmScale" type="number"></div></div><div class="row"><div class="field"><label>Fan ON °C</label><input id="fanOnC" type="number" step="0.5"></div><div class="field"><label>Fan OFF °C</label><input id="fanOffC" type="number" step="0.5"></div><div class="field"><label>Mist ON RH%</label><input id="mistOnPct" type="number"></div><div class="field"><label>Mist OFF RH%</label><input id="mistOffPct" type="number"></div></div><div class="row"><div class="field"><label>Nutrient dose seconds</label><input id="nutrientDoseSec" type="number"></div><div class="field"><label>pH UP seconds</label><input id="phUpDoseSec" type="number"></div><div class="field"><label>pH DOWN seconds</label><input id="phDownDoseSec" type="number"></div><div class="field"><label>Mix seconds</label><input id="mixSec" type="number"></div><div class="field"><label>Manual lockout minutes</label><input id="manualLockoutMin" type="number"></div></div><div class="row"><div class="field"><label>Auto test interval min</label><input id="valveIntervalMin" type="number"></div><div class="field"><label>Valve settle seconds</label><input id="valveDelaySec" type="number"></div><div class="field"><label>Sample window seconds</label><input id="valveSampleSec" type="number"></div><div class="field"><label>Max dose cycles/parameter</label><input id="maxDoseCycles" type="number"></div></div><div class="row"><div class="field"><label>Reservoir ON minutes</label><input id="reservoirOnMin" type="number"></div><div class="field"><label>Reservoir OFF minutes</label><input id="reservoirOffMin" type="number"></div><div class="field"><label>Daily continuous start</label><input id="reservoirStart" type="time"></div><div class="field"><label>Daily continuous end</label><input id="reservoirEnd" type="time"></div></div><div class="row"><div class="field"><label>Water temp °C for TDS compensation</label><input id="waterTempC" type="number" step="0.5"></div><div class="field"><label>Sensor interval seconds</label><input id="sensorIntervalSec" type="number"></div><div class="field"><label>Mist burst seconds</label><input id="mistSpraySec" type="number"></div><div class="field"><label>Mist cooldown seconds</label><input id="mistCooldownSec" type="number"></div><div class="field"><label>Manual climate override seconds</label><input id="fanOverrideSec" type="number"></div></div><div class="row"><div class="field"><label>ADS2 divider max V</label><input id="analogMaxV" type="number" step="0.01"></div><div class="field"><label>Temperature 0V °C</label><input id="tempMinC" type="number" step="0.1"></div><div class="field"><label>Temperature max °C</label><input id="tempMaxC" type="number" step="0.1"></div><div class="field"><label>Humidity min %</label><input id="humidityMinPct" type="number" step="1"></div><div class="field"><label>Humidity max %</label><input id="humidityMaxPct" type="number" step="1"></div></div><div class="row"><div class="field"><label>MQ-135 min ADS2 V (relative only)</label><input id="mqMinV" type="number" step="0.01"></div><div class="field"><label>MQ-135 max ADS2 V (relative only)</label><input id="mqMaxV" type="number" step="0.01"></div></div><button onclick="saveSettings()">Validate & save settings</button><button class="secondary" onclick="cmd('sim')">Toggle Simulation Mode</button></section>
<section class="card section"><h2>Router Wi-Fi / security</h2><details><summary>Connect to a 2.4 GHz router (local AP remains active)</summary><div class="row"><div class="field"><label>SSID</label><input id="wifiSsid"></div><div class="field"><label>Password (leave blank to keep saved password)</label><input id="wifiPass" type="password"></div></div><button onclick="saveWifi()">Save & connect</button></details><details><summary>Change generated admin/AP credentials</summary><div class="row"><div class="field"><label>Admin user</label><input id="adminUser"></div><div class="field"><label>New admin password (12+ chars)</label><input id="adminPass" type="password"></div><div class="field"><label>AP SSID</label><input id="apSsid"></div><div class="field"><label>New AP password (12+ chars)</label><input id="apPass" type="password"></div></div><button onclick="saveSecurity()">Save security</button><div class="muted small">Changing admin credentials requires browser re-authentication; changing AP credentials restarts the AP in 3 seconds.</div></details></section>
<section class="card section"><h2>Crop calendar (Day 14 transplant · Day 30–35 harvest window)</h2><div class="row"><div class="field"><label>Batch code</label><input id="batchCode"></div><div class="field"><label>Crop</label><input id="batchCrop"></div><div class="field"><label>Quantity</label><input id="batchQty" type="number" min="1"></div></div><button onclick="addBatch()">Log batch at device time</button><div style="overflow-x:auto"><table><thead><tr><th>Code</th><th>Crop</th><th>Qty</th><th>Age / Stage</th><th></th></tr></thead><tbody id="batches"><tr><td colspan="5">Loading…</td></tr></tbody></table></div></section>
<section class="card section"><h2>Offline MP3 alert uploads</h2><div class="muted small">Upload a short MP3 to a slot; files are stored in LittleFS and played through MAX98357A. The repository does not provide audio assets.</div><div class="row"><div class="field"><label>Voice slot</label><select id="voiceSlot"><option>test</option><option>boot</option><option>stop</option><option>voice_on</option><option>res_on</option><option>res_off</option><option>valve_on</option><option>valve_off</option><option>test_ec</option><option>test_ph</option><option>ec_low</option><option>ec_ok</option><option>ec_limit</option><option>ph_low</option><option>ph_high</option><option>ph_limit</option><option>test_done</option><option>retest_ec</option><option>retest_ph</option><option>dose_nuta</option><option>dose_nutb</option><option>dose_phup</option><option>dose_phdn</option><option>mixing</option><option>mix_off</option><option>mix_done</option><option>mist_on</option><option>mist_auto</option><option>mist_off</option><option>fan_on</option><option>fan_off</option><option>cal_ok</option><option>batch_new</option><option>transplant</option><option>harvest</option></select></div><div class="field"><label>MP3 file (≤700KB)</label><input id="voiceFile" type="file" accept="audio/mpeg,.mp3"></div></div><button onclick="uploadVoice()">Upload MP3 to selected slot</button><button class="secondary" onclick="cmd('testvoice')">Play test slot</button><div id="voiceFiles" class="muted small"></div></section>
<footer class="footer">Local-only control console. This firmware does not include Firebase/Telegram cloud credentials or the binary's licensing mechanism. Do not use MQ-135 raw output as a certified AQI/ppm reading. The dashboard emergency stop is software/network dependent, not a safety-rated disconnect. Install an independent physical power cutoff and tank-level/overflow protections.</footer>
</main><script>
const $=id=>document.getElementById(id);let lastStatus=null;
const api=(path,body)=>fetch(path,{method:body?'POST':'GET',headers:body?{'Content-Type':'application/json'}:{},body:body?JSON.stringify(body):undefined,cache:'no-store'}).then(r=>r.json().catch(()=>({})).then(d=>{if(!r.ok)throw new Error(d.message||('HTTP '+r.status));return d}));
const fmt=(x,n=2,s='')=>x===null||x===undefined?'--':Number(x).toFixed(n)+s;
const escapeHtml=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const toast=(s,err=false)=>{$('state').textContent=(err?'ERROR: ':'')+s;$('state').className='status '+(err?'error':'ok')};
const cmd=(name,extra={})=>api('/api/command',{cmd:name,...extra}).then(d=>{toast(d.message||'OK');if(['autoPH','autoEC','autoTest','sim'].includes(name))loadSettings();refresh()}).catch(e=>toast(e.message,true));
const cal=(kind,value)=>{const body={kind};if(value!==undefined)body.value=Number(value);api('/api/calibrate',body).then(d=>{toast(d.message||'Saved');loadSettings();refresh()}).catch(e=>toast(e.message,true))};
const fields=['simMode','autoPH','autoEC','autoTest','simPH','simEC','simTempC','simHumidity','phMin','phMax','ecMin','ecMax','ppmScale','fanOnC','fanOffC','mistOnPct','mistOffPct','nutrientDoseSec','phUpDoseSec','phDownDoseSec','mixSec','manualLockoutMin','valveIntervalMin','valveDelaySec','valveSampleSec','maxDoseCycles','reservoirOnMin','reservoirOffMin','reservoirStart','reservoirEnd','waterTempC','sensorIntervalSec','mistSpraySec','mistCooldownSec','fanOverrideSec','analogMaxV','tempMinC','tempMaxC','humidityMinPct','humidityMaxPct','mqMinV','mqMaxV'];
const loadVoiceList=()=>api('/api/voice/list').then(a=>{$('voiceFiles').textContent='Available MP3 slots: '+a.filter(x=>x.exists).map(x=>x.slot).join(', ')}).catch(()=>{});
const loadBatches=()=>api('/api/batches').then(arr=>{$('batches').innerHTML=arr.length?arr.map(b=>`<tr><td>${escapeHtml(b.code)}</td><td>${escapeHtml(b.crop)}</td><td>${b.qty}</td><td>Day ${b.ageDays} · ${escapeHtml(b.stage)}</td><td><button class="secondary" onclick="deleteBatch(${b.id})">Delete</button></td></tr>`).join(''):'<tr><td colspan="5">No batches logged</td></tr>'}).catch(()=>{});
const refresh=()=>api('/api/status').then(s=>{lastStatus=s;$('mode').textContent=s.simMode?'SIM · OUTPUTS OFF':(s.wifiConnected?'ESP32 LIVE · '+s.staIp:'LOCAL AP · '+s.apIp);$('ph').textContent=fmt(s.ph,2,' pH');$('ec').textContent=fmt(s.ec,2,' mS/cm');$('tds').textContent=fmt(s.tdsPpm,0,' ppm · scale '+s.ppmScale);$('temp').textContent=fmt(s.tempC,1,' °C');$('hum').textContent=fmt(s.humidityPct,0,' % RH');$('mq').textContent=fmt(s.mqRawPct,0,' % relative');$('phTarget').textContent=`Target ${s.phMin}–${s.phMax} · calibrated ${s.phCalibrated}`;$('fanTarget').textContent=`Fan ON ≥${s.fanOnC}°C / OFF ≤${s.fanOffC}°C`;$('mistTarget').textContent=`Mist dry ≤${s.mistOnPct}% / stop ≥${s.mistOffPct}%`;let out=`${s.stateText}\nTime: ${s.time}\nDevice: ${s.deviceId}\nWi-Fi: ${s.wifiConnected?'STA '+s.staIp:'AP '+s.apIp}\nI2C: ADS1 ${s.ads1Ok?'OK':'MISSING'} · ADS2 ${s.ads2Ok?'OK':'MISSING'} · LCD ${s.lcdOk?'OK':'MISSING'} · RTC ${s.rtcOk?'OK':'—'} · FS ${s.fsOk?'OK':'MISSING'}\nCalibration: pH ${s.phCalibrated?'READY':'NOT READY'} · SEN0244 ${s.tdsCalibrated?'READY':'NOT READY'} · fresh ${s.sensorFresh}\nGPIO outputs (commanded; no relay feedback): ${Object.entries(s.outputs).map(([k,v])=>k+':'+(v?'ON':'off')).join(' | ')}\nValve: ${s.valveTestRoute?'TEST ROUTE':'NORMAL'} · reservoir ${s.resForceOff?'FORCED OFF':'AUTO'}\nNext test: ${s.nextTestSec}s · lockout ${s.autoDoseLockout?'ACTIVE':'clear'}\nAlert: ${s.alert||'—'}`;$('state').textContent=out;loadBatches()}).catch(e=>{$('mode').textContent='OFFLINE';$('state').textContent=e.message});
const loadSettings=()=>api('/api/settings').then(d=>{for(const k of fields){if($(k)){if($(k).type==='checkbox')$(k).checked=!!d[k];else $(k).value=d[k]??''}}$('wifiSsid').value=d.wifiSsid||'';$('adminUser').value=d.adminUser||'';$('apSsid').value=d.apSsid||'';loadVoiceList()}).catch(()=>{});
const saveSettings=()=>{const body={};for(const k of fields){if($(k))body[k]=$(k).type==='checkbox'?$(k).checked:($(k).type==='number'?Number($(k).value):$(k).value)}api('/api/settings',body).then(d=>{toast(d.message);refresh()}).catch(e=>toast(e.message,true))};
const saveWifi=()=>api('/api/wifi',{ssid:$('wifiSsid').value,pass:$('wifiPass').value}).then(d=>{$('wifiPass').value='';toast(d.message)}).catch(e=>toast(e.message,true));
const saveSecurity=()=>{const body={adminUser:$('adminUser').value};if($('adminPass').value)body.adminPass=$('adminPass').value;if($('apSsid').value)body.apSsid=$('apSsid').value;if($('apPass').value)body.apPass=$('apPass').value;api('/api/security',body).then(d=>{$('adminPass').value='';$('apPass').value='';toast(d.message)}).catch(e=>toast(e.message,true))};
const addBatch=()=>api('/api/batches',{code:$('batchCode').value,crop:$('batchCrop').value,qty:Number($('batchQty').value)}).then(d=>{toast(d.message);$('batchCode').value='';$('batchCrop').value='';$('batchQty').value='';loadBatches()}).catch(e=>toast(e.message,true));
const deleteBatch=id=>{if(confirm('Delete this batch?'))api('/api/batches/delete',{id}).then(()=>loadBatches()).catch(e=>toast(e.message,true))};
const uploadVoice=()=>{const f=$('voiceFile').files[0];if(!f){toast('Select an MP3 first.',true);return}if(f.size>716800){toast('File exceeds 700KB.',true);return}const fd=new FormData();fd.append('file',f,f.name);fetch('/api/voice/upload?slot='+encodeURIComponent($('voiceSlot').value),{method:'POST',body:fd}).then(r=>r.json().then(d=>{if(!r.ok)throw new Error(d.message||'Upload failed');return d})).then(d=>{toast(d.message);loadVoiceList()}).catch(e=>toast(e.message,true))};
loadSettings();refresh();setInterval(refresh,3000);
</script></body></html>
)HTML";
static void handleRoot() {
  if (!requireAuth()) return;
  web.sendHeader("Cache-Control", "no-store");
  web.send_P(200, "text/html; charset=utf-8", HTML_PAGE);
}
static void handleApiBatchesGet() {
  if (!requireAuth()) return;
  StaticJsonDocument<4096> doc;
  JsonArray arr = doc.to<JsonArray>();
  struct tm local;
  time_t now = 0;
  bool hasTime = readWallClock(local, &now);
  for (uint8_t i = 0; i < batchCount; ++i) {
    JsonObject o = arr.createNestedObject();
    o["id"] = batches[i].id; o["code"] = batches[i].code; o["crop"] = batches[i].crop;
    o["qty"] = batches[i].quantity; o["sown"] = (long long)batches[i].sownEpoch;
    o["ageDays"] = hasTime ? batchAgeDays(batches[i], now) : -1;
    o["stage"] = hasTime ? batchStageText(batchAgeDays(batches[i], now)) : "TIME NOT SET";
  }
  String out; serializeJson(doc, out); sendJson(200, out);
}
static void handleApiBatchesPost() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(512);
  if (!parseRequestJson(doc)) { sendMessage(400, false, "Invalid JSON body."); return; }
  if (!doc["code"].is<const char *>() || !doc["crop"].is<const char *>()) {
    sendMessage(400, false, "Batch code and crop must be strings."); return;
  }
  if (batchCount >= MAX_BATCHES) { sendMessage(507, false, "Batch storage is full; delete a completed batch first."); return; }
  String code = doc["code"] | "";
  String crop = doc["crop"] | "";
  if (!doc["qty"].is<uint32_t>()) { sendMessage(400, false, "Batch quantity must be a whole number."); return; }
  uint32_t qtyRaw = doc["qty"].as<uint32_t>();
  code.trim(); crop.trim();
  if (!code.length() || code.length() > 23 || !crop.length() || crop.length() > 47 || qtyRaw < 1 || qtyRaw > 60000) {
    sendMessage(400, false, "Batch requires code (1–23 chars), crop (1–47 chars), and quantity 1–60000."); return;
  }
  uint16_t qty = (uint16_t)qtyRaw;
  time_t sown = 0;
  time_t currentEpoch = 0;
  struct tm local;
  bool clockValid = readWallClock(local, &currentEpoch);
  if (doc.containsKey("sownEpoch")) {
    if (!doc["sownEpoch"].is<uint32_t>()) { sendMessage(400, false, "Sowing epoch must be a positive whole-number timestamp."); return; }
    sown = (time_t)doc["sownEpoch"].as<uint32_t>();
  } else if (!clockValid) { sendMessage(409, false, "Clock is not set. Sync NTP or install/set the DS3231 before logging a batch."); return; }
  if (sown < 1700000000 || (clockValid && sown > currentEpoch + 86400)) {
    sendMessage(400, false, "Sowing time is invalid or too far in the future."); return;
  }
  CropBatch &b = batches[batchCount++];
  memset(&b, 0, sizeof(b));
  b.id = esp_random(); if (b.id == 0) b.id = (uint32_t)millis() + 1;
  copyText(b.code, sizeof(b.code), code.c_str());
  copyText(b.crop, sizeof(b.crop), crop.c_str());
  b.quantity = qty;
  b.sownEpoch = sown;
  saveBatches();
  notifyEvent(String("New crop batch logged: ") + code + " / " + crop + ".", "batch_new");
  sendMessage(200, true, "Batch saved. Day 14 transplant and Day 30–35 harvest milestones are scheduled.");
}
static void handleApiBatchDelete() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(256);
  if (!parseRequestJson(doc) || !doc["id"].is<uint32_t>()) { sendMessage(400, false, "JSON body must include a whole-number id."); return; }
  uint32_t id = doc["id"].as<uint32_t>();
  int found = -1;
  for (uint8_t i = 0; i < batchCount; ++i) if (batches[i].id == id) { found = i; break; }
  if (found < 0) { sendMessage(404, false, "Batch not found."); return; }
  for (uint8_t i = (uint8_t)found; i + 1 < batchCount; ++i) batches[i] = batches[i + 1];
  --batchCount;
  saveBatches();
  sendMessage(200, true, "Batch removed.");
}
static void handleApiVoiceList() {
  if (!requireAuth()) return;
  StaticJsonDocument<2048> doc;
  JsonArray arr = doc.to<JsonArray>();
  static const char *slots[] = {
    "boot", "test", "stop", "voice_on", "res_on", "res_off", "valve_on", "valve_off", "test_ec", "test_ph",
    "ec_low", "ec_ok", "ec_limit", "ph_low", "ph_high", "ph_limit", "test_done", "retest_ec", "retest_ph",
    "dose_nuta", "dose_nutb", "dose_phup", "dose_phdn", "mixing", "mix_off", "mix_done", "mist_on", "mist_auto",
    "mist_off", "fan_on", "fan_off", "cal_ok", "batch_new", "transplant", "harvest"
  };
  for (const char *slot : slots) {
    JsonObject o = arr.createNestedObject();
    o["slot"] = slot;
    String path = String("/voice/") + slot + ".mp3";
    o["exists"] = sensors.fsOk && LittleFS.exists(path.c_str());
  }
  String out; serializeJson(doc, out); sendJson(200, out);
}
static void handleApiVoiceDelete() {
  if (!requireAuth()) return;
  DynamicJsonDocument doc(256);
  if (!parseRequestJson(doc) || !doc["slot"].is<const char *>()) { sendMessage(400, false, "JSON body must include slot."); return; }
  String slot = doc["slot"].as<String>();
  if (!validVoiceSlot(slot) || !sensors.fsOk) { sendMessage(400, false, "Unknown slot or filesystem unavailable."); return; }
  String path = String("/voice/") + slot + ".mp3";
  bool ok = LittleFS.exists(path.c_str()) && LittleFS.remove(path.c_str());
  sendMessage(ok ? 200 : 404, ok, ok ? "Voice file deleted." : "Voice file not found.");
}
static void handleVoiceUploadData() {
  if (!requireAuth()) return;
  HTTPUpload &upload = web.upload();
  if (!sameOriginIfProvided()) {
    if (upload.status == UPLOAD_FILE_START) {
      voiceUploadStarted = true; voiceUploadComplete = false; voiceUploadFailed = true;
      voiceUploadError = "Cross-origin upload rejected.";
    }
    if (upload.status == UPLOAD_FILE_END || upload.status == UPLOAD_FILE_ABORTED) {
      if (voiceUploadFile) voiceUploadFile.close();
      if (sensors.fsOk) LittleFS.remove("/voice/upload.tmp");
    }
    return;
  }
  if (upload.status == UPLOAD_FILE_START) {
    voiceUploadStarted = true;
    voiceUploadComplete = false;
    voiceUploadFailed = false;
    voiceUploadError = "";
    voiceUploadBytes = 0;
    voiceUploadSlot = web.arg("slot");
    voiceUploadTarget = String("/voice/") + voiceUploadSlot + ".mp3";
    voiceUploadTemp = "/voice/upload.tmp";
    if (!sensors.fsOk) { voiceUploadFailed = true; voiceUploadError = "LittleFS is not available."; return; }
    if (!validVoiceSlot(voiceUploadSlot)) { voiceUploadFailed = true; voiceUploadError = "Invalid voice slot."; return; }
    String uploadName = upload.filename;
    uploadName.toLowerCase();
    if (!uploadName.endsWith(".mp3")) { voiceUploadFailed = true; voiceUploadError = "Upload a file with the .mp3 extension."; return; }
    size_t fsTotal = LittleFS.totalBytes();
    size_t fsUsed = LittleFS.usedBytes();
    if (fsUsed >= fsTotal || fsTotal - fsUsed < 4096) { voiceUploadFailed = true; voiceUploadError = "LittleFS does not have enough free space."; return; }
    if (audioGenerator && activeVoiceSlot == voiceUploadSlot) stopAudioAndClearQueue();
    LittleFS.remove(voiceUploadTemp.c_str());
    voiceUploadFile = LittleFS.open(voiceUploadTemp.c_str(), "w");
    if (!voiceUploadFile) { voiceUploadFailed = true; voiceUploadError = "Could not create temporary upload file."; }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (voiceUploadFailed) return;
    voiceUploadBytes += upload.currentSize;
    if (voiceUploadBytes > MAX_VOICE_FILE_BYTES || !voiceUploadFile || voiceUploadFile.write(upload.buf, upload.currentSize) != upload.currentSize) {
      voiceUploadFailed = true;
      voiceUploadError = "Write failed or file exceeds the limit.";
      if (voiceUploadFile) voiceUploadFile.close();
      LittleFS.remove(voiceUploadTemp.c_str());
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (voiceUploadFile) voiceUploadFile.close();
    if (!voiceUploadFailed && voiceUploadBytes == 0) {
      voiceUploadFailed = true;
      voiceUploadError = "MP3 file is empty.";
      LittleFS.remove(voiceUploadTemp.c_str());
    }
    if (!voiceUploadFailed) {
      LittleFS.remove(voiceUploadTarget.c_str());
      if (!LittleFS.rename(voiceUploadTemp.c_str(), voiceUploadTarget.c_str())) {
        voiceUploadFailed = true;
        voiceUploadError = "Could not commit the uploaded MP3.";
        LittleFS.remove(voiceUploadTemp.c_str());
      } else {
        voiceUploadComplete = true;
      }
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    if (voiceUploadFile) voiceUploadFile.close();
    LittleFS.remove(voiceUploadTemp.c_str());
    voiceUploadFailed = true;
    voiceUploadError = "Upload was aborted.";
  }
}
static void handleVoiceUploadResult() {
  if (!requireAuth()) return;
  if (!sameOriginIfProvided()) {
    sendMessage(403, false, "Cross-origin upload rejected.");
    voiceUploadStarted = false; voiceUploadComplete = false; voiceUploadFailed = false;
    voiceUploadBytes = 0; voiceUploadSlot = ""; voiceUploadError = "";
    return;
  }
  if (!voiceUploadStarted || !voiceUploadComplete || voiceUploadFailed) {
    String error = voiceUploadError.length() ? voiceUploadError : "No complete MP3 file was received.";
    sendMessage(400, false, error);
  } else {
    sendMessage(200, true, String("Saved MP3 to slot '") + voiceUploadSlot + "'.");
  }
  voiceUploadStarted = false;
  voiceUploadComplete = false;
  voiceUploadFailed = false;
  voiceUploadBytes = 0;
  voiceUploadSlot = "";
  voiceUploadError = "";
}
static void handleApiWiFiStatus() {
  if (!requireAuth()) return;
  StaticJsonDocument<512> doc;
  doc["connected"] = WiFi.status() == WL_CONNECTED;
  doc["ssid"] = WiFi.status() == WL_CONNECTED ? WiFi.SSID() : "";
  doc["ip"] = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "";
  doc["rssi"] = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
  doc["apIp"] = WiFi.softAPIP().toString();
  String out; serializeJson(doc, out); sendJson(200, out);
}
static void startWebServer() {
  const char *requestHeaders[] = {"Origin", "Content-Type"};
  web.collectHeaders(requestHeaders, 2);
  web.on("/", HTTP_GET, handleRoot);
  web.on("/api/status", HTTP_GET, handleApiStatus);
  web.on("/api/settings", HTTP_GET, handleApiSettingsGet);
  web.on("/api/settings", HTTP_POST, handleApiSettingsPost);
  web.on("/api/command", HTTP_POST, handleApiCommand);
  web.on("/api/calibrate", HTTP_POST, handleApiCalibrate);
  web.on("/api/wifi", HTTP_POST, handleApiWifi);
  web.on("/api/security", HTTP_POST, handleApiSecurity);
  web.on("/api/wifi/status", HTTP_GET, handleApiWiFiStatus);
  web.on("/api/batches", HTTP_GET, handleApiBatchesGet);
  web.on("/api/batches", HTTP_POST, handleApiBatchesPost);
  web.on("/api/batches/delete", HTTP_POST, handleApiBatchDelete);
  web.on("/api/voice/list", HTTP_GET, handleApiVoiceList);
  web.on("/api/voice/delete", HTTP_POST, handleApiVoiceDelete);
  web.on("/api/voice/upload", HTTP_POST, handleVoiceUploadResult, handleVoiceUploadData);
  web.onNotFound([]() {
    if (!requireAuth()) return;
    sendMessage(404, false, "Not found.");
  });
  web.begin();
  Serial.println(F("[WEB] Protected local dashboard started on port 80."));
}
static void startWiFi() {
  WiFi.persistent(false);
  WiFi.setSleep(false);
#if HYDRO_AP_STA_MODE
  WiFi.mode(WIFI_AP_STA);
#else
  WiFi.mode(WIFI_AP);
#endif
  bool apOk = WiFi.softAP(cfg.apSsid, cfg.apPass);
  Serial.printf("[AP] %s SSID:%s IP:%s\n", apOk ? "started" : "FAILED", cfg.apSsid, WiFi.softAPIP().toString().c_str());
  if (strlen(cfg.wifiSsid) > 0) {
    WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
    lastWifiRetryMs = millis();
    configTzTime(LOCAL_TZ, "pool.ntp.org", "time.nist.gov");
    setenv("TZ", LOCAL_TZ, 1); tzset();
    lastNtpSetupMs = millis();
  } else {
    Serial.println(F("[WiFi] No router configured; use local AP."));
  }
}
static void tickWiFi() {
  if (wifiRestartAtMs && deadlineReached(millis(), wifiRestartAtMs)) {
    wifiRestartAtMs = 0;
    WiFi.softAPdisconnect(true);
    WiFi.softAP(cfg.apSsid, cfg.apPass);
    Serial.printf("[AP] restarted SSID:%s IP:%s\n", cfg.apSsid, WiFi.softAPIP().toString().c_str());
  }
  if (strlen(cfg.wifiSsid) && WiFi.status() != WL_CONNECTED && elapsedAtLeast(millis(), lastWifiRetryMs, 30000UL)) {
    lastWifiRetryMs = millis();
    WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
  }
  if (WiFi.status() == WL_CONNECTED &&
      (lastNtpSetupMs == 0 || elapsedAtLeast(millis(), lastNtpSetupMs, 6UL * 60UL * 60UL * 1000UL))) {
    configTzTime(LOCAL_TZ, "pool.ntp.org", "time.nist.gov");
    setenv("TZ", LOCAL_TZ, 1); tzset();
    lastNtpSetupMs = millis();
  }
  if (rtcDetected && WiFi.status() == WL_CONNECTED &&
      (lastRtcSyncMs == 0 || elapsedAtLeast(millis(), lastRtcSyncMs, 60UL * 60UL * 1000UL)) &&
      elapsedAtLeast(millis(), lastRtcSyncAttemptMs, 30000UL)) {
    lastRtcSyncAttemptMs = millis();
    time_t utc = time(nullptr);
    if (utc > 1700000000) {
      struct tm local;
      if (localtime_r(&utc, &local) && ds3231WriteLocal(local)) lastRtcSyncMs = millis();
    }
  }
}
// ------------------------------ LCD status ----------------------------------
static void tickLCD() {
  if (!lcdDetected || elapsedAtLeast(millis(), lastLcdUpdateMs, 1000UL) == false) return;
  lastLcdUpdateMs = millis();
  char line[32];
  if (cfg.simMode) {
    snprintf(line, sizeof(line), "SIM pH%.2f EC%.2f", cfg.simPH, cfg.simEC);
    lcd.printRow(0, String(line));
  } else {
    if (sensors.phValid && sensors.ecValid) snprintf(line, sizeof(line), "pH%.2f EC%.2f", sensors.ph, sensors.ec);
    else snprintf(line, sizeof(line), "pH--.-- EC--.--");
    lcd.printRow(0, String(line));
  }
  if (sensors.tempValid && sensors.humidityValid) snprintf(line, sizeof(line), "T%4.1fC H%2.0f%%", sensors.tempC, sensors.humidityPct);
  else snprintf(line, sizeof(line), "Climate sensor --");
  lcd.printRow(1, String(line));
  String status = emergencyStopLatched ? "*** E-STOP ***" : String(stageText(stage));
  lcd.printRow(2, status);
  String io = String("A1:") + (sensors.ads1Ok ? "OK" : "--") + " A2:" + (sensors.ads2Ok ? "OK" : "--") +
              " V:" + (valveTestRoute ? "TEST" : "MAIN");
  lcd.printRow(3, io);
}
// ------------------------------ Serial log ----------------------------------
static void tickSerialTelemetry() {
  if (!elapsedAtLeast(millis(), lastStatusLogMs, STATUS_LOG_MS)) return;
  lastStatusLogMs = millis();
  Serial.printf("[STAT] mode=%s state=%s ADS1=%d ADS2=%d pH=",
                cfg.simMode ? "SIM" : "REAL", currentStateText().c_str(), sensors.ads1Ok, sensors.ads2Ok);
  if (sensors.phValid) Serial.printf("%.2f", sensors.ph); else Serial.print("--");
  Serial.print(" EC=");
  if (sensors.ecValid) Serial.printf("%.2f/%.0fppm", sensors.ec, sensors.tdsPpm); else Serial.print("--");
  Serial.print(" T="); if (sensors.tempValid) Serial.printf("%.1fC", sensors.tempC); else Serial.print("--");
  Serial.print(" RH="); if (sensors.humidityValid) Serial.printf("%.0f%%", sensors.humidityPct); else Serial.print("--");
  Serial.printf(" EStop=%d valveTest=%d\n", emergencyStopLatched, valveTestRoute);
}
// --------------------------------- Setup ------------------------------------
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println(F("============================================"));
  Serial.println(FW_VERSION);
  Serial.println(F("SAFETY: simulation ON, dosing OFF, relays OFF"));
  Serial.println(F("============================================"));
  configureAllRelaysOff();
#if HYDRO_USE_PROBE_POWER_GATES
  digitalWrite(PIN_TDS_POWER_GATE, LOW); pinMode(PIN_TDS_POWER_GATE, OUTPUT); digitalWrite(PIN_TDS_POWER_GATE, LOW);
  digitalWrite(PIN_PH_POWER_GATE, LOW); pinMode(PIN_PH_POWER_GATE, OUTPUT); digitalWrite(PIN_PH_POWER_GATE, LOW);
#endif
  setenv("TZ", LOCAL_TZ, 1);
  tzset();
  preferences.begin("smarthydro", false);
  bool stopKeyExists = preferences.isKey("estop");
  if (!stopKeyExists) {
    emergencyStopLatched = false;
    emergencyStopPersisted = true;
  } else if (preferences.getType("estop") != PT_U8 || preferences.getUChar("estop", 0) > 1) {
    emergencyStopLatched = true;
    emergencyStopPersisted = preferences.putBool("estop", true) == 1;
    Serial.println(F("[SAFETY] Invalid persisted E-stop value; latching outputs OFF."));
  } else {
    emergencyStopLatched = preferences.getBool("estop", false);
    emergencyStopPersisted = true;
  }
  String storedConfig = preferences.getString("config", "");
  bool configLoaded = loadConfigFromJson(storedConfig);
  String configReason;
  bool configReset = false;
  if (!configLoaded) {
    Serial.println(F("[CONFIG] No valid saved JSON config; loading safe defaults."));
    loadDefaultConfig();
    configReset = true;
  } else if (!configValid(cfg, configReason)) {
    Serial.printf("[CONFIG] Invalid saved config (%s); loading safe defaults.\n", configReason.c_str());
    loadDefaultConfig();
    configReset = true;
  }
  if (configReset) saveConfig();
  setProbeGates(!cfg.simMode, !cfg.simMode);
  loadBatches();
  Serial.printf("[SECURITY] AP SSID: %s\n", cfg.apSsid);
  Serial.printf("[SECURITY] Admin user: %s\n", cfg.adminUser);
  if (configReset) {
    Serial.printf("[SECURITY] Initial AP password: %s\n", cfg.apPass);
    Serial.printf("[SECURITY] Initial admin password: %s\n", cfg.adminPass);
    Serial.println(F("[SECURITY] Save these credentials privately; they will not be printed again unless config is reset."));
  } else {
    Serial.println(F("[SECURITY] Saved passwords are not printed. Change credentials in the protected console if needed."));
  }
  recoverI2CBusIfStuck();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
  rtcDetected = i2cProbe(RTC_ADDR);
  sensors.rtcOk = rtcDetected;
  sensors.ads1Ok = adsAddressPresent(ADS1_ADDR);
  sensors.ads2Ok = adsAddressPresent(ADS2_ADDR);
  for (uint8_t i = 0; i < sizeof(LCD_ADDR_CANDIDATES); ++i) {
    if (i2cProbe(LCD_ADDR_CANDIDATES[i])) {
      lcdAddress = LCD_ADDR_CANDIDATES[i];
      lcdDetected = lcd.begin(lcdAddress);
      if (lcdDetected) break;
    }
  }
  sensors.lcdOk = lcdDetected;
  if (lcdDetected) {
    lcd.printRow(0, "SmartHydro Pro S3");
    lcd.printRow(1, "Starting safe mode");
    lcd.printRow(2, "SIM OUTPUTS OFF");
    lcd.printRow(3, cfg.deviceId);
  }
  bool fsWasInitialized = preferences.getBool("fsReady", false);
  sensors.fsOk = LittleFS.begin(!fsWasInitialized);
  if (sensors.fsOk) preferences.putBool("fsReady", true);
  if (sensors.fsOk && !LittleFS.exists("/voice")) LittleFS.mkdir("/voice");
  Serial.printf("[HW] ADS1=%d ADS2=%d LCD=%d RTC=%d FS=%d\n", sensors.ads1Ok, sensors.ads2Ok, lcdDetected, rtcDetected, sensors.fsOk);
#if HYDRO_ENABLE_MP3
  if (sensors.fsOk) {
    audioOutput = new AudioOutputI2S();
    if (audioOutput) {
      audioOutput->SetPinout(PIN_I2S_BCLK, PIN_I2S_LRC, PIN_I2S_DIN);
      audioOutput->SetGain(0.35f);
    }
  }
#endif
  startWiFi();
  startWebServer();
  reservoirCycleStartMs = millis();
  nextTestMs = millis() + AUTO_TEST_BOOT_DELAY_MS;
  lastSensorReadMs = 0;
  readSensorsNow();
  lastAction = "Boot complete; all relay outputs remain OFF until requested/scheduled.";
  if (emergencyStopLatched) {
    stateMessage = "EMERGENCY STOP LATCHED";
    lastAlert = emergencyStopPersisted
        ? "Emergency stop remained latched across restart. Inspect equipment, then clear stop."
        : "Emergency stop latched, but NVS persistence is unavailable; a reboot may clear it.";
  } else {
    stateMessage = cfg.simMode ? "SIMULATION — OUTPUTS INHIBITED" : "AUTO AI READY";
  }
  queueVoice("boot");
}
// ---------------------------------- Loop ------------------------------------
void loop() {
  web.handleClient();
  tickWiFi();
  tickAudio();
  if (elapsedAtLeast(millis(), lastSensorReadMs, (uint32_t)cfg.sensorIntervalSec * 1000UL)) {
    lastSensorReadMs = millis();
    readSensorsNow();
  }
  tickAutomation();
  tickManualValve();
  tickClimate();
  tickReservoirPump();
  checkCropMilestones();
  tickLCD();
  tickSerialTelemetry();
  delay(1);
}
