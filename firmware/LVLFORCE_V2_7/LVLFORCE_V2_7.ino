// =====================================================================
// LVLFORCE V2.7  -  BLUETOOTH EDITION (MPU6050 Only + Factory Lock & Failsafes)
// ESP32-C6 + MPU6050 High-Reliability Caravan & Ground Level Sensor
//
// FEATURES:
//   - BLE telemetry at 10 Hz (+9 dBm TX power, Pitch, Roll, Temp, Motion, Offsets)
//   - 14-byte atomic I2C burst reads + gyro-accel complementary fusion
//   - Hardware DLPF (10 Hz) + acceleration magnitude shock rejection
//   - Temp-drift alignment anchored to tare temperature + NVS wear protection
//   - 2-Layer Factory Dead-Level Lock (lvl_factory) + User Offset (lvlforce_v2)
//   - OTA rollback safety + MPU6050 WHO_AM_I check + 9-clock I2C bus recovery
//   - Wi-Fi service mode (AP: LVLFORCE_V2_7 / level1234, http://192.168.4.1)
//     with live readout, zeroing, and hardened OTA firmware updates (.bin upload)
//   - Thread-safe FreeRTOS queueing for NimBLE commands & flash storage + HW WDT
//
// LIBRARIES (Arduino IDE -> Library Manager)
//   - NimBLE-Arduino by h2zero (version 2.x)
// BOARD
//   - ESP32 Arduino core 3.x, board "ESP32C6 Dev Module",
//     USB CDC On Boot: Enabled, Partition: Minimal SPIFFS (1.9MB APP with OTA)
// =====================================================================

#include <Wire.h>
#include <math.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <NimBLEDevice.h>
#include <esp_task_wdt.h>
#if __has_include("esp_idf_version.h")
  #include "esp_idf_version.h"
#endif
#if __has_include("esp_pm.h")
  #include <esp_pm.h>
  #define HAVE_ESP_PM 1
#endif
#if __has_include("host/ble_gap.h")
  #include "host/ble_gap.h"
  #define HAVE_GAP_RSSI 1
#endif
#if __has_include("esp_ota_ops.h")
  #include "esp_ota_ops.h"
  #define HAVE_ESP_OTA_OPS 1
#endif

#define FW_VERSION "V2.7"

// ---------------- pins ----------------
#define SDA_PIN 4
#define SCL_PIN 5
#define MPU6050_ADDR 0x68
#define LED_PIN 8
#define LVL_BOOT_PIN 9            // BOOT button on ESP32-C6-Zero

// ---------------- caravan defaults (editable from app, stored in flash) -----
#define DEFAULT_JOCKEY_MM 0   // 0 = unset; requires one-time setup in app
#define DEFAULT_TRACK_MM  0   // 0 = unset; requires one-time setup in app

// ---------------- BLE UUIDs (V2: ASCII "LVL2" = 4c564c32) -------------
#define SVC_UUID    "20200000-5c1e-4b6a-9c1d-4c564c320000"
#define TELEM_UUID  "20200001-5c1e-4b6a-9c1d-4c564c320000"
#define CMD_UUID    "20200002-5c1e-4b6a-9c1d-4c564c320000"
#define CONFIG_UUID "20200003-5c1e-4b6a-9c1d-4c564c320000"
#define INFO_UUID   "20200004-5c1e-4b6a-9c1d-4c564c320000"
#define OTA_UUID    "20200005-5c1e-4b6a-9c1d-4c564c320000"

// ---------------- command opcodes ----------------
enum : uint8_t {
  CMD_TARE        = 0x01,
  CMD_TEMPCAL     = 0x02,   // + int16 LE, actual temp x10
  CMD_WIFI_MODE   = 0x03,
  CMD_REBOOT      = 0x04,
  CMD_CLEAR_ZERO  = 0x05,
  CMD_MOUNT_UP    = 0x06,   // detect which sensor axis points up (unit still)
  CMD_MOUNT_FWD   = 0x07,   // after front is raised: detect forward axis
  CMD_FACTORY_LOCK   = 0x10, // + "LVL2" (4 bytes): lock dead-level bench zero
  CMD_FACTORY_UNLOCK = 0x11, // + "UNLK" (4 bytes): unlock factory zero (bench only)
  CMD_RESTORE_OFFSETS = 0x12,// + i16 pitchOff*100, i16 rollOff*100 LE (phone backup restore)
  CMD_OTA_BEGIN   = 0x20,   // + u32le size, u32le crc32
  CMD_OTA_END     = 0x21,
  CMD_OTA_ABORT   = 0x22
};

const char* AP_SSID = "LVLFORCE_V2_7";
const char* AP_PASS = "level1234";
const unsigned long WIFI_IDLE_TIMEOUT_MS = 10UL * 60UL * 1000UL;
const unsigned long DIM_LOW_POWER_TIMEOUT_MS = 10UL * 60UL * 1000UL; // 10 min idle -> dim LED + safe low-power
const unsigned long LED_OFF_TIMEOUT_MS       = 30UL * 60UL * 1000UL; // 30 min idle -> LED fully OFF (still wakes on BLE/BOOT)
const unsigned long SAMPLE_INTERVAL_LP_MS    = 250;                  // 4 Hz low-power sampling (keeps MPU awake)
const unsigned long BLE_ADV_CHECK_MS         = 10000;                // verify advertising every 10 s
const uint8_t LED_BRIGHT_ACTIVE              = 40;
const uint8_t LED_BRIGHT_DIM                 = 6;

Preferences prefs;
Preferences factoryPrefs;
bool factoryLocked = false;
float factoryPitchOffset = 0.0f, factoryRollOffset = 0.0f;
uint8_t fMapFwd = 0, fMapRight = 2, fMapUp = 4;
uint8_t mapFwd = 0, mapRight = 2, mapUp = 4;
uint8_t lastWhoAmI = 0;
volatile uint8_t pendingFactoryOp = 0;
char serialCmdBuf[32];
uint8_t serialCmdLen = 0;

// =====================================================================
// SENSOR STATE
// =====================================================================
float pitchFiltered = 0, rollFiltered = 0;
float pitchOffset = 0, rollOffset = 0;
bool firstReading = true, sensorOk = false;

#define DEFAULT_TEMP_OFFSET_C -4.0f
const unsigned long TEMP_INTERVAL_MS = 1000;
const float TEMP_FILTER_ALPHA = 0.02f;
float tempFiltC = 0, tempOffsetC = DEFAULT_TEMP_OFFSET_C;
float tareTempC = 25.0f;
bool tempValid = false;
unsigned long lastTempMs = 0;

const float GYRO_BIAS_ALPHA = 0.01f, GYRO_MOTION_ALPHA = 0.15f;
float gyroSlow[3] = {0, 0, 0}, prevGyroDps[3] = {0, 0, 0}, gyroMotion = 0;
bool gyroInit = false;
uint8_t stillGyroCount = 0;

const unsigned long SAMPLE_INTERVAL_MS = 50;
const float FILTER_ALPHA_SLOW = 0.010f, FILTER_ALPHA_FAST = 0.060f;
const float SMALL_DIFF_DEG = 0.25f, BIG_DIFF_DEG = 1.50f;
unsigned long lastSampleUs = 0;

// Thread-safe 4-slot circular command queue processed inside loop()
struct PendingCommand {
  uint8_t op;
  uint8_t args[8];
  uint8_t len;
};
const uint8_t CMD_Q_SIZE = 4;
PendingCommand cmdQueue[CMD_Q_SIZE];
volatile uint8_t cmdHead = 0, cmdTail = 0;
portMUX_TYPE cmdMutex = portMUX_INITIALIZER_UNLOCKED;

void pushCmd(uint8_t op, const uint8_t* args, uint8_t len) {
  portENTER_CRITICAL(&cmdMutex);
  uint8_t next = (cmdHead + 1) % CMD_Q_SIZE;
  if (next != cmdTail) {
    cmdQueue[cmdHead].op = op;
    uint8_t n = (len > 8) ? 8 : len;
    cmdQueue[cmdHead].len = n;
    for (uint8_t i = 0; i < n; i++) cmdQueue[cmdHead].args[i] = args[i];
    cmdHead = next;
  }
  portEXIT_CRITICAL(&cmdMutex);
}

bool popCmd(PendingCommand& out) {
  bool ok = false;
  portENTER_CRITICAL(&cmdMutex);
  if (cmdTail != cmdHead) {
    out = cmdQueue[cmdTail];
    cmdTail = (cmdTail + 1) % CMD_Q_SIZE;
    ok = true;
  }
  portEXIT_CRITICAL(&cmdMutex);
  return ok;
}

float adaptiveAlpha(float diffDeg) {
  float d = fabsf(diffDeg);
  if (d <= SMALL_DIFF_DEG) return FILTER_ALPHA_SLOW;
  if (d >= BIG_DIFF_DEG) return FILTER_ALPHA_FAST;
  float t = (d - SMALL_DIFF_DEG) / (BIG_DIFF_DEG - SMALL_DIFF_DEG);
  return FILTER_ALPHA_SLOW + t * (FILTER_ALPHA_FAST - FILTER_ALPHA_SLOW);
}

const float ZERO_LOCK_ENGAGE_DEG = 0.08f, ZERO_LOCK_RELEASE_DEG = 0.14f;
bool pitchLocked = true, rollLocked = true;
float pitchCalOut = 0, rollCalOut = 0;

float applyZeroLock(float angleDeg, bool &locked) {
  float a = fabsf(angleDeg);
  if (locked) { if (a > ZERO_LOCK_RELEASE_DEG) locked = false; }
  else        { if (a < ZERO_LOCK_ENGAGE_DEG)  locked = true; }
  return locked ? 0.0f : angleDeg;
}

float pitchTempCoef = 0.0005f; // deg per °C deviation from tare temperature
float rollTempCoef  = 0.0005f;

bool isFactoryMapActive() {
  return factoryLocked && (mapFwd == fMapFwd && mapRight == fMapRight && mapUp == fMapUp);
}

void updateCalibratedAngles() {
  float baseP = isFactoryMapActive() ? factoryPitchOffset : 0.0f;
  float baseR = isFactoryMapActive() ? factoryRollOffset  : 0.0f;
  float tempDelta = tempValid ? ((tempFiltC + tempOffsetC) - tareTempC) : 0.0f;
  float correctedPitch = pitchFiltered - baseP - pitchOffset - (tempDelta * pitchTempCoef);
  float correctedRoll  = rollFiltered  - baseR - rollOffset  - (tempDelta * rollTempCoef);

  pitchCalOut = applyZeroLock(correctedPitch, pitchLocked);
  rollCalOut  = applyZeroLock(correctedRoll,  rollLocked);
}

// =====================================================================
// LED (GRB order for onboard WS2812 on GPIO8)
// =====================================================================
void ledRed()    { rgbLedWrite(LED_PIN, 0, 40, 0); }
void ledGreen()  { rgbLedWrite(LED_PIN, 40, 0, 0); }
void ledBlue()   { rgbLedWrite(LED_PIN, 0, 0, 40); }
void ledPurple() { rgbLedWrite(LED_PIN, 0, 40, 40); }
void ledOff()    { rgbLedWrite(LED_PIN, 0, 0, 0); }

uint8_t ledState = 255;
uint8_t ledActiveBr = LED_BRIGHT_ACTIVE;
uint8_t ledLastBr = 255;
unsigned long lastLedStepMs = 0;
unsigned long lastLedActivityMs = 0;
float prevLedPitch = 0, prevLedRoll = 0;
volatile bool userActivityFlag = false;
volatile bool telemSubscribed = false;
volatile bool bleAdvRestartNeeded = false;
volatile bool bleWakePending = false;

void writeLedColor(uint8_t st, uint8_t br) {
  switch (st) {
    case 0: rgbLedWrite(LED_PIN, 0, 0, 0); break;
    case 1: rgbLedWrite(LED_PIN, 0, br, 0); break;   // Red (GRB)
    case 2: rgbLedWrite(LED_PIN, br, 0, 0); break;   // Green (GRB)
    case 3: rgbLedWrite(LED_PIN, 0, 0, br); break;   // Blue
    case 4: rgbLedWrite(LED_PIN, 0, br, br); break;  // Purple
  }
}

void setLedState(uint8_t st) {
  uint8_t br = (st == 0) ? 0 : ledActiveBr;
  if (st == ledState && br == ledLastBr) return;
  ledState = st;
  ledLastBr = br;
  writeLedColor(st, br);
}

void updateLed(uint8_t st, unsigned long now, bool forceOff) {
  uint8_t target = forceOff ? 0 : (((now - lastLedActivityMs) >= DIM_LOW_POWER_TIMEOUT_MS) ? LED_BRIGHT_DIM : LED_BRIGHT_ACTIVE);
  if (now - lastLedStepMs >= 25) {
    lastLedStepMs = now;
    if (ledActiveBr < target) {
      int nxt = (int)ledActiveBr + 4;
      ledActiveBr = (uint8_t)((nxt > target) ? target : nxt);
    } else if (ledActiveBr > target) {
      int nxt = (int)ledActiveBr - 1;
      ledActiveBr = (uint8_t)((nxt < target) ? target : nxt);
    }
  }
  setLedState((ledActiveBr == 0) ? 0 : st);
}

// =====================================================================
// CONFIG / CALIBRATION STORAGE
// =====================================================================
uint16_t jockeyMm = DEFAULT_JOCKEY_MM;
uint16_t trackMm  = DEFAULT_TRACK_MM;

volatile bool orientDirty = false;
volatile bool configSaveDirty = false;

bool validMap(uint8_t f, uint8_t r, uint8_t u) {
  if (f > 5 || r > 5 || u > 5) return false;
  return (f >> 1) != (r >> 1) && (f >> 1) != (u >> 1) && (r >> 1) != (u >> 1);
}

void loadSettings() {
  pitchOffset = prefs.getFloat("p_off", 0.0f);
  rollOffset  = prefs.getFloat("r_off", 0.0f);
  if (!isfinite(pitchOffset)) pitchOffset = 0.0f;
  if (!isfinite(rollOffset))  rollOffset  = 0.0f;

  tempOffsetC = prefs.getFloat("t_off", DEFAULT_TEMP_OFFSET_C);
  if (!isfinite(tempOffsetC) || tempOffsetC < -50.0f || tempOffsetC > 50.0f) {
    tempOffsetC = DEFAULT_TEMP_OFFSET_C;
  }

  tareTempC = prefs.getFloat("t_tare", 25.0f);
  if (!isfinite(tareTempC) || tareTempC < -40.0f || tareTempC > 80.0f) {
    tareTempC = 25.0f;
  }

  jockeyMm = prefs.getUShort("jock", DEFAULT_JOCKEY_MM);
  trackMm  = prefs.getUShort("track", DEFAULT_TRACK_MM);
  if (jockeyMm != 0 && (jockeyMm < 500 || jockeyMm > 10000)) jockeyMm = 0;
  if (trackMm  != 0 && (trackMm  < 500 || trackMm  > 10000)) trackMm  = 0;

  uint8_t f = prefs.getUChar("mapF", 0);
  uint8_t r = prefs.getUChar("mapR", 2);
  uint8_t u = prefs.getUChar("mapU", 4);
  if (validMap(f, r, u)) { mapFwd = f; mapRight = r; mapUp = u; }
}

void loadFactoryCal() {
  factoryLocked = factoryPrefs.getBool("locked", false);
  if (!factoryLocked) {
    factoryPitchOffset = 0.0f;
    factoryRollOffset  = 0.0f;
    fMapFwd = mapFwd; fMapRight = mapRight; fMapUp = mapUp;
    return;
  }
  factoryPitchOffset = factoryPrefs.getFloat("f_p_off", 0.0f);
  factoryRollOffset  = factoryPrefs.getFloat("f_r_off", 0.0f);
  if (!isfinite(factoryPitchOffset)) factoryPitchOffset = 0.0f;
  if (!isfinite(factoryRollOffset))  factoryRollOffset  = 0.0f;
  uint8_t ff = factoryPrefs.getUChar("f_mapF", mapFwd);
  uint8_t fr = factoryPrefs.getUChar("f_mapR", mapRight);
  uint8_t fu = factoryPrefs.getUChar("f_mapU", mapUp);
  if (validMap(ff, fr, fu)) { fMapFwd = ff; fMapRight = fr; fMapUp = fu; }
  else { fMapFwd = mapFwd; fMapRight = mapRight; fMapUp = mapUp; }
}

void saveOffsets() {
  prefs.putFloat("p_off", pitchOffset);
  prefs.putFloat("r_off", rollOffset);
  prefs.putFloat("t_tare", tareTempC);
}

const int RAW_N = 40;
float rawP[RAW_N], rawR[RAW_N];
float rawAcc[RAW_N][3];
int rawIdx = 0, rawCount = 0;
volatile bool tarePending = false;

uint8_t doTare() {
  if (firstReading || !sensorOk) return 1;
  if (rawCount < RAW_N) return 3;
  float sp = 0, sr = 0, minP = 1e9f, maxP = -1e9f, minR = 1e9f, maxR = -1e9f;
  for (int i = 0; i < RAW_N; i++) {
    sp += rawP[i]; sr += rawR[i];
    minP = min(minP, rawP[i]); maxP = max(maxP, rawP[i]);
    minR = min(minR, rawR[i]); maxR = max(maxR, rawR[i]);
  }
  if (gyroMotion > 1.0f || (maxP - minP) > 0.8f || (maxR - minR) > 0.8f) return 3;
  float baseP = isFactoryMapActive() ? factoryPitchOffset : 0.0f;
  float baseR = isFactoryMapActive() ? factoryRollOffset  : 0.0f;
  pitchOffset = (sp / RAW_N) - baseP;
  rollOffset  = (sr / RAW_N) - baseR;
  if (tempValid) tareTempC = tempFiltC + tempOffsetC;
  pitchFiltered = baseP + pitchOffset;
  rollFiltered  = baseR + rollOffset;
  saveOffsets();
  pitchLocked = rollLocked = true;
  pitchCalOut = rollCalOut = 0.0f;
  return 0;
}

void updateBleInfoChar();

uint8_t doFactoryLock() {
  if (factoryLocked) return 6; // already locked
  if (firstReading || !sensorOk) return 1;
  if (rawCount < RAW_N) return 3;
  float sp = 0, sr = 0, minP = 1e9f, maxP = -1e9f, minR = 1e9f, maxR = -1e9f;
  for (int i = 0; i < RAW_N; i++) {
    sp += rawP[i]; sr += rawR[i];
    minP = min(minP, rawP[i]); maxP = max(maxP, rawP[i]);
    minR = min(minR, rawR[i]); maxR = max(maxR, rawR[i]);
  }
  if (gyroMotion > 1.0f || (maxP - minP) > 0.8f || (maxR - minR) > 0.8f) return 3;
  factoryPitchOffset = sp / RAW_N;
  factoryRollOffset  = sr / RAW_N;
  fMapFwd = mapFwd; fMapRight = mapRight; fMapUp = mapUp;
  factoryLocked = true;
  factoryPrefs.putFloat("f_p_off", factoryPitchOffset);
  factoryPrefs.putFloat("f_r_off", factoryRollOffset);
  factoryPrefs.putUChar("f_mapF", fMapFwd);
  factoryPrefs.putUChar("f_mapR", fMapRight);
  factoryPrefs.putUChar("f_mapU", fMapUp);
  factoryPrefs.putBool("locked", true);
  // Zero user offset so unit immediately reads 0.00 at bench dead level
  pitchOffset = rollOffset = 0.0f;
  if (tempValid) tareTempC = tempFiltC + tempOffsetC;
  saveOffsets();
  pitchLocked = rollLocked = true;
  pitchCalOut = rollCalOut = 0.0f;
  updateBleInfoChar();
  Serial.printf("FACTORY LOCKED: pitch=%.3f roll=%.3f map=%u/%u/%u\n", factoryPitchOffset, factoryRollOffset, fMapFwd, fMapRight, fMapUp);
  return 0;
}

uint8_t doFactoryUnlock() {
  factoryLocked = false;
  factoryPitchOffset = 0.0f;
  factoryRollOffset  = 0.0f;
  factoryPrefs.putBool("locked", false);
  factoryPrefs.putFloat("f_p_off", 0.0f);
  factoryPrefs.putFloat("f_r_off", 0.0f);
  pitchOffset = rollOffset = 0.0f;
  saveOffsets();
  updateBleInfoChar();
  Serial.println("FACTORY UNLOCKED");
  return 0;
}

// =====================================================================
// AUTOMATIC MOUNTING DETECTION
// =====================================================================
float mountBase[3];
bool mountHaveBase = false;
volatile uint8_t pendingMountOp = 0;

static bool avgAccel(float out[3]) {
  if (!sensorOk || rawCount < RAW_N || gyroMotion > 1.0f) return false;
  float mn[3], mx[3];
  for (int a = 0; a < 3; a++) { out[a] = 0; mn[a] = 1e9f; mx[a] = -1e9f; }
  for (int i = 0; i < RAW_N; i++)
    for (int a = 0; a < 3; a++) { float x = rawAcc[i][a]; out[a] += x; mn[a] = min(mn[a], x); mx[a] = max(mx[a], x); }
  for (int a = 0; a < 3; a++) { if (mx[a] - mn[a] > 1500.0f) return false; out[a] /= RAW_N; }
  return true;
}

static void codeToVec(uint8_t c, int v[3]) { v[0] = v[1] = v[2] = 0; v[c >> 1] = (c & 1) ? -1 : 1; }
static uint8_t vecToCode(const int v[3]) { for (int i = 0; i < 3; i++) if (v[i]) return (uint8_t)(i * 2 + (v[i] < 0 ? 1 : 0)); return 0; }

uint8_t doMountStep(uint8_t op, uint8_t* extra, uint8_t &extraLen) {
  extraLen = 0;
  float a[3];
  if (!avgAccel(a)) return 3;
  if (op == CMD_MOUNT_UP) {
    int ax = 0;
    for (int i = 1; i < 3; i++) if (fabsf(a[i]) > fabsf(a[ax])) ax = i;
    if (fabsf(a[ax]) < 13000.0f) return 4;
    for (int i = 0; i < 3; i++) mountBase[i] = a[i];
    mountHaveBase = true;
    extra[0] = (uint8_t)(ax * 2 + (a[ax] < 0 ? 1 : 0)); extraLen = 1;
    return 0;
  }
  if (!mountHaveBase) return 5;
  int up = 0;
  for (int i = 1; i < 3; i++) if (fabsf(mountBase[i]) > fabsf(mountBase[up])) up = i;
  uint8_t upCode = (uint8_t)(up * 2 + (mountBase[up] < 0 ? 1 : 0));
  float d[3];
  for (int i = 0; i < 3; i++) d[i] = a[i] - mountBase[i];
  int ax = (up == 0) ? 1 : 0;
  for (int i = 0; i < 3; i++) if (i != up && fabsf(d[i]) > fabsf(d[ax])) ax = i;
  if (fabsf(d[ax]) < 500.0f) return 4;
  uint8_t fwdCode = (uint8_t)(ax * 2 + (d[ax] < 0 ? 1 : 0));
  int u[3], f[3], l[3];
  codeToVec(upCode, u); codeToVec(fwdCode, f);
  l[0] = u[1] * f[2] - u[2] * f[1];
  l[1] = u[2] * f[0] - u[0] * f[2];
  l[2] = u[0] * f[1] - u[1] * f[0];
  uint8_t leftCode = vecToCode(l);
  if (!validMap(fwdCode, leftCode, upCode)) return 4;

  mapFwd = fwdCode; mapRight = leftCode; mapUp = upCode;
  prefs.putUChar("mapF", mapFwd);
  prefs.putUChar("mapR", mapRight);
  prefs.putUChar("mapU", mapUp);
  orientDirty = true; mountHaveBase = false;
  extra[0] = fwdCode; extra[1] = leftCode; extra[2] = upCode; extraLen = 3;
  return 0;
}

bool doTempCal(float actual) {
  if (!tempValid || actual < -40.0f || actual > 80.0f) return false;
  float prevTotal = tempFiltC + tempOffsetC;
  tempOffsetC = actual - tempFiltC;
  // Adjust tare reference temperature by the same calibration shift so existing zero stays aligned
  tareTempC += (actual - prevTotal);
  prefs.putFloat("t_off", tempOffsetC);
  prefs.putFloat("t_tare", tareTempC);
  return true;
}

// =====================================================================
// MPU6050 DRIVER (14-byte Burst + 10 Hz DLPF + Complementary Fusion)
// =====================================================================
void i2cBusRecover() {
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(SCL_PIN, LOW); delayMicroseconds(5);
    digitalWrite(SCL_PIN, HIGH); delayMicroseconds(5);
  }
  // Generate STOP condition
  pinMode(SDA_PIN, OUTPUT);
  digitalWrite(SDA_PIN, LOW); delayMicroseconds(5);
  digitalWrite(SCL_PIN, HIGH); delayMicroseconds(5);
  digitalWrite(SDA_PIN, HIGH); delayMicroseconds(5);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
}

bool mpuVerifyWhoAmI() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)1) != 1) return false;
  lastWhoAmI = Wire.read();
  if (lastWhoAmI == 0x68 || lastWhoAmI == 0x70 || lastWhoAmI == 0x71 || lastWhoAmI == 0x72) {
    if (lastWhoAmI != 0x68) Serial.printf("WARNING: MPU6050 WHO_AM_I=0x%02X (compatible variant)\n", lastWhoAmI);
    return true;
  }
  Serial.printf("ERROR: Unexpected WHO_AM_I=0x%02X\n", lastWhoAmI);
  return false;
}

bool mpuWake() {
  if (!mpuVerifyWhoAmI()) return false;
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;

  // Set Gyro Config: ±250 deg/s (0x1B = 0x00)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;

  // Set Accel Config: ±2g (0x1C = 0x00)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;

  // Set Low Pass Filter (DLPF): 10 Hz (0x1A = 0x05)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1A); Wire.write(0x05);
  return Wire.endTransmission() == 0;
}

void mpuSleep() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B); Wire.write(0x40); // SLEEP = 1 (~5 uA)
  Wire.endTransmission();
}

bool updateSensorBurst(unsigned long nowMs) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14) != 14) return false;

  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();

  int16_t ax = (int16_t)((b[0] << 8) | b[1]);
  int16_t ay = (int16_t)((b[2] << 8) | b[3]);
  int16_t az = (int16_t)((b[4] << 8) | b[5]);
  int16_t tr = (int16_t)((b[6] << 8) | b[7]);
  int16_t gxRaw = (int16_t)((b[8] << 8) | b[9]);
  int16_t gyRaw = (int16_t)((b[10] << 8) | b[11]);
  int16_t gzRaw = (int16_t)((b[12] << 8) | b[13]);

  // Temperature updated at 1 Hz using data already captured in the burst
  if (!tempValid || (nowMs - lastTempMs >= TEMP_INTERVAL_MS)) {
    lastTempMs = nowMs;
    float c = tr / 340.0f + 36.53f;
    if (!tempValid) { tempFiltC = c; tempValid = true; }
    else tempFiltC += TEMP_FILTER_ALPHA * (c - tempFiltC);
  }

  // Acceleration magnitude shock check (reject sudden bumps / footsteps)
  float accelMag = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
  bool shockDetected = fabsf(accelMag - 16384.0f) > 1500.0f;

  // Gyro bias tracking with automatic stillness re-lock (prevents stuck MOVING after moving at boot)
  float gDps[3] = { gxRaw / 131.0f, gyRaw / 131.0f, gzRaw / 131.0f };
  if (!gyroInit) {
    for (int i = 0; i < 3; i++) {
      gyroSlow[i] = gDps[i];
      prevGyroDps[i] = gDps[i];
    }
    gyroInit = true;
    stillGyroCount = 0;
  } else {
    bool steadySample = !shockDetected;
    for (int i = 0; i < 3; i++) {
      if (fabsf(gDps[i] - prevGyroDps[i]) > 1.5f) steadySample = false;
      prevGyroDps[i] = gDps[i];
    }
    if (steadySample) {
      if (stillGyroCount < 25) stillGyroCount++;
    } else {
      stillGyroCount = 0;
    }
  }
  // If gyro has been steady for ~1 s (20 samples @ 50 ms), snap bias back even if > 2.5 deg/s off
  bool relockBias = (stillGyroCount >= 20);
  float gCorr[3];
  float d2 = 0;
  for (int i = 0; i < 3; i++) {
    float v = gDps[i];
    if (relockBias) {
      gyroSlow[i] += 0.25f * (v - gyroSlow[i]);
    } else if (fabsf(v - gyroSlow[i]) < 2.5f) {
      gyroSlow[i] += GYRO_BIAS_ALPHA * (v - gyroSlow[i]);
    }
    gCorr[i] = v - gyroSlow[i];
    d2 += gCorr[i] * gCorr[i];
  }
  gyroMotion += GYRO_MOTION_ALPHA * (sqrtf(d2) - gyroMotion);

  // Elapsed sample interval in seconds for gyro prediction
  unsigned long nowUs = micros();
  float dt = (lastSampleUs == 0) ? (SAMPLE_INTERVAL_MS * 0.001f) : ((nowUs - lastSampleUs) * 1e-6f);
  lastSampleUs = nowUs;
  if (dt < 0.001f || dt > 0.2f) dt = SAMPLE_INTERVAL_MS * 0.001f;

  // Map both accel and bias-corrected gyro into van coordinates
  float va[3] = { (float)ax, (float)ay, (float)az };
  float fx = va[mapFwd   >> 1] * ((mapFwd   & 1) ? -1.0f : 1.0f);
  float fy = va[mapRight >> 1] * ((mapRight & 1) ? -1.0f : 1.0f);
  float fz = va[mapUp    >> 1] * ((mapUp    & 1) ? -1.0f : 1.0f);

  float gx_van = gCorr[mapFwd   >> 1] * ((mapFwd   & 1) ? -1.0f : 1.0f);
  float gy_van = gCorr[mapRight >> 1] * ((mapRight & 1) ? -1.0f : 1.0f);

  float pitch = atan2f(-fx, sqrtf(fy * fy + fz * fz)) * 180.0f / PI;
  float roll  = atan2f(fy, fz) * 180.0f / PI;

  rawP[rawIdx] = pitch; rawR[rawIdx] = roll;
  rawAcc[rawIdx][0] = va[0]; rawAcc[rawIdx][1] = va[1]; rawAcc[rawIdx][2] = va[2];
  rawIdx = (rawIdx + 1) % RAW_N;
  if (rawCount < RAW_N) rawCount++;

  if (firstReading) {
    pitchFiltered = pitch;
    rollFiltered  = roll;
    firstReading = false;
  } else {
    float pitchPred = pitchFiltered + gy_van * dt;
    float rollPred  = rollFiltered  + gx_van * dt;
    float pA = shockDetected ? FILTER_ALPHA_SLOW : adaptiveAlpha(pitch - pitchPred);
    float rA = shockDetected ? FILTER_ALPHA_SLOW : adaptiveAlpha(roll  - rollPred);
    pitchFiltered = (1.0f - pA) * pitchPred + pA * pitch;
    rollFiltered  = (1.0f - rA) * rollPred  + rA * roll;
  }
  return true;
}

// =====================================================================
// TELEMETRY PACKET (17 bytes, little-endian)
// =====================================================================
static inline void put16(uint8_t* b, int i, int16_t v) { b[i] = v & 0xFF; b[i + 1] = (v >> 8) & 0xFF; }
static inline int16_t clamp16(float v) { return (int16_t)constrain((long)lroundf(v), -32768L, 32767L); }

uint16_t telemSeq = 0;
uint16_t bleConnHandle = 0;
int8_t bleRssi = 0;
unsigned long lastRssiMs = 0;
unsigned long bleConnectMs = 0;
bool connParamsUpdated = false;

void buildTelemetry(uint8_t* b) {
  uint8_t flags = 0;
  if (sensorOk)    flags |= 0x01;
  if (tempValid)   flags |= 0x02;
  if (pitchLocked) flags |= 0x04;
  if (rollLocked)  flags |= 0x08;

  b[0] = 1; b[1] = flags;
  put16(b, 2, clamp16(pitchCalOut * 100.0f));
  put16(b, 4, clamp16(rollCalOut * 100.0f));
  put16(b, 6, tempValid ? clamp16((tempFiltC + tempOffsetC) * 10.0f) : -990);
  put16(b, 8, (int16_t)constrain((long)lroundf(gyroMotion * 100.0f), 0L, 32767L));
  put16(b, 10, clamp16(pitchOffset * 100.0f));
  put16(b, 12, clamp16(rollOffset * 100.0f));
  put16(b, 14, (int16_t)telemSeq++);
  b[16] = (uint8_t)bleRssi;
}

// =====================================================================
// MODE CONTROL (Rollover-Safe)
// =====================================================================
bool wifiModeActive = false;
volatile bool reqWifiMode = false, reqReboot = false;
unsigned long actionReqMs = 0;

void scheduleAction(bool wifi) {
  if (wifi) reqWifiMode = true; else reqReboot = true;
  actionReqMs = millis();
}

// =====================================================================
// BLE
// =====================================================================
NimBLEServer* bleServer = nullptr;
NimBLECharacteristic *chTelem, *chCmd, *chConfig, *chInfo, *chOta;
volatile bool bleConnected = false;
volatile bool bleJustDisconnected = false;
bool replyPending = false;
uint8_t replyBuf[6];
uint8_t replyLen = 2;
char bleName[24];

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    bleConnected = true;
    bleConnHandle = info.getConnHandle();
    bleRssi = 0;
    bleConnectMs = millis();
    connParamsUpdated = false;
    bleAdvRestartNeeded = false;
    bleWakePending = true;
    userActivityFlag = true;
    Serial.printf("BLE connected (handle %u)\n", info.getConnHandle());
  }
  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& info, int reason) override {
    bleConnected = false;
    telemSubscribed = false;
    connParamsUpdated = false;
    bleJustDisconnected = true;
    bleAdvRestartNeeded = true;
    userActivityFlag = true;
    Serial.printf("BLE disconnected, reason 0x%02X\n", reason);
  }
};

void queueReplyEx(uint8_t op, uint8_t status, const uint8_t* extra, uint8_t n) {
  replyBuf[0] = op; replyBuf[1] = status;
  for (uint8_t i = 0; i < n && i < 4; i++) replyBuf[2 + i] = extra[i];
  replyLen = 2 + (n > 4 ? 4 : n);
  replyPending = true;
}
void queueReply(uint8_t op, uint8_t status) { queueReplyEx(op, status, nullptr, 0); }


// ---------------- BLE OTA RECEIVER (Ring-buffered, CRC32-verified) -----
static const size_t BLE_OTA_RING_SZ = 8192;
uint8_t bleOtaRing[BLE_OTA_RING_SZ];
volatile size_t bleOtaHead = 0, bleOtaTail = 0;
portMUX_TYPE bleOtaMux = portMUX_INITIALIZER_UNLOCKED;
bool bleOtaActive = false;
volatile bool bleOtaErr = false;
uint32_t bleOtaTotal = 0, bleOtaWritten = 0, bleOtaCrcExp = 0, bleOtaCrcRun = 0xFFFFFFFFUL, bleOtaNextAck = 0;
bool bleOtaReboot = false;
unsigned long bleOtaRebootMs = 0;

static uint32_t crc32Update(uint32_t crc, const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return crc;
}

static void bleOtaNotifyProgress(uint8_t status) {
  if (!chOta || !bleConnected) return;
  uint8_t p[6] = {
    0x01, status,
    (uint8_t)(bleOtaWritten & 0xFF),
    (uint8_t)((bleOtaWritten >> 8) & 0xFF),
    (uint8_t)((bleOtaWritten >> 16) & 0xFF),
    (uint8_t)((bleOtaWritten >> 24) & 0xFF)
  };
  chOta->setValue(p, 6);
  chOta->notify();
}

void bleOtaAbort() {
  if (bleOtaActive) {
    Update.abort();
    bleOtaActive = false;
  }
  portENTER_CRITICAL(&bleOtaMux);
  bleOtaHead = 0;
  bleOtaTail = 0;
  bleOtaErr = false;
  portEXIT_CRITICAL(&bleOtaMux);
}

uint8_t bleOtaBegin(const uint8_t* args, uint8_t len) {
  if (len < 8) return 2;
  uint32_t total = (uint32_t)args[0] | ((uint32_t)args[1] << 8) | ((uint32_t)args[2] << 16) | ((uint32_t)args[3] << 24);
  uint32_t crc   = (uint32_t)args[4] | ((uint32_t)args[5] << 8) | ((uint32_t)args[6] << 16) | ((uint32_t)args[7] << 24);
  if (total < 65536UL || total > 3145728UL) return 1;
  bleOtaAbort();
  if (!Update.begin(total)) return 1;
  bleOtaTotal = total;
  bleOtaCrcExp = crc;
  bleOtaCrcRun = 0xFFFFFFFFUL;
  bleOtaWritten = 0;
  bleOtaNextAck = 2048;
  bleOtaActive = true;
  return 0;
}

void bleOtaPump(bool flushAll) {
  if (!bleOtaActive) return;
  uint8_t tmp[512];
  for (int iter = 0; iter < (flushAll ? 32 : 8); iter++) {
    size_t avail = 0;
    portENTER_CRITICAL(&bleOtaMux);
    size_t h = bleOtaHead, t = bleOtaTail;
    while (t != h && avail < sizeof(tmp)) {
      tmp[avail++] = bleOtaRing[t];
      t = (t + 1) % BLE_OTA_RING_SZ;
    }
    bleOtaTail = t;
    portEXIT_CRITICAL(&bleOtaMux);
    if (avail == 0) break;
    esp_task_wdt_reset();
    if (Update.write(tmp, avail) != avail) {
      bleOtaErr = true;
      break;
    }
    bleOtaCrcRun = crc32Update(bleOtaCrcRun, tmp, avail);
    bleOtaWritten += (uint32_t)avail;
  }
  if (bleOtaErr) {
    bleOtaNotifyProgress(1);
    bleOtaAbort();
    return;
  }
  if (bleOtaWritten >= bleOtaNextAck || bleOtaWritten >= bleOtaTotal) {
    bleOtaNotifyProgress(0);
    while (bleOtaNextAck <= bleOtaWritten) bleOtaNextAck += 2048;
  }
}

uint8_t bleOtaFinish() {
  if (!bleOtaActive) return 1;
  bleOtaPump(true);
  uint32_t finalCrc = bleOtaCrcRun ^ 0xFFFFFFFFUL;
  if (bleOtaErr || bleOtaWritten != bleOtaTotal || finalCrc != bleOtaCrcExp || !Update.end(true)) {
    bleOtaAbort();
    return 1;
  }
  bleOtaActive = false;
  bleOtaReboot = true;
  bleOtaRebootMs = millis();
  return 0;
}

class OtaCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    if (!bleOtaActive || bleOtaErr) return;
    NimBLEAttValue v = c->getValue();
    size_t n = v.length();
    if (!n) return;
    const uint8_t* d = v.data();
    userActivityFlag = true;
    portENTER_CRITICAL(&bleOtaMux);
    size_t h = bleOtaHead, t = bleOtaTail;
    for (size_t i = 0; i < n; i++) {
      size_t nxt = (h + 1) % BLE_OTA_RING_SZ;
      if (nxt == t) { bleOtaErr = true; break; }
      bleOtaRing[h] = d[i];
      h = nxt;
    }
    bleOtaHead = h;
    portEXIT_CRITICAL(&bleOtaMux);
  }
};

class CmdCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    NimBLEAttValue v = c->getValue();
    if (v.length() < 1) return;
    const uint8_t* d = v.data();
    uint8_t op = d[0];
    uint8_t argLen = (v.length() > 1) ? (uint8_t)(v.length() - 1) : 0;
    userActivityFlag = true;
    pushCmd(op, d + 1, argLen);
  }
};

void updateConfigValue() {
  uint8_t b[7] = { (uint8_t)(jockeyMm & 0xFF), (uint8_t)(jockeyMm >> 8),
                   (uint8_t)(trackMm & 0xFF),  (uint8_t)(trackMm >> 8),
                   mapFwd, mapRight, mapUp };
  chConfig->setValue(b, 7);
}

class ConfigCb : public NimBLECharacteristicCallbacks {
  void onRead(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    userActivityFlag = true;
  }
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    NimBLEAttValue v = c->getValue();
    if (v.length() < 4) return;
    const uint8_t* d = v.data();
    uint16_t j = d[0] | (d[1] << 8), t = d[2] | (d[3] << 8);
    if (j < 500 || j > 10000 || t < 500 || t > 10000) { updateConfigValue(); return; }

    userActivityFlag = true;
    bool changed = false;
    if (j != jockeyMm || t != trackMm) {
      jockeyMm = j; trackMm = t;
      changed = true;
    }
    if (v.length() >= 7 && validMap(d[4], d[5], d[6]) &&
        (d[4] != mapFwd || d[5] != mapRight || d[6] != mapUp)) {
      mapFwd = d[4]; mapRight = d[5]; mapUp = d[6];
      changed = true;
      orientDirty = true;
    }
    if (changed) configSaveDirty = true;
    updateConfigValue();
  }
};

void updateBleInfoChar() {
  if (!chInfo) return;
  char info[128];
  snprintf(info, sizeof(info), "fw=%s;hw=c6-mpu6050-v2.7;name=%s;flk=%u;fp=%.2f;fr=%.2f;who=%02X",
           FW_VERSION, bleName, factoryLocked ? 1 : 0, factoryPitchOffset, factoryRollOffset, lastWhoAmI);
  chInfo->setValue((const uint8_t*)info, strlen(info));
}

class TelemCb : public NimBLECharacteristicCallbacks {
  void onRead(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    userActivityFlag = true;
  }
  void onSubscribe(NimBLECharacteristic* c, NimBLEConnInfo& info, uint16_t subValue) override {
    telemSubscribed = (subValue != 0);
    if (telemSubscribed) bleWakePending = true;
    userActivityFlag = true;
  }
};

class ActivityReadCb : public NimBLECharacteristicCallbacks {
  void onRead(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    userActivityFlag = true;
  }
};

void startBleAdvertising(uint16_t minItvl, uint16_t maxItvl) {
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  if (!adv) return;
  if (adv->isAdvertising()) adv->stop();
  NimBLEAdvertisementData advData, scanData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.addServiceUUID(SVC_UUID);
  scanData.setName(bleName);
  adv->setAdvertisementData(advData);
  adv->setScanResponseData(scanData);
  adv->setMinInterval(minItvl);
  adv->setMaxInterval(maxItvl);
  if (!adv->start()) {
    Serial.println("BLE adv restart failed, retrying next tick");
    bleAdvRestartNeeded = true;
  } else {
    bleAdvRestartNeeded = false;
  }
}

void startBle() {
  uint64_t mac = ESP.getEfuseMac();
  snprintf(bleName, sizeof(bleName), "LVLFORCE-V2-%02X%02X",
           (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));

  NimBLEDevice::init(bleName);
  NimBLEDevice::setMTU(247);
  NimBLEDevice::setPower(9);                 // +9 dBm max BLE TX power for robust range

  bleServer = NimBLEDevice::createServer();
  bleServer->setCallbacks(new ServerCb());

  NimBLEService* svc = bleServer->createService(SVC_UUID);
  chTelem  = svc->createCharacteristic(TELEM_UUID,  NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  chCmd    = svc->createCharacteristic(CMD_UUID,    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY);
  chConfig = svc->createCharacteristic(CONFIG_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE);
  chInfo   = svc->createCharacteristic(INFO_UUID,   NIMBLE_PROPERTY::READ);
  chOta    = svc->createCharacteristic(OTA_UUID,    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::NOTIFY);
  chTelem->setCallbacks(new TelemCb());
  chOta->setCallbacks(new OtaCb());
  chCmd->setCallbacks(new CmdCb());
  chConfig->setCallbacks(new ConfigCb());
  chInfo->setCallbacks(new ActivityReadCb());

  updateBleInfoChar();
  updateConfigValue();
  uint8_t t[17]; buildTelemetry(t); telemSeq = 0; chTelem->setValue(t, 17);

  // NimBLE-Arduino 2.x starts services automatically when advertising starts.

  startBleAdvertising(160, 240); // 100-150 ms active beacon

  Serial.printf("BLE advertising as %s (+9 dBm)\n", bleName);
}

unsigned long lastTelemMs = 0;

void bleLoop(unsigned long now) {
  if (bleConnected && !connParamsUpdated && (now - bleConnectMs >= 2500)) {
    connParamsUpdated = true;
    if (bleServer) bleServer->updateConnParams(bleConnHandle, 12, 24, 0, 400);
  }
  if (bleOtaActive) bleOtaPump(false);
  unsigned long telemPeriod = telemSubscribed ? 100UL : 500UL;
  if (bleConnected && !bleOtaActive && now - lastTelemMs >= telemPeriod) {
    lastTelemMs = now;
    if (now - lastRssiMs >= 1000) {
      lastRssiMs = now;
#ifdef HAVE_GAP_RSSI
      int8_t r = 0;
      if (ble_gap_conn_rssi(bleConnHandle, &r) == 0) bleRssi = r;
#endif
    }
    uint8_t t[17]; buildTelemetry(t);
    chTelem->setValue(t, 17);
    if (telemSubscribed) chTelem->notify();
  }
  if (replyPending) {
    replyPending = false;
    chCmd->setValue(replyBuf, replyLen);
    chCmd->notify();
  }
}

// =====================================================================
// WI-FI SERVICE MODE
// =====================================================================
WebServer web(80);
unsigned long lastWebActivityMs = 0;
bool otaActive = false;
bool otaSuccess = false;

const char WIFI_PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>LVLFORCE V2 service</title>
<style>body{font-family:sans-serif;background:#05080c;color:#e5f6ff;margin:0;padding:18px;max-width:520px}
h1{color:#18eaff;font-size:20px}.v{font-size:44px;margin:6px 0}small{color:#8da8b8}
button,input[type=submit]{background:#087db5;color:#fff;border:0;padding:12px 18px;margin:6px 6px 6px 0;font-size:16px;border-radius:6px}
form{margin-top:22px;padding-top:14px;border-top:1px solid #344653}</style></head><body>
<h1>LVLFORCE V2.7 service mode</h1>
<small>Front / rear</small><div class="v" id="p">--</div>
<small>Left / right</small><div class="v" id="r">--</div>
<small id="t"></small><br>
<button onclick="fetch('/tare',{method:'POST'}).then(r=>{if(r.ok)alert('Zero saved');else alert('Tare refused - is unit still?');})">Set zero</button>
<button onclick="fetch('/exit',{method:'POST'}).then(()=>document.body.innerHTML='<h1>Returning to Bluetooth mode...</h1>')">Back to Bluetooth</button>
<form method="POST" action="/update" enctype="multipart/form-data">
<small>Firmware update (.bin)</small><br><input type="file" name="fw" accept=".bin"><br>
<input type="submit" value="Upload and install"></form>
<script>setInterval(()=>fetch('/data').then(x=>x.json()).then(d=>{
p.textContent=d.pitch.toFixed(2)+'\u00B0';r.textContent=d.roll.toFixed(2)+'\u00B0';
t.textContent='Temp '+(d.temp>-90?d.temp.toFixed(1)+' C':'--')+'  |  fw '+d.fw}).catch(()=>{}),500);</script>
</body></html>)rawliteral";

void startWifiMode() {
  wifiModeActive = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  web.on("/", HTTP_GET, []() { lastWebActivityMs = millis(); web.send_P(200, "text/html", WIFI_PAGE); });
  web.on("/data", HTTP_GET, []() {
    lastWebActivityMs = millis();
    char j[160];
    snprintf(j, sizeof(j), "{\"pitch\":%.2f,\"roll\":%.2f,\"temp\":%.1f,\"fw\":\"%s\"}",
             pitchCalOut, rollCalOut, tempValid ? (tempFiltC + tempOffsetC) : -99.0f, FW_VERSION);
    web.send(200, "application/json", j);
  });
  web.on("/tare", HTTP_POST, []() {
    lastWebActivityMs = millis();
    web.send(doTare() == 0 ? 200 : 503, "application/json", "{}");
  });
  web.on("/exit", HTTP_POST, []() { web.send(200, "application/json", "{}"); scheduleAction(false); });
  web.on("/update", HTTP_POST,
    []() {
      web.sendHeader("Connection", "close");
      if (!otaSuccess || Update.hasError()) {
        String msg = String("UPDATE FAILED: ") + (Update.hasError() ? Update.errorString() : "no valid firmware uploaded");
        Serial.println(msg);
        web.send(400, "text/plain", msg);
      } else {
        web.send(200, "text/plain", "UPDATE OK - restarting");
        scheduleAction(false);
      }
    },
    []() {
      lastWebActivityMs = millis();
      esp_task_wdt_reset();
      HTTPUpload& up = web.upload();
      if (up.status == UPLOAD_FILE_START) {
        Serial.printf("OTA start: %s\n", up.filename.c_str());
        otaActive = false;
        otaSuccess = false;
        if (up.filename.length() > 0 && Update.begin(UPDATE_SIZE_UNKNOWN)) {
          otaActive = true;
        } else {
          Update.printError(Serial);
        }
      } else if (up.status == UPLOAD_FILE_WRITE && otaActive) {
        if (Update.write(up.buf, up.currentSize) != up.currentSize) {
          Update.printError(Serial);
          Update.abort();
          otaActive = false;
        }
      } else if (up.status == UPLOAD_FILE_END) {
        if (otaActive) {
          if (up.totalSize == 0) {
            Update.abort();
          } else if (!Update.end(true)) {
            Update.printError(Serial);
          } else {
            otaSuccess = true;
            Serial.printf("OTA done: %u bytes\n", (unsigned)up.totalSize);
          }
          otaActive = false;
        }
      } else if (up.status == UPLOAD_FILE_ABORTED && otaActive) {
        Update.abort();
        otaActive = false;
      }
    });
  web.begin();
  lastWebActivityMs = millis();
  Serial.printf("WIFI SERVICE MODE: join '%s', open http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

// =====================================================================
// WATCHDOG + SETUP / LOOP
// =====================================================================
void initWatchdog() {
#if defined(ESP_IDF_VERSION_MAJOR) && ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdtCfg = { 10000, 0, true };
  esp_err_t err = esp_task_wdt_init(&wdtCfg);
  if (err == ESP_ERR_INVALID_STATE) {
    esp_task_wdt_reconfigure(&wdtCfg);
  }
#else
  esp_task_wdt_init(10, true);
#endif
  esp_task_wdt_add(NULL);
}

unsigned long lastSampleMs = 0, lastMpuRetryMs = 0, bootHeldSince = 0, lastActiveMs = 0, lastAdvCheckMs = 0;
bool lowPowerActive = false;
bool ledOffActive = false;

void enterLowPowerMode() {
  if (lowPowerActive) return;
  lowPowerActive = true;
  if (!bleConnected && !wifiModeActive) {
    startBleAdvertising(320, 400); // 200-250 ms safe low-power beacon
  }
  if (!wifiModeActive && !bleOtaActive) {
    setCpuFrequencyMhz(80); // safe without automatic light sleep
  }
  Serial.println("10-min idle: LED dimmed + safe low-power mode (BLE stays awake)");
}

void exitLowPowerMode(bool fromBleConnect) {
  bool wasLowPower = lowPowerActive || ledOffActive;
  lowPowerActive = false;
  ledOffActive = false;
  if (!wasLowPower) return;
  setCpuFrequencyMhz(160);
  if (!fromBleConnect && !bleConnected && !wifiModeActive) {
    startBleAdvertising(160, 240); // restore 100-150 ms active beacon
  }
  rawCount = 0; rawIdx = 0;
  lastSampleUs = micros();
  unsigned long now = millis();
  lastActiveMs = now;
  lastLedActivityMs = now;
  Serial.println("Woke to full active mode");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(LVL_BOOT_PIN, INPUT_PULLUP);
  ledBlue(); delay(600); ledOff();

  prefs.begin("lvlforce_v2", false);
  factoryPrefs.begin("lvl_factory", false);
  loadSettings();
  loadFactoryCal();

  i2cBusRecover();

  if (!mpuWake()) Serial.println("WARNING: MPU6050 not found (will keep retrying)");
  delay(100);
  lastSampleUs = micros();
  sensorOk = updateSensorBurst(millis());
  if (sensorOk) updateCalibratedAngles();

  Serial.printf("LVLFORCE V2.7 (%s)  jockey %u mm  track %u mm  factoryLock=%u (fp=%.2f fr=%.2f)\n",
                FW_VERSION, jockeyMm, trackMm, factoryLocked ? 1 : 0, factoryPitchOffset, factoryRollOffset);

  if (prefs.getBool("wifi_next", false)) {
    prefs.putBool("wifi_next", false);
    startWifiMode();
  } else {
    startBle();
    // Automatic light sleep intentionally disabled in V2.7 so BLE/USB/wake never hang.
  }
  lastSampleMs = millis();
  lastActiveMs = lastSampleMs;
  lastLedActivityMs = lastSampleMs;
  prevLedPitch = pitchCalOut;
  prevLedRoll = rollCalOut;
  initWatchdog();
#ifdef HAVE_ESP_OTA_OPS
  // Confirm OTA image is healthy so future bad flashes auto-rollback
  esp_ota_mark_app_valid_cancel_rollback();
#endif
}

void loop() {
  esp_task_wdt_reset();
  unsigned long now = millis();

  if (bleWakePending) {
    bleWakePending = false;
    exitLowPowerMode(true);
    lastActiveMs = now;
    lastLedActivityMs = now;
  }
  if (userActivityFlag) {
    userActivityFlag = false;
    exitLowPowerMode(bleConnected);
    lastActiveMs = now;
    lastLedActivityMs = now;
  }
  if (bleJustDisconnected) {
    bleJustDisconnected = false;
    if (bleOtaActive) bleOtaAbort();
    lastActiveMs = now;
    lastLedActivityMs = now;
  }
  if (bleOtaActive || wifiModeActive) {
    if (lowPowerActive || ledOffActive) exitLowPowerMode(false);
    lastActiveMs = now;
  } else if (bleConnected && telemSubscribed) {
    lastActiveMs = now;
  }
  if (wifiModeActive && (now - lastWebActivityMs < 5000)) {
    lastLedActivityMs = now;
  }

  // Safe advertising restart & 10 s watchdog (never runs inside NimBLE callback)
  if (!wifiModeActive && !bleConnected && !bleOtaActive) {
    if (bleAdvRestartNeeded) {
      bleAdvRestartNeeded = false;
      startBleAdvertising(lowPowerActive ? 320 : 160, lowPowerActive ? 400 : 240);
      lastAdvCheckMs = now;
    } else if (now - lastAdvCheckMs >= BLE_ADV_CHECK_MS) {
      lastAdvCheckMs = now;
      NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
      if (adv && !adv->isAdvertising()) {
        startBleAdvertising(lowPowerActive ? 320 : 160, lowPowerActive ? 400 : 240);
      }
    }
  }

  // 10-min dim + safe low-power, 30-min LED fully OFF (BLE stays connectable)
  if (!wifiModeActive && !bleOtaActive) {
    unsigned long idleMs = now - lastActiveMs;
    if (!lowPowerActive && idleMs >= DIM_LOW_POWER_TIMEOUT_MS) {
      enterLowPowerMode();
    }
    if (!ledOffActive && idleMs >= LED_OFF_TIMEOUT_MS) {
      ledOffActive = true;
      Serial.println("30-min idle: LED turned OFF (BLE still ready to wake)");
    }
  }

  // ---- persist any BLE config changes safely on loopTask ----
  if (configSaveDirty) {
    configSaveDirty = false;
    if (jockeyMm >= 500 && prefs.getUShort("jock", 0) != jockeyMm) prefs.putUShort("jock", jockeyMm);
    if (trackMm >= 500 && prefs.getUShort("track", 0) != trackMm) prefs.putUShort("track", trackMm);
    if (jockeyMm >= 500 && trackMm >= 500 && !prefs.getBool("dims_set", false)) prefs.putBool("dims_set", true);
    if (prefs.getUChar("mapF", 255) != mapFwd)   prefs.putUChar("mapF", mapFwd);
    if (prefs.getUChar("mapR", 255) != mapRight) prefs.putUChar("mapR", mapRight);
    if (prefs.getUChar("mapU", 255) != mapUp)    prefs.putUChar("mapU", mapUp);
  }

  // ---- process deferred BLE command queue safely on loopTask ----
  PendingCommand cmdToRun;
  while (popCmd(cmdToRun)) {
    uint8_t op = cmdToRun.op;
    uint8_t st = 0;
    bool defer = false;
    switch (op) {
      case CMD_TARE:       tarePending = true; defer = true; break;
      case CMD_TEMPCAL: {
        int16_t t10 = (cmdToRun.len >= 2) ? (int16_t)(cmdToRun.args[0] | (cmdToRun.args[1] << 8)) : 0;
        st = (cmdToRun.len >= 2 && doTempCal(t10 / 10.0f)) ? 0 : 1;
        break;
      }
      case CMD_CLEAR_ZERO: pitchOffset = rollOffset = 0; tareTempC = 25.0f; saveOffsets(); break;
      case CMD_MOUNT_UP:
      case CMD_MOUNT_FWD:  pendingMountOp = op; defer = true; break;
      case CMD_FACTORY_LOCK: {
        bool okKey = (cmdToRun.len >= 4 && cmdToRun.args[0] == 'L' && cmdToRun.args[1] == 'V' && cmdToRun.args[2] == 'L' && cmdToRun.args[3] == '2');
        if (!okKey) { st = 5; break; }
        pendingFactoryOp = CMD_FACTORY_LOCK; defer = true; break;
      }
      case CMD_FACTORY_UNLOCK: {
        bool okKey = (cmdToRun.len >= 4 && cmdToRun.args[0] == 'U' && cmdToRun.args[1] == 'N' && cmdToRun.args[2] == 'L' && cmdToRun.args[3] == 'K');
        if (!okKey) { st = 5; break; }
        pendingFactoryOp = CMD_FACTORY_UNLOCK; defer = true; break;
      }
      case CMD_RESTORE_OFFSETS: {
        if (cmdToRun.len < 4) { st = 1; break; }
        int16_t p100 = (int16_t)(cmdToRun.args[0] | (cmdToRun.args[1] << 8));
        int16_t r100 = (int16_t)(cmdToRun.args[2] | (cmdToRun.args[3] << 8));
        float np = p100 / 100.0f, nr = r100 / 100.0f;
        if (!isfinite(np) || !isfinite(nr) || fabsf(np) > 90.0f || fabsf(nr) > 90.0f) { st = 1; break; }
        orientDirty = false;
        pitchOffset = np; rollOffset = nr;
        if (tempValid) tareTempC = tempFiltC + tempOffsetC;
        saveOffsets();
        st = 0; break;
      }
      case CMD_WIFI_MODE:  scheduleAction(true); break;
      case CMD_REBOOT:     scheduleAction(false); break;
      case CMD_OTA_BEGIN:  st = bleOtaBegin(cmdToRun.args, cmdToRun.len); break;
      case CMD_OTA_END:    st = bleOtaFinish(); break;
      case CMD_OTA_ABORT:  bleOtaAbort(); st = 0; break;
      default: st = 0xFF;
    }
    if (!defer) queueReply(op, st);
  }

  // ---- sensors ----
  unsigned long sampInterval = lowPowerActive ? SAMPLE_INTERVAL_LP_MS : SAMPLE_INTERVAL_MS;
  if (!bleOtaActive && (now - lastSampleMs >= sampInterval)) {
    lastSampleMs = now;
    sensorOk = updateSensorBurst(now);
    if (sensorOk) {
      updateCalibratedAngles();
      if (!lowPowerActive && !ledOffActive && (gyroMotion > 0.6f || fabsf(pitchCalOut - prevLedPitch) > 0.25f || fabsf(rollCalOut - prevLedRoll) > 0.25f)) {
        lastLedActivityMs = now;
        prevLedPitch = pitchCalOut;
        prevLedRoll = rollCalOut;
      }
    } else if (now - lastMpuRetryMs >= 1000) {
      lastMpuRetryMs = now;
      i2cBusRecover();
      mpuWake();
    }
  }

  if (orientDirty) {
    orientDirty = false;
    pitchOffset = rollOffset = 0; tareTempC = 25.0f; saveOffsets();
    firstReading = true; rawCount = 0; rawIdx = 0;
    pitchLocked = rollLocked = true; pitchCalOut = rollCalOut = 0;
  }

  if (tarePending) {
    tarePending = false;
    queueReply(CMD_TARE, doTare());
  }

  if (pendingFactoryOp) {
    uint8_t fop = pendingFactoryOp; pendingFactoryOp = 0;
    queueReply(fop, (fop == CMD_FACTORY_LOCK) ? doFactoryLock() : doFactoryUnlock());
  }

  // ---- USB Serial bench commands (FACTORY STATUS | LOCK | UNLOCK) ----
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serialCmdLen > 0) {
        serialCmdBuf[serialCmdLen] = '\0';
        if (strcmp(serialCmdBuf, "FACTORY STATUS") == 0) {
          Serial.printf("FACTORY lock=%u fp=%.3f fr=%.3f fmap=%u/%u/%u userP=%.3f userR=%.3f motion=%.2f who=0x%02X\n",
                        factoryLocked ? 1 : 0, factoryPitchOffset, factoryRollOffset, fMapFwd, fMapRight, fMapUp, pitchOffset, rollOffset, gyroMotion, lastWhoAmI);
        } else if (strcmp(serialCmdBuf, "FACTORY LOCK") == 0) {
          Serial.printf("FACTORY LOCK rc=%u\n", doFactoryLock());
        } else if (strcmp(serialCmdBuf, "FACTORY UNLOCK") == 0) {
          Serial.printf("FACTORY UNLOCK rc=%u\n", doFactoryUnlock());
        }
        serialCmdLen = 0;
      }
    } else if (serialCmdLen < sizeof(serialCmdBuf) - 1) {
      serialCmdBuf[serialCmdLen++] = ch;
    }
  }

  if (pendingMountOp) {
    uint8_t op = pendingMountOp, ex[3], n = 0;
    pendingMountOp = 0;
    uint8_t st = doMountStep(op, ex, n);
    queueReplyEx(op, st, ex, n);
  }

  // ---- mode work + status LED (10-min dim / 30-min OFF / instant wake) ----
  if (wifiModeActive) {
    web.handleClient();
    updateLed(4, now, false);
    if (now - lastWebActivityMs > WIFI_IDLE_TIMEOUT_MS) scheduleAction(false);
  } else {
    bleLoop(now);
    if (bleOtaActive) updateLed(4, now, false);
    else if (!sensorOk) updateLed(1, now, ledOffActive);
    else if (bleConnected) updateLed(2, now, ledOffActive);
    else updateLed(((now / 700) % 2) ? 3 : 0, now, ledOffActive);
  }

  // ---- BOOT button: brief tap wakes, hold ~5 s enters Wi-Fi service mode ----
  if (digitalRead(LVL_BOOT_PIN) == LOW) {
    if (lowPowerActive || ledOffActive) exitLowPowerMode(false);
    lastActiveMs = now;
    lastLedActivityMs = now;
    if (!bootHeldSince) bootHeldSince = now;
    else if (now - bootHeldSince > 5000 && !reqWifiMode && !wifiModeActive) scheduleAction(true);
  } else bootHeldSince = 0;

  // Gentle non-blocking pace in low-power (keeps BOOT, Serial & WDT fully responsive)
  if (lowPowerActive && !bleConnected && !wifiModeActive && !bleOtaActive) {
    delay(10);
  }

  // ---- rollover-safe mode change / reboot execution ----
  if (bleOtaReboot && (now - bleOtaRebootMs >= 600)) { delay(50); ESP.restart(); }
  if ((reqWifiMode || reqReboot) && (now - actionReqMs >= 600)) {
    if (reqWifiMode) prefs.putBool("wifi_next", true);
    delay(50);
    ESP.restart();
  }
}
