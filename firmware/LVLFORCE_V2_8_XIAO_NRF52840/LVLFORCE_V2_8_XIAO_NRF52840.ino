// =====================================================================
// LVLFORCE V2.8 (XIAO nRF52840 Sense)
// Hardware:
//   - Seeed Studio XIAO BLE nRF52840 Sense (SS102010469)
//   - Built-in 6-axis IMU: LSM6DS3TR-C on internal Wire1 (0x6A, WHO_AM_I=0x6A)
//   - Capacitive Touch Sensor: CE09449 (TTP223) on D0 (active-HIGH wake)
//   - DHT22 Temperature & Humidity Sensor on D2 (direct bit-banged, DWT)
//   - 120 mAh LiPo battery on underside BATT +/- pads
//     *** IMPORTANT: Leave HICHG (P0.13) UNDRIVEN/INPUT -> 50 mA safe charge! ***
//     *** IMPORTANT: Keep P0.14 (VBAT_EN) LOW permanently (Seeed warning:  ***
//     ***            driving P0.14 HIGH while charging risks P0.31 limit!) ***
//
// FEATURES (Full SVC_V2 BLE protocol compatibility with LVLFORCE app):
//   - BLE telemetry at 10 Hz (Pitch, Roll, Temp, Motion, Offsets, RSSI)
//   - 14-byte atomic I2C burst reads (BDU=1, IF_INC=1) + gyro-accel fusion
//   - Exact 64 MHz DWT->CYCCNT timing for BOTH DHT22 pulses and IMU dt
//   - Lock-free SoftDevice-safe command & reply FIFOs + notify retry
//   - Atomic temp+rename LittleFS config & factory lock persistence
//   - Tuned zero-lock (0.08 deg / 0.14 deg) & shock rejection
//   - Real ambient temp from DHT22 (falls back to IMU die temp after 30 s)
//   - Humidity %RH, LiPo voltage, BLE state & diagnostics over USB Serial
//   - Battery-saving idle stages (NO motion wake):
//       0-10 min  : Active (100-150 ms BLE adv, 20 Hz IMU, normal LED)
//       10-15 min : Low-power dim (250-300 ms BLE adv, 4 Hz IMU, blip LED)
//       15+ min   : Standby deep sleep (IMU off, LED off, 1000 ms BLE beacon);
//                   wakes on CE09449 (D0) touch OR phone app reconnecting.
//                   (True System-OFF ~5 uA used for 3.20 V cutoff & SLEEP NOW)
//   - NO Wi-Fi and NO ESP32 OTA (nRF52840 hardware)
//
// ARDUINO IDE SETUP:
//   - Board package: "Seeed nRF52 Boards" (non-mbed Bluefruit core 1.1.13+)
//   - Board: "Seeed XIAO nRF52840 Sense"
//   - Zero extra third-party sensor libraries required!
//
// USB SERIAL BENCH COMMANDS (115200 baud):
//   - FACTORY STATUS  (lock, offsets, WHO_AM_I, vbat, DHT22, BLE state)
//   - FACTORY LOCK
//   - FACTORY UNLOCK
//   - SLEEP NOW       (enters System-OFF deep sleep; touch D0 pad to wake)
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include <bluefruit.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <nrf.h>
#include <nrf_gpio.h>
#include <nrf_soc.h>

using namespace Adafruit_LittleFS_Namespace;

#define FW_VERSION "V2.8-XIAO"

// ---------------- Pins (Seeed XIAO nRF52840 Sense) -------------------
#define TOUCH_PIN            D0                         // CE09449 (TTP223) SIG -> P0.02 (active-HIGH)
#define TOUCH_NRF_PIN        NRF_GPIO_PIN_MAP(0, 2)     // Physical P0.02
#define DHT_PIN              D2                         // DHT22 DATA -> P0.28
#define DHT_NRF_PIN          NRF_GPIO_PIN_MAP(0, 28)    // Physical P0.28
#define IMU_PWR_NRF_PIN      NRF_GPIO_PIN_MAP(1, 8)     // Onboard LSM6DS3TR-C VDD -> P1.08
#define VBAT_EN_NRF_PIN      NRF_GPIO_PIN_MAP(0, 14)    // Battery divider enable -> P0.14 (KEEP LOW!)
#define VBAT_ADC_PIN         PIN_VBAT                   // P0.31 SAADC (AIN7)
#define HICHG_NRF_PIN        NRF_GPIO_PIN_MAP(0, 13)    // Charge rate select (KEEP INPUT = 50 mA!)
#define VBAT_CHG_NRF_PIN     NRF_GPIO_PIN_MAP(0, 17)    // BQ25101 /CHG status (LOW while charging)

// Onboard P25Q16H QSPI Flash pins (for deep power-down 0xB9 before System-OFF)
#define QSPI_CS_NRF_PIN      NRF_GPIO_PIN_MAP(0, 25)
#define QSPI_CLK_NRF_PIN     NRF_GPIO_PIN_MAP(0, 21)
#define QSPI_SI_NRF_PIN      NRF_GPIO_PIN_MAP(0, 20)
#define QSPI_SO_NRF_PIN      NRF_GPIO_PIN_MAP(0, 24)
#define QSPI_WP_NRF_PIN      NRF_GPIO_PIN_MAP(0, 22)
#define QSPI_HOLD_NRF_PIN    NRF_GPIO_PIN_MAP(0, 23)

// ---------------- LSM6DS3TR-C register map & scales ------------------
#define IMU_ADDR_DEFAULT     0x6A
#define IMU_ADDR_ALT         0x6B
#define REG_WHO_AM_I         0x0F      // Expect 0x6A
#define REG_CTRL1_XL         0x10      // Accel ODR / FS
#define REG_CTRL2_G          0x11      // Gyro  ODR / FS
#define REG_CTRL3_C          0x12      // BDU / IF_INC
#define REG_OUT_TEMP_L       0x20      // 14-byte burst: Temp(2), Gyro(6), Accel(6)
#define ACC_G_PER_LSB        0.000061f // +/-2 g   -> 0.061 mg/LSB
#define GYRO_DPS_LSB         0.00875f  // +/-250 dps -> 8.75 mdps/LSB
uint8_t imuAddr = IMU_ADDR_DEFAULT;

// ---------------- Caravan defaults (editable in app) -----------------
#define DEFAULT_JOCKEY_MM 0   // 0 = unset; requires one-time setup in app
#define DEFAULT_TRACK_MM  0   // 0 = unset; requires one-time setup in app

// ---------------- BLE UUIDs (V2: ASCII "LVL2" = 4c564c32) ------------
#define SVC_UUID    "20200000-5c1e-4b6a-9c1d-4c564c320000"
#define TELEM_UUID  "20200001-5c1e-4b6a-9c1d-4c564c320000"
#define CMD_UUID    "20200002-5c1e-4b6a-9c1d-4c564c320000"
#define CONFIG_UUID "20200003-5c1e-4b6a-9c1d-4c564c320000"
#define INFO_UUID   "20200004-5c1e-4b6a-9c1d-4c564c320000"

// ---------------- Command opcodes ------------------------------------
enum : uint8_t {
  CMD_TARE            = 0x01,
  CMD_TEMPCAL         = 0x02,   // + int16 LE, actual temp x10
  CMD_WIFI_MODE       = 0x03,   // unsupported on nRF52840
  CMD_REBOOT          = 0x04,
  CMD_CLEAR_ZERO      = 0x05,
  CMD_MOUNT_UP        = 0x06,
  CMD_MOUNT_FWD       = 0x07,
  CMD_FACTORY_LOCK    = 0x10,   // + "LVL2"
  CMD_FACTORY_UNLOCK  = 0x11,   // + "UNLK"
  CMD_RESTORE_OFFSETS = 0x12    // + i16 pitchOff*100, i16 rollOff*100 LE
};

// ---------------- Power / Sleep Timings ------------------------------
const unsigned long DIM_LOW_POWER_TIMEOUT_MS = 10UL * 60UL * 1000UL; // 10 min idle -> dim + 4 Hz
const unsigned long DEEP_SLEEP_TIMEOUT_MS    = 15UL * 60UL * 1000UL; // +5 min (15 min total) -> standby deep sleep
const unsigned long SAMPLE_INTERVAL_MS       = 50;                   // 20 Hz active
const unsigned long SAMPLE_INTERVAL_LP_MS    = 250;                  // 4 Hz low-power
const unsigned long DHT_INTERVAL_MS          = 2000;                 // DHT22 hardware min interval = 2.0 s
const unsigned long DHT_STALE_FALLBACK_MS    = 30000;                // Fall back to IMU temp after 30 s
const unsigned long BATTERY_INTERVAL_MS      = 30000;                // Read LiPo every 30 s
const unsigned long BLE_ADV_CHECK_MS         = 10000;                // Watchdog advertising every 10 s
const unsigned long REPLY_RETRY_TIMEOUT_MS   = 500;                  // Bound stalled BLE reply retries
const uint16_t BLE_ADV_ACTIVE_ITVL           = 160;                  // 100-150 ms active beacon
const uint16_t BLE_ADV_LP_ITVL               = 400;                  // 250-300 ms low-power beacon
const uint16_t BLE_ADV_STANDBY_ITVL          = 1600;                 // 1000-1050 ms standby wake beacon

// =====================================================================
// STORAGE STRUCTS (InternalFileSystem LittleFS)
// =====================================================================
static const char* CFG_PATH     = "/lvl_cfg.bin";
static const char* CFG_TMP_PATH = "/lvl_cfg.tmp";
static const char* FAC_PATH     = "/lvl_fac.bin";
static const char* FAC_TMP_PATH = "/lvl_fac.tmp";
static const uint32_t CFG_MAGIC = 0x4C564C32UL; // "LVL2"
static const uint32_t FAC_MAGIC = 0x46414331UL; // "FAC1"

struct StoredCfg {
  uint32_t magic;
  float pitchOffset;
  float rollOffset;
  float tempOffsetC;
  float tareTempC;
  uint16_t jockeyMm;
  uint16_t trackMm;
  uint8_t mapFwd;
  uint8_t mapRight;
  uint8_t mapUp;
  uint8_t reserved;
}; // 28 bytes exact, no hidden padding

struct StoredFactory {
  uint32_t magic;
  uint8_t locked;
  uint8_t fMapFwd;
  uint8_t fMapRight;
  uint8_t fMapUp;
  float fPitchOffset;
  float fRollOffset;
}; // 16 bytes exact, no hidden padding

bool factoryLocked = false;
float factoryPitchOffset = 0.0f, factoryRollOffset = 0.0f;
uint8_t fMapFwd = 0, fMapRight = 2, fMapUp = 4;
uint8_t mapFwd = 0, mapRight = 2, mapUp = 4;
uint16_t jockeyMm = DEFAULT_JOCKEY_MM;
uint16_t trackMm  = DEFAULT_TRACK_MM;
uint8_t lastWhoAmI = 0;

// =====================================================================
// SENSOR STATE
// =====================================================================
float pitchFiltered = 0.0f, rollFiltered = 0.0f;
float pitchOffset = 0.0f, rollOffset = 0.0f;
bool firstReading = true, sensorOk = false;

#define DEFAULT_TEMP_OFFSET_C 0.0f
const unsigned long TEMP_INTERVAL_MS = 1000;
const float TEMP_FILTER_ALPHA = 0.02f;
float imuTempFiltC = 0.0f, tempFiltC = 0.0f, tempOffsetC = DEFAULT_TEMP_OFFSET_C;
float tareTempC = 25.0f;
float tareImuTempC = 25.0f;
bool imuTempValid = false, tempValid = false;
unsigned long lastTempMs = 0;

// DHT22 ambient temperature + humidity
float dhtTempC = NAN, dhtHumidity = NAN;
bool dhtValid = false;
uint8_t dhtLastErr = 0; // 0=OK 1..3=no-ack 4..5=bit-timeout 6=checksum 7=range/zero 8=pullup-slow
uint8_t dhtLastBit = 0;
unsigned long lastDhtMs = 0;
unsigned long lastDhtOkMs = 0;

// Battery voltage, charging status & low-battery protection (120 mAh LiPo)
float batteryVolts = 0.0f;
bool usbPowerPresent = false;
bool battCharging = false;
unsigned long lastBatteryMs = 0;
unsigned long lastChargeMs = 0;
uint8_t lowBattCount = 0;
const float LOW_BATT_CUTOFF_V = 3.20f;
bool bleStackStarted = false;

// Gyro motion & bias tracking
const float GYRO_BIAS_ALPHA = 0.01f, GYRO_MOTION_ALPHA = 0.15f;
float gyroSlow[3] = {0, 0, 0}, prevGyroDps[3] = {0, 0, 0}, gyroMotion = 0.0f;
bool gyroInit = false;
uint8_t stillGyroCount = 0;

const float FILTER_ALPHA_SLOW = 0.020f, FILTER_ALPHA_FAST = 0.060f;
const float SMALL_DIFF_DEG = 0.25f, BIG_DIFF_DEG = 1.50f;
unsigned long lastSampleTimerMs = 0;
bool sampleTimerValid = false;

// =====================================================================
// ARM CORTEX-M4 64 MHz CYCLE COUNTER (DWT->CYCCNT)
// Used STRICTLY inside the awake busy-wait readDHT22() loop!
// Do NOT use DWT->CYCCNT across delay()/sleep because the CPU clock
// pauses during System-ON sleep; IMU dt uses always-on RTC millis().
// =====================================================================
static inline void dwtInitTimer() {
#if defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
}

static inline void wdtInit() {
#if defined(NRF_WDT) && defined(WDT_CONFIG_SLEEP_Run) && defined(WDT_RR_RR_Reload)
  NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
                    (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
  NRF_WDT->CRV = 15UL * 32768UL - 1UL; // 15 s timeout
  NRF_WDT->RREN = (1UL << WDT_RREN_RR0_Pos);
  NRF_WDT->TASKS_START = 1;
#endif
}

static inline void wdtFeed() {
#if defined(NRF_WDT) && defined(WDT_RR_RR_Reload)
  NRF_WDT->RR[0] = WDT_RR_RR_Reload;
#endif
}

// =====================================================================
// LOCK-FREE SOFTDEVICE-SAFE FIFOs (SPSC: BLE task -> loop(), loop() -> BLE)
// Avoids noInterrupts()/interrupts() which can interfere with SoftDevice.
// =====================================================================
struct PendingCommand {
  uint8_t op;
  uint8_t args[8];
  uint8_t len;
};
const uint8_t CMD_Q_SIZE = 8;
PendingCommand cmdQueue[CMD_Q_SIZE];
volatile uint8_t cmdHead = 0, cmdTail = 0;

static inline void memBarrier() {
#if defined(__DMB)
  __DMB();
#else
  __asm__ volatile("" ::: "memory");
#endif
}

void pushCmd(uint8_t op, const uint8_t* args, uint8_t len) {
  uint8_t head = cmdHead;
  uint8_t next = (uint8_t)((head + 1) % CMD_Q_SIZE);
  if (next == cmdTail) return; // queue full, drop newest safely
  cmdQueue[head].op = op;
  uint8_t n = (len > 8) ? 8 : len;
  cmdQueue[head].len = n;
  for (uint8_t i = 0; i < n; i++) cmdQueue[head].args[i] = args[i];
  memBarrier();
  cmdHead = next;
}

bool popCmd(uint8_t &op, uint8_t args[8], uint8_t &len) {
  uint8_t tail = cmdTail;
  if (tail == cmdHead) return false;
  memBarrier();
  op = cmdQueue[tail].op;
  uint8_t n = cmdQueue[tail].len;
  if (n > 8) n = 8;
  len = n;
  for (uint8_t i = 0; i < n; i++) args[i] = cmdQueue[tail].args[i];
  memBarrier();
  cmdTail = (uint8_t)((tail + 1) % CMD_Q_SIZE);
  return true;
}

// Reply FIFO (prevents rapid back-to-back commands from overwriting replies)
struct ReplyItem {
  uint8_t buf[6];
  uint8_t len;
  unsigned long queuedMs;
};
const uint8_t REPLY_Q_SIZE = 6;
ReplyItem replyQueue[REPLY_Q_SIZE];
uint8_t replyHead = 0, replyTail = 0;

void queueReplyEx(uint8_t op, uint8_t status, const uint8_t* extra, uint8_t n) {
  uint8_t next = (uint8_t)((replyHead + 1) % REPLY_Q_SIZE);
  if (next == replyTail) {
    // Drop oldest reply if flooded
    replyTail = (uint8_t)((replyTail + 1) % REPLY_Q_SIZE);
  }
  ReplyItem &it = replyQueue[replyHead];
  it.buf[0] = op;
  it.buf[1] = status;
  uint8_t copyN = (n > 4) ? 4 : n;
  for (uint8_t i = 0; i < copyN; i++) it.buf[2 + i] = extra[i];
  it.len = (uint8_t)(2 + copyN);
  it.queuedMs = millis();
  replyHead = next;
}
void queueReply(uint8_t op, uint8_t status) { queueReplyEx(op, status, nullptr, 0); }

void clearReplyQueue() {
  replyHead = 0;
  replyTail = 0;
}

// Buffered config write (BLE callback -> main loop)
volatile bool pendingCfgWrite = false;
volatile uint16_t pendingCfgJockey = 0;
volatile uint16_t pendingCfgTrack = 0;
volatile uint8_t pendingCfgHasMap = 0;
volatile uint8_t pendingCfgFwd = 0, pendingCfgRight = 0, pendingCfgUp = 0;
volatile bool configRefreshNeeded = false;

float adaptiveAlpha(float diffDeg) {
  float d = fabsf(diffDeg);
  if (d <= SMALL_DIFF_DEG) return FILTER_ALPHA_SLOW;
  if (d >= BIG_DIFF_DEG)   return FILTER_ALPHA_FAST;
  float t = (d - SMALL_DIFF_DEG) / (BIG_DIFF_DEG - SMALL_DIFF_DEG);
  return FILTER_ALPHA_SLOW + t * (FILTER_ALPHA_FAST - FILTER_ALPHA_SLOW);
}

const float ZERO_LOCK_ENGAGE_DEG = 0.08f, ZERO_LOCK_RELEASE_DEG = 0.14f;
bool pitchLocked = true, rollLocked = true;
float pitchCalOut = 0.0f, rollCalOut = 0.0f;

float applyZeroLock(float angleDeg, bool &locked) {
  float a = fabsf(angleDeg);
  if (locked) { if (a > ZERO_LOCK_RELEASE_DEG) locked = false; }
  else        { if (a < ZERO_LOCK_ENGAGE_DEG)  locked = true; }
  return locked ? 0.0f : angleDeg;
}

float pitchTempCoef = 0.0005f;
float rollTempCoef  = 0.0005f;

bool isFactoryMapActive() {
  return factoryLocked && (mapFwd == fMapFwd && mapRight == fMapRight && mapUp == fMapUp);
}

void updateCalibratedAngles() {
  float baseP = isFactoryMapActive() ? factoryPitchOffset : 0.0f;
  float baseR = isFactoryMapActive() ? factoryRollOffset  : 0.0f;
  // Compensate tilt drift using IMU silicon die temp (NOT ambient DHT22 air temp)
  float tempDelta = imuTempValid ? (imuTempFiltC - tareImuTempC) : 0.0f;
  float correctedPitch = pitchFiltered - baseP - pitchOffset - (tempDelta * pitchTempCoef);
  float correctedRoll  = rollFiltered  - baseR - rollOffset  - (tempDelta * rollTempCoef);

  pitchCalOut = applyZeroLock(correctedPitch, pitchLocked);
  rollCalOut  = applyZeroLock(correctedRoll,  rollLocked);
}

// =====================================================================
// ONBOARD RGB LED (active-LOW on Seeed XIAO nRF52840 Sense)
// =====================================================================
uint8_t ledState = 255;

void setLedState(uint8_t st) {
  if (st == ledState) return;
  ledState = st;
  // 0=off, 1=red, 2=green, 3=blue, 4=purple
  digitalWrite(LED_RED,   (st == 1 || st == 4) ? LOW : HIGH);
  digitalWrite(LED_GREEN, (st == 2)            ? LOW : HIGH);
  digitalWrite(LED_BLUE,  (st == 3 || st == 4) ? LOW : HIGH);
}

void ledFlash(uint8_t st, unsigned long ms) {
  setLedState(st);
  delay(ms);
  setLedState(0);
}

// =====================================================================
// QSPI FLASH (P25Q16H) DEEP POWER-DOWN FOR ~5 uA SYSTEM-OFF SLEEP
// =====================================================================
static void qspiBitBangCmd(uint8_t cmd) {
  nrf_gpio_cfg_output(QSPI_CS_NRF_PIN);
  nrf_gpio_cfg_output(QSPI_CLK_NRF_PIN);
  nrf_gpio_cfg_output(QSPI_SI_NRF_PIN);
  nrf_gpio_cfg_input(QSPI_SO_NRF_PIN, NRF_GPIO_PIN_NOPULL);
  nrf_gpio_cfg_output(QSPI_WP_NRF_PIN);
  nrf_gpio_cfg_output(QSPI_HOLD_NRF_PIN);

  nrf_gpio_pin_set(QSPI_WP_NRF_PIN);
  nrf_gpio_pin_set(QSPI_HOLD_NRF_PIN);
  nrf_gpio_pin_clear(QSPI_CLK_NRF_PIN);
  nrf_gpio_pin_clear(QSPI_CS_NRF_PIN);
  delayMicroseconds(2);

  for (int i = 7; i >= 0; i--) {
    if (cmd & (1 << i)) nrf_gpio_pin_set(QSPI_SI_NRF_PIN);
    else                nrf_gpio_pin_clear(QSPI_SI_NRF_PIN);
    delayMicroseconds(1);
    nrf_gpio_pin_set(QSPI_CLK_NRF_PIN);
    delayMicroseconds(1);
    nrf_gpio_pin_clear(QSPI_CLK_NRF_PIN);
  }
  delayMicroseconds(2);
  nrf_gpio_pin_set(QSPI_CS_NRF_PIN);
  delayMicroseconds(10);
}

void qspiDeepSleep() { qspiBitBangCmd(0xB9); } // Deep Power-Down
void qspiWake()      { qspiBitBangCmd(0xAB); } // Release from Deep Power-Down

// =====================================================================
// BATTERY VOLTAGE (120 mAh LiPo)
// - HICHG (P0.13) kept floating INPUT -> safe 50 mA charge rate
// - VBAT_EN (P0.14) kept LOW permanently -> avoids Seeed P0.31 limit risk
// - AR_INTERNAL_2_4 is an enum value (NOT a macro) -> call directly!
// =====================================================================
void batteryInit() {
  nrf_gpio_cfg_input(HICHG_NRF_PIN, NRF_GPIO_PIN_NOPULL);
  nrf_gpio_cfg_input(VBAT_CHG_NRF_PIN, NRF_GPIO_PIN_NOPULL);
  nrf_gpio_cfg_output(VBAT_EN_NRF_PIN);
  nrf_gpio_pin_clear(VBAT_EN_NRF_PIN);
}

void readChargeStatus() {
  uint32_t usbReg = 0;
  if (bleStackStarted) {
    if (sd_power_usbregstatus_get(&usbReg) != NRF_SUCCESS) usbReg = 0;
  } else {
    usbReg = NRF_POWER->USBREGSTATUS;
  }
  bool usbOn = (usbReg & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
  // BQ25101 /CHG is open-drain active-LOW while actively charging; gate by USB VBUS
  bool chgActive = usbOn && (nrf_gpio_pin_read(VBAT_CHG_NRF_PIN) == 0);
  usbPowerPresent = usbOn;
  battCharging = chgActive;
}

float readBatteryVolts() {
  nrf_gpio_pin_clear(VBAT_EN_NRF_PIN); // Ensure divider stays enabled (LOW)
  analogReadResolution(12);
  analogReference(AR_INTERNAL_2_4);    // 0.6 V * 4 = 2.4 V full scale (enum!)
  delay(2);
  (void)analogRead(VBAT_ADC_PIN);      // Discard first read while SAADC cap settles
  delayMicroseconds(200);
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += (uint32_t)analogRead(VBAT_ADC_PIN);
    delayMicroseconds(200);
  }
  float raw = sum / 8.0f;
  // Divider: R1=1M, R2=510k -> (1000+510)/510 = 2.960784, ref = 2.4 V / 4096
  float v = raw * (2.4f / 4096.0f) * (1510.0f / 510.0f);
  batteryVolts = constrain(v, 0.0f, 5.5f);
  return batteryVolts;
}

// =====================================================================
// DIRECT BIT-BANGED DHT22 READER (Exact 64 MHz DWT->CYCCNT timing)
// =====================================================================
static bool dhtWaitLevel(uint32_t level, uint32_t timeoutUs, uint32_t &elapsedUs) {
#if defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
  const uint32_t cyclesPerUs = (F_CPU / 1000000UL);
  uint32_t maxCycles = timeoutUs * cyclesPerUs;
  uint32_t start = DWT->CYCCNT;
  while (nrf_gpio_pin_read(DHT_NRF_PIN) == level) {
    if ((uint32_t)(DWT->CYCCNT - start) > maxCycles) return false;
  }
  elapsedUs = (uint32_t)(DWT->CYCCNT - start) / cyclesPerUs;
  return true;
#else
  uint32_t maxLoops = timeoutUs * 8UL;
  uint32_t loops = 0;
  while (nrf_gpio_pin_read(DHT_NRF_PIN) == level) {
    if (++loops > maxLoops) return false;
  }
  elapsedUs = loops / 8UL;
  return true;
#endif
}

bool readDHT22(float &outTempC, float &outHum) {
  uint8_t data[5] = {0, 0, 0, 0, 0};
  uint32_t t = 0;
  dhtLastBit = 0;
  dwtInitTimer();

  // Start pulse: drive LOW for 2 ms (DHT22 requires >= 1 ms), then release to pull-up
  pinMode(DHT_PIN, OUTPUT);
  digitalWrite(DHT_PIN, LOW);
  delay(2);
  pinMode(DHT_PIN, INPUT_PULLUP);

  // Wait for pull-up to cleanly bring DATA HIGH first
  if (!dhtWaitLevel(0, 80, t)) { dhtLastErr = 8; return false; }

  // Sensor response: ~80 us LOW, ~80 us HIGH, then LOW (start of bit 0)
  if (!dhtWaitLevel(1, 150, t)) { dhtLastErr = 1; return false; }
  if (!dhtWaitLevel(0, 150, t)) { dhtLastErr = 2; return false; }
  if (!dhtWaitLevel(1, 150, t)) { dhtLastErr = 3; return false; }

  // Read 40 data bits (~50 us LOW, then ~27 us=0 or ~70 us=1 HIGH)
  for (int i = 0; i < 40; i++) {
    dhtLastBit = (uint8_t)i;
    uint32_t lowUs = 0, highUs = 0;
    if (!dhtWaitLevel(0, 160, lowUs))  { dhtLastErr = 4; return false; }
    if (!dhtWaitLevel(1, 160, highUs)) { dhtLastErr = 5; return false; }
    data[i >> 3] <<= 1;
    // '0' = ~26-28 us HIGH, '1' = ~70 us HIGH -> 48 us midpoint
    if (highUs > 48) data[i >> 3] |= 1;
  }

  // Reject all-zero frames (would otherwise pass checksum as 0.0 C / 0.0 %)
  if (data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 0 && data[4] == 0) {
    dhtLastErr = 7;
    return false;
  }

  uint8_t sum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
  if (sum != data[4]) { dhtLastErr = 6; return false; }

  uint16_t rawHum = ((uint16_t)data[0] << 8) | data[1];
  uint16_t rawTmp = ((uint16_t)data[2] << 8) | data[3];
  float hum = rawHum * 0.1f;
  float tmp = (rawTmp & 0x7FFF) * 0.1f;
  if (rawTmp & 0x8000) tmp = -tmp;

  if (hum > 100.0f || tmp < -40.0f || tmp > 80.0f) { dhtLastErr = 7; return false; }
  dhtLastErr = 0;
  outHum = hum;
  outTempC = tmp;
  return true;
}

// =====================================================================
// PERSISTENCE (InternalFileSystem LittleFS - Atomic temp+rename)
// =====================================================================
bool validMap(uint8_t f, uint8_t r, uint8_t u) {
  if (f > 5 || r > 5 || u > 5) return false;
  return (f >> 1) != (r >> 1) && (f >> 1) != (u >> 1) && (r >> 1) != (u >> 1);
}

static bool atomicWriteFile(const char* tmpPath, const char* finalPath, const uint8_t* data, size_t len) {
  InternalFS.remove(tmpPath);
  File f = InternalFS.open(tmpPath, FILE_O_WRITE);
  if (!f) return false;
  size_t written = f.write(data, len);
  f.close();
  if (written != len) {
    InternalFS.remove(tmpPath);
    return false;
  }
  if (!InternalFS.rename(tmpPath, finalPath)) {
    InternalFS.remove(finalPath);
    if (!InternalFS.rename(tmpPath, finalPath)) {
      InternalFS.remove(tmpPath);
      return false;
    }
  }
  return true;
}

void saveConfig() {
  StoredCfg cfg;
  cfg.magic = CFG_MAGIC;
  cfg.pitchOffset = pitchOffset;
  cfg.rollOffset  = rollOffset;
  cfg.tempOffsetC = tempOffsetC;
  cfg.tareTempC   = tareTempC;
  cfg.jockeyMm    = jockeyMm;
  cfg.trackMm     = trackMm;
  cfg.mapFwd      = mapFwd;
  cfg.mapRight    = mapRight;
  cfg.mapUp       = mapUp;
  cfg.reserved    = 0;

  if (!atomicWriteFile(CFG_TMP_PATH, CFG_PATH, (const uint8_t*)&cfg, sizeof(cfg))) {
    Serial.println("WARNING: saveConfig() failed");
  }
}

void loadSettings() {
  if (!InternalFS.exists(CFG_PATH)) return;
  File f = InternalFS.open(CFG_PATH, FILE_O_READ);
  if (!f) return;
  StoredCfg cfg;
  int n = f.read((uint8_t*)&cfg, sizeof(cfg));
  f.close();
  if (n != (int)sizeof(cfg) || cfg.magic != CFG_MAGIC) return;

  pitchOffset = isfinite(cfg.pitchOffset) ? cfg.pitchOffset : 0.0f;
  rollOffset  = isfinite(cfg.rollOffset)  ? cfg.rollOffset  : 0.0f;
  tempOffsetC = (isfinite(cfg.tempOffsetC) && cfg.tempOffsetC >= -50.0f && cfg.tempOffsetC <= 50.0f) ? cfg.tempOffsetC : DEFAULT_TEMP_OFFSET_C;
  tareTempC   = (isfinite(cfg.tareTempC)   && cfg.tareTempC   >= -40.0f && cfg.tareTempC   <= 80.0f) ? cfg.tareTempC   : 25.0f;
  jockeyMm    = (cfg.jockeyMm == 0 || (cfg.jockeyMm >= 500 && cfg.jockeyMm <= 10000)) ? cfg.jockeyMm : 0;
  trackMm     = (cfg.trackMm  == 0 || (cfg.trackMm  >= 500 && cfg.trackMm  <= 10000)) ? cfg.trackMm  : 0;
  if (validMap(cfg.mapFwd, cfg.mapRight, cfg.mapUp)) {
    mapFwd = cfg.mapFwd; mapRight = cfg.mapRight; mapUp = cfg.mapUp;
  }
}

void saveFactoryCal() {
  StoredFactory fc;
  fc.magic = FAC_MAGIC;
  fc.locked = factoryLocked ? 1 : 0;
  fc.fMapFwd = fMapFwd;
  fc.fMapRight = fMapRight;
  fc.fMapUp = fMapUp;
  fc.fPitchOffset = factoryPitchOffset;
  fc.fRollOffset  = factoryRollOffset;

  if (!atomicWriteFile(FAC_TMP_PATH, FAC_PATH, (const uint8_t*)&fc, sizeof(fc))) {
    Serial.println("WARNING: saveFactoryCal() failed");
  }
}

void loadFactoryCal() {
  if (!InternalFS.exists(FAC_PATH)) {
    factoryLocked = false;
    factoryPitchOffset = 0.0f;
    factoryRollOffset  = 0.0f;
    fMapFwd = mapFwd; fMapRight = mapRight; fMapUp = mapUp;
    return;
  }
  File f = InternalFS.open(FAC_PATH, FILE_O_READ);
  if (!f) return;
  StoredFactory fc;
  int n = f.read((uint8_t*)&fc, sizeof(fc));
  f.close();
  if (n != (int)sizeof(fc) || fc.magic != FAC_MAGIC || !fc.locked) {
    factoryLocked = false;
    factoryPitchOffset = 0.0f;
    factoryRollOffset  = 0.0f;
    fMapFwd = mapFwd; fMapRight = mapRight; fMapUp = mapUp;
    return;
  }
  factoryLocked = true;
  factoryPitchOffset = isfinite(fc.fPitchOffset) ? fc.fPitchOffset : 0.0f;
  factoryRollOffset  = isfinite(fc.fRollOffset)  ? fc.fRollOffset  : 0.0f;
  if (validMap(fc.fMapFwd, fc.fMapRight, fc.fMapUp)) {
    fMapFwd = fc.fMapFwd; fMapRight = fc.fMapRight; fMapUp = fc.fMapUp;
  } else {
    fMapFwd = mapFwd; fMapRight = mapRight; fMapUp = mapUp;
  }
}

// =====================================================================
// CALIBRATION / TARE / FACTORY LOCK / MOUNT DETECT
// =====================================================================
const int RAW_N = 40;
float rawP[RAW_N], rawR[RAW_N];
float rawAcc[RAW_N][3];
int rawIdx = 0, rawCount = 0;

bool orientDirty = false;
bool tarePending = false;
uint8_t pendingFactoryOp = 0;
uint8_t pendingMountOp = 0;

void updateBleInfoChar();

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
  if (imuTempValid) tareImuTempC = imuTempFiltC;
  pitchFiltered = baseP + pitchOffset;
  rollFiltered  = baseR + rollOffset;
  saveConfig();
  pitchLocked = rollLocked = true;
  pitchCalOut = rollCalOut = 0.0f;
  return 0;
}

uint8_t doFactoryLock() {
  if (factoryLocked) return 6;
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
  saveFactoryCal();
  pitchOffset = rollOffset = 0.0f;
  if (tempValid) tareTempC = tempFiltC + tempOffsetC;
  if (imuTempValid) tareImuTempC = imuTempFiltC;
  saveConfig();
  pitchLocked = rollLocked = true;
  pitchCalOut = rollCalOut = 0.0f;
  updateBleInfoChar();
  Serial.printf("FACTORY LOCKED: pitch=%.3f roll=%.3f map=%u/%u/%u\n",
                factoryPitchOffset, factoryRollOffset, fMapFwd, fMapRight, fMapUp);
  return 0;
}

uint8_t doFactoryUnlock() {
  factoryLocked = false;
  factoryPitchOffset = 0.0f;
  factoryRollOffset  = 0.0f;
  saveFactoryCal();
  pitchOffset = rollOffset = 0.0f;
  saveConfig();
  updateBleInfoChar();
  Serial.println("FACTORY UNLOCKED");
  return 0;
}

bool doTempCal(float actual) {
  if (!tempValid || actual < -40.0f || actual > 80.0f) return false;
  float prevTotal = tempFiltC + tempOffsetC;
  tempOffsetC = actual - tempFiltC;
  tareTempC += (actual - prevTotal);
  saveConfig();
  return true;
}

float mountBase[3];
bool mountHaveBase = false;

static bool avgAccel(float out[3]) {
  if (!sensorOk || rawCount < RAW_N || gyroMotion > 1.0f) return false;
  float mn[3], mx[3];
  for (int a = 0; a < 3; a++) { out[a] = 0; mn[a] = 1e9f; mx[a] = -1e9f; }
  for (int i = 0; i < RAW_N; i++)
    for (int a = 0; a < 3; a++) {
      float x = rawAcc[i][a];
      out[a] += x;
      mn[a] = min(mn[a], x);
      mx[a] = max(mx[a], x);
    }
  for (int a = 0; a < 3; a++) {
    if (mx[a] - mn[a] > 1500.0f) return false;
    out[a] /= RAW_N;
  }
  return true;
}

static void codeToVec(uint8_t c, int v[3]) { v[0] = v[1] = v[2] = 0; v[c >> 1] = (c & 1) ? -1 : 1; }
static uint8_t vecToCode(const int v[3]) {
  for (int i = 0; i < 3; i++) if (v[i]) return (uint8_t)(i * 2 + (v[i] < 0 ? 1 : 0));
  return 0;
}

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
    extra[0] = (uint8_t)(ax * 2 + (a[ax] < 0 ? 1 : 0));
    extraLen = 1;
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
  saveConfig();
  orientDirty = true;
  mountHaveBase = false;
  extra[0] = fwdCode; extra[1] = leftCode; extra[2] = upCode; extraLen = 3;
  return 0;
}

// =====================================================================
// INTERNAL LSM6DS3TR-C DRIVER (Wire1, P1.08 power)
// =====================================================================
void imuPowerOn() {
  // High-drive '1' (S0H1) so P1.08 supplies the LSM6DS3TR-C rail without sagging
  nrf_gpio_cfg(IMU_PWR_NRF_PIN,
               NRF_GPIO_PIN_DIR_OUTPUT,
               NRF_GPIO_PIN_INPUT_DISCONNECT,
               NRF_GPIO_PIN_NOPULL,
               NRF_GPIO_PIN_S0H1,
               NRF_GPIO_PIN_NOSENSE);
  nrf_gpio_pin_set(IMU_PWR_NRF_PIN);
  delay(50);
  Serial.println("[BOOT 3b] IMU power HIGH (P1.08 S0H1)");
  Wire1.begin();
  Wire1.setClock(100000);
  Serial.println("[BOOT 3c] Wire1.begin OK");
}

void imuPowerOff() {
  if (sensorOk) {
    Wire1.beginTransmission(imuAddr);
    Wire1.write(REG_CTRL1_XL);
    Wire1.write(0x00);
    Wire1.endTransmission();

    Wire1.beginTransmission(imuAddr);
    Wire1.write(REG_CTRL2_G);
    Wire1.write(0x00);
    Wire1.endTransmission();
  }
  Wire1.end();
  delay(5);
  nrf_gpio_pin_clear(IMU_PWR_NRF_PIN);
}

bool imuWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

bool imuReadReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  if (Wire1.endTransmission(true) != 0) return false;
  if (Wire1.requestFrom((uint8_t)addr, (uint8_t)1) != 1) return false;
  val = Wire1.read();
  return true;
}

bool imuVerifyWhoAmI() {
  uint8_t tryAddrs[2] = { IMU_ADDR_DEFAULT, IMU_ADDR_ALT };
  for (int i = 0; i < 2; i++) {
    uint8_t who = 0;
    if (imuReadReg(tryAddrs[i], REG_WHO_AM_I, who) && who != 0 && who != 0xFF) {
      imuAddr = tryAddrs[i];
      lastWhoAmI = who;
      if (who != 0x6A) Serial.printf("WARNING: LSM6DS3TR-C WHO_AM_I=0x%02X at 0x%02X (expected 0x6A)\n", who, imuAddr);
      else Serial.printf("LSM6DS3TR-C OK at 0x%02X (WHO_AM_I=0x6A)\n", imuAddr);
      return true;
    }
  }
  lastWhoAmI = 0;
  return false;
}

bool imuWake() {
  if (!imuVerifyWhoAmI()) return false;
  if (!imuWriteReg(imuAddr, REG_CTRL3_C, 0x44)) return false;  // BDU=1, IF_INC=1
  delay(10);
  if (!imuWriteReg(imuAddr, REG_CTRL1_XL, 0x40)) return false; // 104 Hz, +/-2 g
  if (!imuWriteReg(imuAddr, REG_CTRL2_G,  0x40)) return false; // 104 Hz, +/-250 dps
  delay(20);
  return true;
}

static void resetSampleTimer() {
  lastSampleTimerMs = millis();
  sampleTimerValid = true;
}

static float computeSampleDt(float expectedDt) {
  // Always-on RTC millis() stays accurate across delay()/System-ON sleep
  // (unlike DWT->CYCCNT which stops while the CPU sleeps).
  unsigned long nowMs = millis();
  float dt = !sampleTimerValid
               ? expectedDt
               : ((float)(nowMs - lastSampleTimerMs) * 0.001f);
  lastSampleTimerMs = nowMs;
  sampleTimerValid = true;
  if (!isfinite(dt) || dt < 0.001f || dt > 0.50f) dt = expectedDt;
  return dt;
}

bool updateSensorBurst(unsigned long nowMs, float expectedDt) {
  Wire1.beginTransmission(imuAddr);
  Wire1.write(REG_OUT_TEMP_L);
  if (Wire1.endTransmission(true) != 0) return false;
  if (Wire1.requestFrom((uint8_t)imuAddr, (uint8_t)14) != 14) return false;

  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire1.read();

  int16_t tr    = (int16_t)((uint16_t)b[0]  | ((uint16_t)b[1]  << 8));
  int16_t gxRaw = (int16_t)((uint16_t)b[2]  | ((uint16_t)b[3]  << 8));
  int16_t gyRaw = (int16_t)((uint16_t)b[4]  | ((uint16_t)b[5]  << 8));
  int16_t gzRaw = (int16_t)((uint16_t)b[6]  | ((uint16_t)b[7]  << 8));
  int16_t axRaw = (int16_t)((uint16_t)b[8]  | ((uint16_t)b[9]  << 8));
  int16_t ayRaw = (int16_t)((uint16_t)b[10] | ((uint16_t)b[11] << 8));
  int16_t azRaw = (int16_t)((uint16_t)b[12] | ((uint16_t)b[13] << 8));

  int16_t ax = (int16_t)constrain((long)lroundf((float)axRaw * (ACC_G_PER_LSB * 16384.0f)), -32767L, 32767L);
  int16_t ay = (int16_t)constrain((long)lroundf((float)ayRaw * (ACC_G_PER_LSB * 16384.0f)), -32767L, 32767L);
  int16_t az = (int16_t)constrain((long)lroundf((float)azRaw * (ACC_G_PER_LSB * 16384.0f)), -32767L, 32767L);

  // IMU die temperature fallback (used when DHT22 isn't available or stale >30 s)
  if (!imuTempValid || (nowMs - lastTempMs >= TEMP_INTERVAL_MS)) {
    lastTempMs = nowMs;
    float c = 25.0f + ((float)tr / 256.0f);
    if (!imuTempValid) {
      imuTempFiltC = c;
      tareImuTempC = c;
      imuTempValid = true;
    } else {
      imuTempFiltC += TEMP_FILTER_ALPHA * (c - imuTempFiltC);
    }
    if (!dhtValid) {
      tempFiltC = imuTempFiltC;
      tempValid = true;
    }
  }

  float accelMag = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
  bool shockDetected = fabsf(accelMag - 16384.0f) > 1500.0f;

  float gDps[3] = { gxRaw * GYRO_DPS_LSB, gyRaw * GYRO_DPS_LSB, gzRaw * GYRO_DPS_LSB };
  if (!gyroInit) {
    for (int i = 0; i < 3; i++) { gyroSlow[i] = gDps[i]; prevGyroDps[i] = gDps[i]; }
    gyroInit = true;
    stillGyroCount = 0;
  } else {
    bool steadySample = !shockDetected;
    for (int i = 0; i < 3; i++) {
      // Reject both jitter AND slow smooth rotation (e.g. winding jockey wheel)
      if (fabsf(gDps[i] - prevGyroDps[i]) > 0.35f ||
          fabsf(gDps[i] - gyroSlow[i]) > 1.2f) {
        steadySample = false;
      }
      prevGyroDps[i] = gDps[i];
    }
    if (steadySample) { if (stillGyroCount < 25) stillGyroCount++; }
    else              { stillGyroCount = 0; }
  }

  bool relockBias = (stillGyroCount >= 20);
  float gCorr[3];
  float d2 = 0;
  for (int i = 0; i < 3; i++) {
    float v = gDps[i];
    if (relockBias) {
      gyroSlow[i] += 0.25f * (v - gyroSlow[i]);
    } else if (fabsf(v - gyroSlow[i]) < 1.0f) {
      gyroSlow[i] += GYRO_BIAS_ALPHA * (v - gyroSlow[i]);
    }
    gCorr[i] = v - gyroSlow[i];
    d2 += gCorr[i] * gCorr[i];
  }
  gyroMotion += GYRO_MOTION_ALPHA * (sqrtf(d2) - gyroMotion);

  float dt = computeSampleDt(expectedDt);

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
// TELEMETRY PACKET (17 bytes, little-endian, identical to V2.7)
// =====================================================================
static inline void put16(uint8_t* b, int i, int16_t v) {
  b[i] = (uint8_t)(v & 0xFF);
  b[i + 1] = (uint8_t)((v >> 8) & 0xFF);
}
static inline int16_t clamp16(float v) {
  return (int16_t)constrain((long)lroundf(v), -32768L, 32767L);
}

uint16_t telemSeq = 0;
int8_t bleRssi = 0;

// =====================================================================
// BLUEFRUIT BLE SERVICE (SVC_V2)
// =====================================================================
// Allocate AFTER Bluefruit.begin() to avoid static-init crashes on nRF52840
BLEService*        lvlSvc   = nullptr;
BLECharacteristic* chTelem  = nullptr;
BLECharacteristic* chCmd    = nullptr;
BLECharacteristic* chConfig = nullptr;
BLECharacteristic* chInfo   = nullptr;

volatile bool bleConnected = false;
volatile bool bleJustDisconnected = false;
volatile bool telemSubscribed = false;
volatile bool cmdSubscribed = false;
volatile bool bleWakePending = false;
volatile bool userActivityFlag = false;
volatile bool bleAdvRestartNeeded = false;
volatile bool reqReboot = false;
unsigned long actionReqMs = 0;
uint16_t bleConnHandle = BLE_CONN_HANDLE_INVALID;
char bleName[24];

bool lowPowerActive = false;
bool deepSleepActive = false;

void buildTelemetry(uint8_t* b) {
  bool humOk  = dhtValid && isfinite(dhtHumidity) && dhtHumidity >= 0.0f && dhtHumidity <= 100.0f;
  bool battOk = isfinite(batteryVolts) && batteryVolts >= 2.50f && batteryVolts <= 5.04f;

  uint8_t flags = 0;
  if (sensorOk)       flags |= 0x01;
  if (tempValid)      flags |= 0x02;
  if (pitchLocked)    flags |= 0x04;
  if (rollLocked)     flags |= 0x08;
  if (humOk)          flags |= 0x10;
  if (battOk)         flags |= 0x20;
  if (lowPowerActive) flags |= 0x40;
  if (dhtValid)       flags |= 0x80;

  uint8_t verExt = 0x01;
  if (usbPowerPresent) verExt |= 0x10;
  if (battCharging)    verExt |= 0x20;

  b[0] = verExt; b[1] = flags;
  put16(b, 2, clamp16(pitchCalOut * 100.0f));
  put16(b, 4, clamp16(rollCalOut * 100.0f));
  put16(b, 6, tempValid ? clamp16((tempFiltC + tempOffsetC) * 10.0f) : -990);
  put16(b, 8, (int16_t)constrain((long)lroundf(gyroMotion * 100.0f), 0L, 32767L));
  put16(b, 10, clamp16(pitchOffset * 100.0f));
  put16(b, 12, clamp16(rollOffset * 100.0f));
  put16(b, 14, (int16_t)telemSeq++);
  b[16] = (uint8_t)bleRssi;
  if (humOk) {
    uint16_t rh10 = (uint16_t)constrain((long)lroundf(dhtHumidity * 10.0f), 0L, 1000L);
    b[17] = (uint8_t)(rh10 & 0xFF);
    b[18] = (uint8_t)(rh10 >> 8);
  } else {
    b[17] = 0xFF;
    b[18] = 0xFF;
  }
  if (battOk) {
    b[19] = (uint8_t)constrain((long)lroundf((batteryVolts - 2.50f) * 100.0f), 0L, 254L);
  } else {
    b[19] = 0xFF;
  }
}

void updateConfigValue() {
  if (!chConfig) return;
  uint8_t b[7] = {
    (uint8_t)(jockeyMm & 0xFF), (uint8_t)(jockeyMm >> 8),
    (uint8_t)(trackMm & 0xFF),  (uint8_t)(trackMm >> 8),
    mapFwd, mapRight, mapUp
  };
  chConfig->write(b, 7);
}

void updateBleInfoChar() {
  if (!chInfo) return;
  char info[128];
  snprintf(info, sizeof(info),
           "fw=%s;hw=xiao-nrf52840-lsm6ds3-v2.8;name=%s;flk=%u;fp=%.2f;fr=%.2f;who=%02X",
           FW_VERSION, bleName, factoryLocked ? 1 : 0,
           factoryPitchOffset, factoryRollOffset, lastWhoAmI);
  chInfo->write((const uint8_t*)info, (uint16_t)strlen(info));
}

void onBleConnect(uint16_t connHandle) {
  bleConnected = true;
  bleConnHandle = connHandle;
  bleRssi = 0;
  bleWakePending = true;
  userActivityFlag = true;
  BLEConnection* conn = Bluefruit.Connection(connHandle);
  if (conn) conn->monitorRssi(2);
  Serial.printf("BLE connected (handle %u)\n", connHandle);
}

void onBleDisconnect(uint16_t connHandle, uint8_t reason) {
  (void)connHandle;
  bleConnected = false;
  bleConnHandle = BLE_CONN_HANDLE_INVALID;
  telemSubscribed = false;
  cmdSubscribed = false;
  bleJustDisconnected = true;
  bleAdvRestartNeeded = true;
  Serial.printf("BLE disconnected, reason 0x%02X\n", reason);
}

void onTelemCccd(uint16_t connHandle, BLECharacteristic* chr, uint16_t cccdVal) {
  (void)connHandle; (void)chr;
  telemSubscribed = (cccdVal & BLE_GATT_HVX_NOTIFICATION) != 0;
  if (telemSubscribed) bleWakePending = true;
  userActivityFlag = true;
}

void onCmdCccd(uint16_t connHandle, BLECharacteristic* chr, uint16_t cccdVal) {
  (void)connHandle; (void)chr;
  cmdSubscribed = (cccdVal & BLE_GATT_HVX_NOTIFICATION) != 0;
  userActivityFlag = true;
}

void onCmdWrite(uint16_t connHandle, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)connHandle; (void)chr;
  if (len < 1) return;
  uint8_t op = data[0];
  uint8_t argLen = (len > 1) ? (uint8_t)(len - 1) : 0;
  userActivityFlag = true;
  pushCmd(op, data + 1, argLen);
}

void onConfigWrite(uint16_t connHandle, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)connHandle; (void)chr;
  if (len < 4) return;
  uint16_t j = (uint16_t)(data[0] | (data[1] << 8));
  uint16_t t = (uint16_t)(data[2] | (data[3] << 8));
  userActivityFlag = true;
  if (j < 500 || j > 10000 || t < 500 || t > 10000) {
    configRefreshNeeded = true;
    return;
  }
  pendingCfgJockey = j;
  pendingCfgTrack = t;
  if (len >= 7 && validMap(data[4], data[5], data[6])) {
    pendingCfgFwd = data[4];
    pendingCfgRight = data[5];
    pendingCfgUp = data[6];
    pendingCfgHasMap = 1;
  } else {
    pendingCfgHasMap = 0;
  }
  memBarrier();
  pendingCfgWrite = true;
}

void startBleAdvertising(uint16_t itvlUnits) {
  if (!lvlSvc) return;
  if (Bluefruit.Advertising.isRunning()) Bluefruit.Advertising.stop();
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(*lvlSvc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.setInterval(itvlUnits, itvlUnits + 80); // units of 0.625 ms
  Bluefruit.Advertising.setFastTimeout(0);
  Bluefruit.Advertising.start(0); // Advertise indefinitely until System-OFF
  bleAdvRestartNeeded = false;
}

void startBle() {
  uint32_t idLow = NRF_FICR->DEVICEADDR[0];
  snprintf(bleName, sizeof(bleName), "LVLFORCE-XIAO-%02X%02X",
           (unsigned)((idLow >> 8) & 0xFF), (unsigned)(idLow & 0xFF));

  // Prevent Bluefruit from driving LED_BLUE with inverted polarity
  Bluefruit.autoConnLed(false);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  if (!Bluefruit.begin()) {
    Serial.println("ERROR: Bluefruit.begin() failed!");
    return;
  }
  bleStackStarted = true;
  Bluefruit.setTxPower(4); // +4 dBm max reliable power on nRF52840
  Bluefruit.setName(bleName);
  // 20-40 ms preferred connection interval -> smooth 10 Hz notifications
  Bluefruit.Periph.setConnInterval(16, 32);
  Bluefruit.Periph.setConnectCallback(onBleConnect);
  Bluefruit.Periph.setDisconnectCallback(onBleDisconnect);

  lvlSvc   = new BLEService(SVC_UUID);
  chTelem  = new BLECharacteristic(TELEM_UUID);
  chCmd    = new BLECharacteristic(CMD_UUID);
  chConfig = new BLECharacteristic(CONFIG_UUID);
  chInfo   = new BLECharacteristic(INFO_UUID);

  lvlSvc->begin();

  chTelem->setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  chTelem->setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  chTelem->setMaxLen(20);
  chTelem->setCccdWriteCallback(onTelemCccd);
  chTelem->begin();

  chCmd->setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP | CHR_PROPS_NOTIFY);
  chCmd->setPermission(SECMODE_OPEN, SECMODE_OPEN);
  chCmd->setMaxLen(20);
  chCmd->setCccdWriteCallback(onCmdCccd);
  chCmd->setWriteCallback(onCmdWrite);
  chCmd->begin();

  chConfig->setProperties(CHR_PROPS_READ | CHR_PROPS_WRITE);
  chConfig->setPermission(SECMODE_OPEN, SECMODE_OPEN);
  chConfig->setMaxLen(7);
  chConfig->setWriteCallback(onConfigWrite);
  chConfig->begin();

  chInfo->setProperties(CHR_PROPS_READ);
  chInfo->setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  chInfo->setMaxLen(128);
  chInfo->begin();

  updateBleInfoChar();
  updateConfigValue();
  uint8_t t[20]; buildTelemetry(t); telemSeq = 0; chTelem->write(t, 20);

  startBleAdvertising(BLE_ADV_ACTIVE_ITVL); // 100-150 ms active beacon
  Serial.printf("BLE advertising as %s (+4 dBm)\n", bleName);
}

// =====================================================================
// SYSTEM-OFF DEEP SLEEP (~5 uA) WITH CE09449 TOUCH WAKE ON D0
// =====================================================================
void enterDeepSleep() {
  Serial.println("Entering System-OFF deep sleep (~5 uA). Touch CE09449 (D0) to wake.");
  Serial.flush();

  ledFlash(3, 180);
  setLedState(0);

  if (Bluefruit.Advertising.isRunning()) Bluefruit.Advertising.stop();
  if (bleConnected && bleConnHandle != BLE_CONN_HANDLE_INVALID) {
    Bluefruit.disconnect(bleConnHandle);
    delay(50);
  }

  imuPowerOff();
  qspiDeepSleep();

  // Disable internal pull-up on DHT22 pin while sleeping (external pull-up holds HIGH)
  pinMode(DHT_PIN, INPUT);
  // Keep P0.14 LOW during sleep (safe if plugged into charger)
  nrf_gpio_pin_clear(VBAT_EN_NRF_PIN);

  // Wait until user lifts finger from touch pad so we don't wake immediately
  unsigned long waitStart = millis();
  while (digitalRead(TOUCH_PIN) == HIGH && (millis() - waitStart < 5000)) {
    wdtFeed();
    delay(20);
  }
  delay(50);

  // Configure D0 (P0.02) active-HIGH sense wake from System-OFF
  nrf_gpio_cfg_sense_input(TOUCH_NRF_PIN, NRF_GPIO_PIN_PULLDOWN, NRF_GPIO_PIN_SENSE_HIGH);

  sd_power_system_off();
  while (1) { __WFE(); }
}

// =====================================================================
// SETUP / LOOP
// =====================================================================
unsigned long lastSampleMs = 0, lastImuRetryMs = 0, lastActiveMs = 0, lastAdvCheckMs = 0, lastTelemMs = 0;
char serialCmdBuf[32];
uint8_t serialCmdLen = 0;

void printStatusLine() {
  const char* bleState = bleConnected ? "CONN" : (Bluefruit.Advertising.isRunning() ? "ADV" : "OFF");
  uint8_t subMask = (telemSubscribed ? 1 : 0) | (cmdSubscribed ? 2 : 0);
  Serial.printf("FACTORY lock=%u fp=%.3f fr=%.3f fmap=%u/%u/%u userP=%.3f userR=%.3f motion=%.2f who=0x%02X ",
                factoryLocked ? 1 : 0, factoryPitchOffset, factoryRollOffset,
                fMapFwd, fMapRight, fMapUp, pitchOffset, rollOffset, gyroMotion, lastWhoAmI);
  Serial.printf("vbat=%.2fV usb=%u chg=%u lp=%u ble=%s sub=%u rssi=%d ",
                batteryVolts, usbPowerPresent ? 1 : 0, battCharging ? 1 : 0,
                deepSleepActive ? 2 : (lowPowerActive ? 1 : 0),
                bleState, subMask, (int)bleRssi);
  if (dhtValid) Serial.printf("dhtT=%.1fC dhtRH=%.1f%% age=%lus err=%u\n",
                              dhtTempC, dhtHumidity, (unsigned long)((millis() - lastDhtOkMs) / 1000UL), dhtLastErr);
  else          Serial.printf("dhtT=NA dhtRH=NA dhtErr=%u bit=%u (imuT=%.1fC)\n", dhtLastErr, dhtLastBit, imuTempFiltC);
}

void enterLowPowerMode() {
  if (lowPowerActive || deepSleepActive) return;
  lowPowerActive = true;
  if (!bleConnected) startBleAdvertising(BLE_ADV_LP_ITVL); // 250-300 ms beacon
  Serial.println("10-min idle: dim low-power mode (4 Hz IMU, 15-min standby pending)");
}

void enterStandbyDeepSleep() {
  if (deepSleepActive) return;
  Serial.println("15-min idle: standby deep sleep (IMU/LED off, 1000 ms BLE beacon). Touch D0 or open app to wake.");
  Serial.flush();

  lowPowerActive = true;
  deepSleepActive = true;
  setLedState(0);
  clearReplyQueue();

  if (bleConnected && bleConnHandle != BLE_CONN_HANDLE_INVALID) {
    Bluefruit.disconnect(bleConnHandle);
    delay(60);
  }

  imuPowerOff();
  sensorOk = false;
  firstReading = true;
  rawCount = 0;
  rawIdx = 0;

  if (!bleConnected) startBleAdvertising(BLE_ADV_STANDBY_ITVL); // 1000 ms phone-wake beacon
}

void exitLowPowerMode(bool fromBleConnect) {
  bool wasLP = lowPowerActive;
  bool wasDeep = deepSleepActive;
  lowPowerActive = false;
  deepSleepActive = false;
  if (!wasLP && !wasDeep) return;

  unsigned long now = millis();
  if (wasDeep) {
    imuPowerOn();
    bool imuFound = imuWake();
    firstReading = true;
    gyroInit = false;
    stillGyroCount = 0;
    rawCount = 0;
    rawIdx = 0;
    resetSampleTimer();
    sensorOk = imuFound ? updateSensorBurst(now, SAMPLE_INTERVAL_MS * 0.001f) : false;
    if (sensorOk) updateCalibratedAngles();
    lastDhtMs = now - (DHT_INTERVAL_MS - 500UL);
    Serial.printf("Woke from standby deep sleep (imu=%u who=0x%02X)\n", sensorOk ? 1 : 0, lastWhoAmI);
  } else {
    rawCount = 0;
    rawIdx = 0;
    resetSampleTimer();
    Serial.println("Woke to full active mode");
  }

  if (!fromBleConnect && !bleConnected) startBleAdvertising(BLE_ADV_ACTIVE_ITVL);
  lastSampleMs = now;
  lastActiveMs = now;
}

void setup() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setLedState(0);

  // Immediate visual heartbeat BEFORE touching QSPI / FS / IMU / BLE
  ledFlash(3, 200); delay(120);
  ledFlash(3, 200);

  Serial.begin(115200);
  unsigned long serWait = millis();
  while (!Serial && (millis() - serWait < 1200)) delay(10);
  Serial.println("[BOOT 1] LED & Serial OK");

  dwtInitTimer();
  pinMode(TOUCH_PIN, INPUT_PULLDOWN);
  pinMode(DHT_PIN, INPUT_PULLUP);
  batteryInit();
  qspiWake();
  Serial.println("[BOOT 2] Pins, DWT & QSPI OK");

  bool fsOk = InternalFS.begin();
  Serial.printf("[BOOT 3] InternalFS=%u\n", fsOk ? 1 : 0);
  if (fsOk) {
    loadSettings();
    loadFactoryCal();
  }
  Serial.println("[BOOT 3a] Config loaded");

  imuPowerOn();
  bool imuFound = imuWake();
  Serial.printf("[BOOT 3d] imuWake=%u who=0x%02X\n", imuFound ? 1 : 0, lastWhoAmI);
  if (!imuFound) Serial.println("WARNING: LSM6DS3TR-C not found (will keep retrying)");
  delay(80);
  resetSampleTimer();
  sensorOk = imuFound ? updateSensorBurst(millis(), SAMPLE_INTERVAL_MS * 0.001f) : false;
  if (sensorOk) updateCalibratedAngles();
  Serial.printf("[BOOT 4] IMU sensorOk=%u who=0x%02X\n", sensorOk ? 1 : 0, lastWhoAmI);

  readChargeStatus();
  readBatteryVolts();
  Serial.printf("[BOOT 4a] vbat=%.2fV usb=%u chg=%u\n", batteryVolts, usbPowerPresent ? 1 : 0, battCharging ? 1 : 0);
  Serial.println("[BOOT 4b] DHT22 will start in ~1.5 s");

  Serial.printf("LVLFORCE XIAO nRF52840 Sense (%s) jockey=%u track=%u factoryLock=%u vbat=%.2fV\n",
                FW_VERSION, jockeyMm, trackMm, factoryLocked ? 1 : 0, batteryVolts);

  Serial.println("[BOOT 5] Starting BLE...");
  startBle();
  Serial.println("[BOOT 6] Ready");

  unsigned long now = millis();
  lastSampleMs = now;
  lastActiveMs = now;
  lastDhtMs = now - (DHT_INTERVAL_MS - 1200UL);
  lastBatteryMs = now;
  lastChargeMs = now;
  lastAdvCheckMs = now;
  lastTelemMs = now;

  // Enable 15 s hardware watchdog after setup completes
  wdtInit();
}

void loop() {
  wdtFeed();
  unsigned long now = millis();

  // Wake activity handling
  if (bleWakePending) {
    bleWakePending = false;
    exitLowPowerMode(true);
    lastActiveMs = now;
  }
  if (userActivityFlag) {
    userActivityFlag = false;
    exitLowPowerMode(bleConnected);
    lastActiveMs = now;
  }
  if (bleJustDisconnected) {
    bleJustDisconnected = false;
    clearReplyQueue();
    if (!deepSleepActive && !lowPowerActive) lastActiveMs = now;
  }
  if (digitalRead(TOUCH_PIN) == HIGH) {
    exitLowPowerMode(bleConnected);
    lastActiveMs = now;
  }
  // Safe BLE advertising restart & 10 s watchdog
  uint16_t targetAdvItvl = deepSleepActive ? BLE_ADV_STANDBY_ITVL
                                           : (lowPowerActive ? BLE_ADV_LP_ITVL : BLE_ADV_ACTIVE_ITVL);
  if (!bleConnected) {
    if (bleAdvRestartNeeded) {
      bleAdvRestartNeeded = false;
      startBleAdvertising(targetAdvItvl);
      lastAdvCheckMs = now;
    } else if (now - lastAdvCheckMs >= BLE_ADV_CHECK_MS) {
      lastAdvCheckMs = now;
      if (!Bluefruit.Advertising.isRunning()) {
        startBleAdvertising(targetAdvItvl);
      }
    }
  }

  // Power state machine runs even if a phone stays connected while idle (NO motion wake):
  // 0-10 min active -> 10-15 min low-power -> 15+ min standby deep sleep (D0 touch or app wakes)
  unsigned long idleMs = now - lastActiveMs;
  if (!lowPowerActive && !deepSleepActive && idleMs >= DIM_LOW_POWER_TIMEOUT_MS) {
    enterLowPowerMode();
  }
  if (!deepSleepActive && idleMs >= DEEP_SLEEP_TIMEOUT_MS) {
    enterStandbyDeepSleep();
  }

  // Apply buffered BLE config writes safely on the main loop thread
  if (pendingCfgWrite) {
    memBarrier();
    uint16_t j = pendingCfgJockey;
    uint16_t t = pendingCfgTrack;
    uint8_t hasMap = pendingCfgHasMap;
    uint8_t mf = pendingCfgFwd, mr = pendingCfgRight, mu = pendingCfgUp;
    pendingCfgWrite = false;

    bool changed = false;
    if (j != jockeyMm || t != trackMm) {
      jockeyMm = j; trackMm = t;
      changed = true;
    }
    if (hasMap && (mf != mapFwd || mr != mapRight || mu != mapUp)) {
      mapFwd = mf; mapRight = mr; mapUp = mu;
      changed = true;
      orientDirty = true;
    }
    if (changed) saveConfig();
    updateConfigValue();
  } else if (configRefreshNeeded) {
    configRefreshNeeded = false;
    updateConfigValue();
  }

  // Process deferred BLE command queue (FIFO, non-blocking)
  uint8_t cmdOp = 0, cmdArgs[8], cmdLen = 0;
  while (popCmd(cmdOp, cmdArgs, cmdLen)) {
    uint8_t op = cmdOp;
    uint8_t st = 0;
    bool defer = false;
    switch (op) {
      case CMD_TARE: tarePending = true; defer = true; break;
      case CMD_TEMPCAL: {
        int16_t t10 = (cmdLen >= 2) ? (int16_t)(cmdArgs[0] | (cmdArgs[1] << 8)) : 0;
        st = (cmdLen >= 2 && doTempCal(t10 / 10.0f)) ? 0 : 1;
        break;
      }
      case CMD_CLEAR_ZERO:
        pitchOffset = rollOffset = 0.0f; tareTempC = 25.0f; saveConfig(); break;
      case CMD_MOUNT_UP:
      case CMD_MOUNT_FWD:
        pendingMountOp = op; defer = true; break;
      case CMD_FACTORY_LOCK: {
        bool okKey = (cmdLen >= 4 && cmdArgs[0] == 'L' && cmdArgs[1] == 'V' && cmdArgs[2] == 'L' && cmdArgs[3] == '2');
        if (!okKey) { st = 5; break; }
        pendingFactoryOp = CMD_FACTORY_LOCK; defer = true; break;
      }
      case CMD_FACTORY_UNLOCK: {
        bool okKey = (cmdLen >= 4 && cmdArgs[0] == 'U' && cmdArgs[1] == 'N' && cmdArgs[2] == 'L' && cmdArgs[3] == 'K');
        if (!okKey) { st = 5; break; }
        pendingFactoryOp = CMD_FACTORY_UNLOCK; defer = true; break;
      }
      case CMD_RESTORE_OFFSETS: {
        if (cmdLen < 4) { st = 1; break; }
        int16_t p100 = (int16_t)(cmdArgs[0] | (cmdArgs[1] << 8));
        int16_t r100 = (int16_t)(cmdArgs[2] | (cmdArgs[3] << 8));
        float np = p100 / 100.0f, nr = r100 / 100.0f;
        if (!isfinite(np) || !isfinite(nr) || fabsf(np) > 90.0f || fabsf(nr) > 90.0f) { st = 1; break; }
        orientDirty = false;
        pitchOffset = np; rollOffset = nr;
        if (tempValid) tareTempC = tempFiltC + tempOffsetC;
        if (imuTempValid) tareImuTempC = imuTempFiltC;
        saveConfig();
        st = 0; break;
      }
      case CMD_REBOOT:
        reqReboot = true; actionReqMs = now; break;
      case CMD_WIFI_MODE:
      default:
        st = 0xFF; // Wi-Fi / OTA unsupported on XIAO nRF52840
    }
    if (!defer) queueReply(op, st);
  }

  // IMU burst sampling (paused while in standby deep sleep; NO motion wake)
  if (!deepSleepActive) {
    unsigned long sampInterval = lowPowerActive ? SAMPLE_INTERVAL_LP_MS : SAMPLE_INTERVAL_MS;
    if (now - lastSampleMs >= sampInterval) {
      lastSampleMs = now;
      sensorOk = updateSensorBurst(now, sampInterval * 0.001f);
      if (sensorOk) {
        updateCalibratedAngles();
      } else if (now - lastImuRetryMs >= 1000) {
        lastImuRetryMs = now;
        imuWake();
      }
    }

    // DHT22 ambient temperature + humidity every 2.0 s (5 s in low-power)
    unsigned long dhtPeriod = lowPowerActive ? 5000UL : DHT_INTERVAL_MS;
    if (now - lastDhtMs >= dhtPeriod) {
      lastDhtMs = now;
      float t = 0, h = 0;
      if (readDHT22(t, h)) {
        dhtTempC = t; dhtHumidity = h; dhtValid = true;
        lastDhtOkMs = now;
        tempFiltC = t; tempValid = true;
      } else if (dhtValid && (now - lastDhtOkMs >= DHT_STALE_FALLBACK_MS)) {
        dhtValid = false;
        dhtTempC = NAN;
        dhtHumidity = NAN;
        if (imuTempValid) {
          tempFiltC = imuTempFiltC;
          tempValid = true;
        }
      }
    }
  }

  // USB / BQ25101 charging status check every 1 s (triggers immediate voltage refresh on plug/unplug)
  if (now - lastChargeMs >= 1000UL) {
    lastChargeMs = now;
    bool prevUsb = usbPowerPresent;
    bool prevChg = battCharging;
    readChargeStatus();
    if (usbPowerPresent != prevUsb || battCharging != prevChg) {
      readBatteryVolts();
      lastBatteryMs = now;
    }
  }

  // Periodic LiPo voltage check + low-battery cutoff (protects 120 mAh cell)
  unsigned long battPeriod = usbPowerPresent ? 10000UL : BATTERY_INTERVAL_MS;
  if (now - lastBatteryMs >= battPeriod) {
    lastBatteryMs = now;
    readBatteryVolts();
    if (!usbPowerPresent && batteryVolts > 1.0f && batteryVolts < LOW_BATT_CUTOFF_V) {
      if (++lowBattCount >= 2) {
        Serial.printf("LOW BATTERY (%.2fV) -> entering System-OFF deep sleep\n", batteryVolts);
        enterDeepSleep();
      }
    } else {
      lowBattCount = 0;
    }
  }

  if (orientDirty) {
    orientDirty = false;
    pitchOffset = rollOffset = 0.0f; tareTempC = 25.0f; saveConfig();
    firstReading = true; rawCount = 0; rawIdx = 0;
    pitchLocked = rollLocked = true; pitchCalOut = rollCalOut = 0.0f;
  }

  if (tarePending) {
    tarePending = false;
    queueReply(CMD_TARE, doTare());
  }

  if (pendingFactoryOp) {
    uint8_t fop = pendingFactoryOp; pendingFactoryOp = 0;
    queueReply(fop, (fop == CMD_FACTORY_LOCK) ? doFactoryLock() : doFactoryUnlock());
  }

  if (pendingMountOp) {
    uint8_t op = pendingMountOp, ex[3], n = 0;
    pendingMountOp = 0;
    uint8_t st = doMountStep(op, ex, n);
    queueReplyEx(op, st, ex, n);
  }

  // BLE telemetry: 10 Hz active, 2 Hz in low-power (avoid redundant write() before notify())
  bool telemCanNotify = bleConnected && chTelem && telemSubscribed && chTelem->notifyEnabled();
  unsigned long telemPeriod = (telemCanNotify && !lowPowerActive) ? 100UL : 500UL;
  if (bleConnected && chTelem && (now - lastTelemMs >= telemPeriod)) {
    lastTelemMs = now;
    BLEConnection* conn = Bluefruit.Connection(bleConnHandle);
    if (conn) bleRssi = conn->getRssi();
    uint8_t t[20]; buildTelemetry(t);
    if (telemCanNotify) {
      chTelem->notify(t, 20);
    } else {
      chTelem->write(t, 20);
    }
  }

  // BLE command reply FIFO (retry safely if TX buffer momentarily busy)
  if (replyTail != replyHead && bleConnected && chCmd) {
    ReplyItem &it = replyQueue[replyTail];
    bool sent = false;
    if (cmdSubscribed && chCmd->notifyEnabled()) {
      sent = chCmd->notify(it.buf, it.len);
    } else {
      chCmd->write(it.buf, it.len);
      sent = true;
    }
    if (sent || (now - it.queuedMs >= REPLY_RETRY_TIMEOUT_MS)) {
      replyTail = (uint8_t)((replyTail + 1) % REPLY_Q_SIZE);
    }
  }

  // USB Serial bench commands
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serialCmdLen > 0) {
        serialCmdBuf[serialCmdLen] = '\0';
        if (strcmp(serialCmdBuf, "FACTORY STATUS") == 0) {
          printStatusLine();
        } else if (strcmp(serialCmdBuf, "FACTORY LOCK") == 0) {
          Serial.printf("FACTORY LOCK rc=%u\n", doFactoryLock());
        } else if (strcmp(serialCmdBuf, "FACTORY UNLOCK") == 0) {
          Serial.printf("FACTORY UNLOCK rc=%u\n", doFactoryUnlock());
        } else if (strcmp(serialCmdBuf, "SLEEP NOW") == 0) {
          enterDeepSleep();
        }
        serialCmdLen = 0;
      }
    } else if (serialCmdLen < sizeof(serialCmdBuf) - 1) {
      serialCmdBuf[serialCmdLen++] = ch;
    }
  }

  // Status LED (active-LOW onboard RGB)
  if (deepSleepActive) {
    setLedState(0); // Standby deep sleep: LED completely off
  } else if (!sensorOk) {
    setLedState(1); // Red: sensor fault
  } else if (bleConnected) {
    setLedState(2); // Green: connected
  } else if (lowPowerActive) {
    setLedState(((now % 3000) < 120) ? 3 : 0); // Brief dim blue blip every 3 s
  } else {
    setLedState(((now / 700) % 2) ? 3 : 0);    // Active blue blink
  }

  // Gentle yield to keep nRF52 CPU cool & battery-friendly
  delay(deepSleepActive ? 200 : (lowPowerActive ? 40 : 10));

  if (reqReboot && (now - actionReqMs >= 600)) {
    Serial.flush();
    delay(50);
    NVIC_SystemReset();
  }
}
