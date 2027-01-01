# LVLFORCE V2.8 (Auto-Detect XIAO nRF52840 Sense + Full V2–V2.7 C6 Compatibility)

Clean **V2.8** repository for building Android (`LVLFORCE-V2.8.apk`) and iOS (`LVLFORCE-V2.8-unsigned.ipa`) apps alongside both firmwares:

- **`firmware/LVLFORCE_V2_8_XIAO_NRF52840/LVLFORCE_V2_8_XIAO_NRF52840.ino`** — Seeed XIAO nRF52840 Sense (`FW_VERSION "V2.8-XIAO"`), LSM6DS3TR-C IMU, DHT22 temp/humidity (`D2`), CE09449 touch wake (`D0`), 120 mAh LiPo (`50 mA` safe charge, `P0.14` kept LOW), 10 min active → 10–30 min low-power → 30 min System-OFF deep sleep, 15 s WDT, 3.20 V low-battery cutoff, 20-byte backwards-compatible BLE telemetry.
- **`firmware/LVLFORCE_V2_7/LVLFORCE_V2_7.ino`** — Existing ESP32-C6 + MPU6050 firmware (unchanged, 17-byte BLE telemetry).

## App Auto-Detection (17-byte C6 vs 20-byte XIAO)
- **Standard C6 / V2–V2.7 units (17 bytes):** App hides the battery meter and extra diagnostic rows; `#sunTile` keeps showing the phone sun/elevation view.
- **XIAO nRF52840 Sense (`V2.8-XIAO`, 20 bytes):** App automatically displays the mirrored 12-bar battery meter right of the compass (`% · V`), switches `#sunTile` to sensor temp + `RH %` (leaving the Sun page untouched on phone GPS/Open-Meteo), and shows **Battery, Ambient Temp, Humidity, Temp Source, and Power Mode** in Live Unit Diagnostics.

## Build Outputs (GitHub Actions)
- `LVLFORCE-V2.8.apk`
- `LVLFORCE-V2.8-unsigned.ipa`
- `LVLFORCE_V2_7.bin` (ESP32-C6 OTA firmware)
