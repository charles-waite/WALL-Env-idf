# WALL-Env ESP-IDF Environmental Sensor

### A compact, Matter-over-Thread environmental monitoring module built around ESP32-C6 boards and a Bosch BME680 sensor. 
It is compatible with both **Apple Home** and **Home Assistant** but requires a Thread-capable Matter controller in order to work. Apple TV 4K (2nd/3rd Gen Wi-Fi+Ethernet), HomePod (2nd Gen), and HomePod mini are all compatible.

This repository is a rewrite of the earlier [Arduino/ESP-IDF WALL-Env firmware](https://github.com/charles-waite/ESP32-Matter-Environmental-Sensor) using native ESP-IDF + esp-matter. The goal is a cleaner codebase with better Matter integration, support for Matter over Thread, board-specific build outputs, and OTA firmware update support.



## 📦 Overview

WALL-Env measures indoor environmental conditions using a Bosch BME680 with Bosch's BSEC2 library calculating accurate sensor data. The device publishes temperature, relative humidity, atmospheric pressure, air quality, CO2 equivalent, and TVOC through Matter over Thread.

Optional support for a 1.3" SH1106 OLED connected via I2C shows commissioning and local status. When the device is uncommissioned, the OLED displays the Matter QR code for 60 seconds after the boot splash, then shows standalone sensor readings without a clock or date. No controller or network is required for local readings.

The firmware is Thread-only. BLE is used for Matter commissioning using an iPhone or iPad using Apple Home or the Home Assistant app. Sensor data and communication runs over Thread.



## 🧰 Hardware

| Component | Description / Notes |
|-----------------|---------------|
| **Seeed Studio XIAO ESP32-C6** | Primary board target. Uses 4 MB flash and default XIAO-style I2C pins. |
| *OR* | | 
| **Generic ESP32-C6 Supermini** | Secondary board profile with separate I2C pins and Product ID. |
| **Bosch BME680** | Environmental sensor used with BSEC2 for compensated temperature, humidity, atmospheric pressure, s-IAQ, eCO2, and bVOC/TVOC. Connected over I2C at `0x77`. |
| **Optional: 1.3" OLED display"** | Local display connected over I2C at `0x3C`. Current driver assumes a 128x64 panel with a 2-pixel SH1106 column offset. |
| **Standard Apple 5w USB charger** | Designed for always-on USB power. The firmware configures the node as Thread router-capable. |

###Default XIAO wiring

| XIAO ESP32-C6 Pin | Signal |
|--------------------|---------|
| GPIO22 / D4 | SDA |
| GPIO23 / D5 | SCL |
| 3V3 | 3.3 V out |
| GND | Ground |
###Default Supermini wiring

| Supermini Pin | Signal |
|------------------|---------|
| GPIO0 | SDA |
| GPIO1 | SCL |
| 3V3 | 3.3 V out |
| GND | Ground |



##🧩 Firmware & Tooling

The firmware uses native **ESP-IDF**, Espressif **esp-matter**, OpenThread, and Bosch **BSEC2**. Arduino is not used.

**Core features**

- Matter over Thread, with BLE commissioning.
- Thread router-capable configuration for mains-powered operation.
- BME680 sensor providing accurate Temperature, Humidity, Air Quality, CO2 concentration, and TVOC measurements.
- Accuraacty compensation done via BSEC2 in low-power mode.
- Matter Time Synchronization for automated time sync.
- Partial Matter OTA support.
- BSEC2 compensation state saves to internal storage.
- Temperature calibration configurable via Serial.
- Optional 1.3" OLED UI with commissioning QR code, live sensor data, bitmap graphic support, time-based dimming and configurable display-off schedule.
- Serial diagnostics and commands over USB Serial/JTAG.

**Key project files**

| Path | Purpose |
|------|---------|
| `main/app_main.cpp` | Matter node setup, endpoint creation, Thread setup, OTA requestor, serial commands. |
| `main/drivers/bsec2_app.cpp` | BSEC2 startup, BME680 I2C glue, BSEC state persistence, Matter sensor publishing, temperature profiles. |
| `main/drivers/oled_sh1106.cpp` | SH1106 OLED UI, QR rendering, time display, quiet-hours display control, Kirby/sensor rotation. |
| `main/chip_project_config.h` | Matter vendor/product identity and software/hardware version strings. |
| `wall_env.zap` | Local ZAP data model source. |
| `main/zap-generated/` | Generated Matter data model artifacts. |
| `sdkconfig.defaults` | Primary XIAO defaults and shared Matter/Thread/OLED settings. |
| `sdkconfig.boards/supermini.defaults` | Supermini board overlay. |
| `partitions.csv` | OTA-capable 4 MB ESP32-C6 partition table. |

**Managed and local components**

- `managed_components/espressif__esp_matter`
- `managed_components/espressif__button`
- `components/bsec2`
- `components/BME68x_Sensor_library`
- `components/app_reset`


## 🧱 3D Printed Enclosure

The enclosure files are kept in `enclosure/`. These STL files are intended to take a standard 5W Apple USB charger with an integrated mount for a male USB-A plug that can be wired to a small male usb-C plug to the board. Serial and firmware updates can be managed through this usb-A plug using a female to male adapter. The lids are designed to securely attach using 3x2mm neodymium magnets embedded in the case and lid itself.

**Current files**
Main enclosure body:
- `enclosure/Main Housing - Main Housing.stl`

- `enclosure/Solid Lid - Lid - Solid.stl`

> The OLED case lid and OLED retaining bracket designs are still a work in progress and are intentionally not treated as final release assets yet. Will be comleted and released very soon!



## 🔌 Build, Flash, Monitor

To aid in build and evnironment setup, there are a number of helper scripts included in the `tools/` directory. They set the ESP-IDF environment, use the correct build directories, enable ccache when available, add heartbeat logging for long builds, and avoid overlapping `idf.py` runs.

**XIAO ESP32-C6**

```sh
tools/set-target-esp32c6.sh
tools/build.sh
tools/idf.sh flash
tools/idf.sh monitor --no-reset
```

The XIAO build output is:

```text
builds/xiao_esp32c6/wall_env_idf.bin
```

**Generic ESP32-C6 Supermini**

```sh
tools/set-target-esp32c6-supermini.sh
tools/build-supermini.sh
tools/flash-supermini.sh
```

The Supermini build output is:

```text
builds/supermini_esp32c6/wall_env_idf.bin
```

**Flash an already-built image without rebuilding**

```sh
tools/idf.sh flash-bin
```

This uses the existing build artifacts and skips CMake/Ninja rebuild checks.



## 📡 Matter, Thread, and Endpoints

The device is commissioned over BLE and then operates over Thread. Wi-Fi station/AP support is disabled in project defaults.

The active runtime sensor endpoint layout is:

| Endpoint | Device / Purpose | Main clusters |
|----------|------------------|---------------|
| `0` | Root Node | Basic Information, Descriptor, Access Control, Time Synchronization, OTA Requestor support. |
| `1` | Temperature Sensor | Temperature Measurement. |
| `2` | Humidity Sensor | Relative Humidity Measurement. |
| `3` | Air Quality Sensor | Air Quality, Carbon Dioxide Concentration Measurement, TVOC Concentration Measurement. |
| `4` | Pressure Sensor | Pressure Measurement (local atmospheric pressure in 0.1 kPa increments). |

All sensor endpoints are created before commissioning. Air Quality starts at `Unknown` while BSEC calibrates. To allow Home Assistant to discover the gas sensors on its first interview, the device starts with temporary values of 500 ppm eCO2 and 0 ppm TVOC. Each placeholder is replaced by that sensor's first reading at BSEC accuracy 1 or higher. Pressure reports from the first valid BME680 sample independently of gas calibration. Which readings appear in the app depends on the Matter controller.

ZAP artifacts live in `wall_env.zap` and `main/zap-generated/`. Runtime code still creates the sensor endpoints explicitly where that has produced the best controller behavior, especially in Apple Home and Home Assistant.

The firmware prints onboarding QR and manual pairing codes on every boot. If an OLED is present and the device is uncommissioned, the QR code is shown for 60 seconds after the splash. This display timeout does not change the Matter commissioning window; rebooting an uncommissioned device gives another 60-second QR display opportunity.



## 🕒 Time and Display Behavior

Matter Time Synchronization is enabled and will allow the device to set an accurate time using your Matter controller. Time sync can take quite a while to activate cold boot or recommissioning, so the OLED treats unverified time values as unsynced until it confirms a successful time sync has occurred.

WALL-Env grants authenticated peers on each shared Matter fabric read access to its Time Synchronization cluster (`0x0038`, endpoint `0`). The firmware installs the grant on existing and newly joined fabrics when an ACL slot is available. A fabric administrator can revoke the grant, and revocation persists across reboots.

To use WALL-Env as a trusted time source, a commissioner or fabric administrator invokes `SetTrustedTimeSource` on a compatible receiving device with WALL-Env's node ID on that fabric and endpoint `0`. That device can then read `UTCTime` and `Granularity` directly from WALL-Env. The Thread router role only provides network transport. WALL-Env needs valid time of its own before it can serve a usable timestamp, including after a cold boot.

OLED behavior:

- Boot splash for `CONFIG_WALL_ENV_OLED_SPLASH_MS` milliseconds, with a centered third line showing the built firmware version as `vX.Y.Z`.
- While uncommissioned: QR-only screen for 60 seconds after the splash, then continuous standalone sensor data without time/date or bitmap rotation. Completing commissioning switches immediately to the commissioned data page; removing the last fabric starts a fresh QR interval.
- After commissioning, sensor data with time and date is displayed continuously by default.
- Optional Kirby/bitmap rotation is controlled by `CONFIG_WALL_ENV_OLED_BITMAP_ALTERNATE_DEFAULT` (default off) under Example Configuration. When enabled, the display alternates 15 seconds of bitmap with 15 seconds of sensor data; the durations remain configurable. The artwork and rotation code are retained, and `oled alt on` / `oled alt off` can change rotation for the current boot.
- Both modes share four rows: a status/time header and divider, whole-degree temperature in F with a raised degree dot and whole-percent humidity, air-quality category, and compact `CO2` / `VOC` readings. The category row uses `AirQuality:` with `Good`, `Fair`, `Moderate`, `Poor`, `VeryPoor`, or `Ext.Poor`; all category rows fit within 21 characters. Standalone uses `Standalone Mode` in the header; commissioned use retains date/time.
- CO2 is limited to four numeric digits. VOC uses four numeric digits plus a decimal point when needed: three decimals below 10, two below 100, one below 1000, and whole numbers above that. Readings that round above 9999 display `HI`; they are never truncated or clamped to a misleading value. Gas values are in ppm; CO2 and VOC remain BSEC equivalent estimates despite the simplified display labels.
- Each gas reading has its own accuracy: values below accuracy 2 are prefixed with `~`; accuracy 2 or 3 removes it. Missing readings display `~`. An unknown air-quality category (including before the first reading and at accuracy 0) displays `Calibrating Sensor.` on the AQ row, cycling through one, two, and three dots at one-second intervals. At accuracy 1, 2, or 3, the row shows `AirQuality:` followed by the category without a tilde. Numeric IAQ is omitted to match the compact layout. Matter publishing thresholds and calibration/state persistence are unchanged.
- The commissioned header shows time/date only when the calendar is valid; otherwise it shows `Time not synced`.
- Quiet hours turn the commissioned display off from `CONFIG_WALL_ENV_OLED_QUIET_HOUR_START` to `CONFIG_WALL_ENV_OLED_QUIET_HOUR_END` when time is valid. Uncommissioned mode stays on at fixed 50% contrast (`0x7F`), including the QR page, regardless of any retained clock value. Commissioned time-based contrast adjustment still requires valid time.

Current default quiet hours:

```text
Screen Off: 10:00 PM local time
Screen On:  6:00 AM local time
```



## 🧪 Sensor Calibration and State

BSEC2 state is restored from NVS on boot and saved periodically after IAQ accuracy reaches the configured threshold. This helps IAQ and gas-derived outputs recover faster after normal reboots.

Temperature calibration is selected through persistent serial profiles:

```text
profile v1
profile v2
profile custom <offsetC>
```

**Profile v1** is deprecated and designed for the prior V1 enclosure design. 

**Profile v2** is *enabled by default* and is intended for the V2 enclosure design with better airflow and thus lower temperature compensation. 

**Profile Custom** allows you to set a custom offset. A positive integer results in a lower temperature reading. ie. `profile custom 5` will result in a raw measured temperature of 50°C to display as 45° C. The temperature offset will alter the BSEC compensation values for RH and IAQ across the board and is critical to overall accuracy.

The selected offset profile or custom value survives normal reboot, firmware flash, and Matter decommissioning. It is only cleared by erase-flash.

There is no significant difference in measured temperature with or without the OLED installed.




## ⌨️ Serial Commands

Use `tools/idf.sh monitor --no-reset` from an interactive terminal, then type commands into the serial monitor.

```text
help
decom
decommission
factoryreset
reset
profile
profile v1
profile v2
profile custom <offsetC>
thdiag
threaddiag
```

`decom` and `decommission` removes Matter fabrics and schedules a reboot so stale operational sessions and discovery state are cleared.



### Matter temperature sharing

The standard XIAO ESP32-C6 and Supermini firmware enables temperature sharing on every Matter fabric the sensor joins, including fabrics already stored on the device. Authenticated peers on a shared fabric can read or subscribe to the Temperature Measurement cluster. Mini Matter Weather Station can subscribe directly when it shares a fabric with the sensor.

The firmware creates a single `View` entry per fabric, scoped to the temperature endpoint and cluster. A fabric administrator can revoke it. Over USB serial, use `temp_share` to list local fabric indices, vendor IDs, and sharing status. Use `temp_share off <fabric-index>` to remove matching entries, or `temp_share on <fabric-index>` to restore access manually. Revocation survives a reboot. Removing the fabric clears its sharing record.


For custom firmware, set `CONFIG_WALL_ENV_TEMPERATURE_SHARING=n` to turn off automatic sharing. When installed with device settings intact, that build removes the grants it can identify as firmware-managed and preserves existing and administrator-managed grants. Diagnostic builds (`CONFIG_WALL_ENV_DIAGNOSTIC_BUILD=y`) always enable automatic sharing.


## 🔄 OTA Update and Release Packaging

The current partition table uses dual OTA slots on 4 MB ESP32-C6 modules and is the same for both the XIAO and generic Supermini Boards: 

```text
ota_0: 0x20000,  0x1E0000
ota_1: 0x200000, 0x1E0000
```

Before building a release or OTA image, update the firmware version with:

```sh
./tools/update-version.sh
```

The script prompts for a semantic version in `X.Y.Z` format, then updates the version fields used by ESP-IDF and Matter:

- `CMakeLists.txt` `PROJECT_VER`
- `CMakeLists.txt` `PROJECT_VER_NUMBER`
- `main/chip_project_config.h` `CHIP_DEVICE_CONFIG_DEVICE_SOFTWARE_VERSION_STRING`

`PROJECT_VER_NUMBER` is calculated automatically using:

```text
major * 10000 + minor * 100 + patch
```

For example, `1.3.3` becomes `10303`. After changing the version, rebuild each board profile so the generated firmware, OTA headers, and release artifacts all carry the same version.

Build Matter OTA images with:

```sh
./tools/build-ota.sh xiao

./tools/build-ota.sh supermini
```

The OTA script:

- Builds the selected board profile.
- Checks app size against the OTA slot with a 10% free-space margin.
- Wraps the app binary with the Matter OTA image header.
- Emits the `.ota` file and Home Assistant Matter Server local OTA `.json`.
- Uses board-specific Product IDs so XIAO and Supermini updates do not cross-apply.
- Fails if the compiled Matter software version does not match the version from `CMakeLists.txt` and `main/chip_project_config.h`.

Package a full "flash one file" image with:

```sh
./tools/package-release.sh xiao
./tools/package-release.sh supermini
```

`package-release.sh` reads the default version from `CMakeLists.txt` and writes merged full-flash images under `builds/releases/<version>/`.

Release and OTA process notes live in:

- `docs/matter_ota_requestor.md`
- `docs/matter_ota_release_policy.md`



## 🆔 Device Identity

Matter identity values are configured through `main/chip_project_config.h`, `sdkconfig.defaults`, and board overlays.

Current development IDs:

| Target | Vendor ID | Product ID |
|--------|-----------|------------|
| XIAO ESP32-C6 | `0xFFF1` | `0x8000` |
| Generic ESP32-C6 Supermini | `0xFFF1` | `0x8001` |

`0xFFF1` is a test Vendor ID. Do not use the development VID/PIDs for production distribution.

Version source of truth is updated through `tools/update-version.sh`, which keeps the CMake and Matter identity fields aligned:

```text
PROJECT_VER
PROJECT_VER_NUMBER
CHIP_DEVICE_CONFIG_DEVICE_SOFTWARE_VERSION_STRING
```

The Matter software version number uses:

```text
major * 10000 + minor * 100 + patch
```



## 🗂️ Repository Layout

| Path | Contents |
|------|----------|
| `main/` | App logic, Matter integration, generated ZAP sources, OLED and sensor drivers. |
| `components/` | Local BSEC2/BME68x/app reset components. |
| `managed_components/` | ESP-IDF component manager dependencies. |
| `tools/` | Build, flash, target, OTA, release, version, and ZAP helper scripts. |
| `docs/` | OTA release policy and requestor runbook. |
| `reference/` | Datasheets, board pinouts, legacy notes, and diagnostics references. |
| `enclosure/` | Current STL enclosure assets. |
| `builds/` | Board-specific build outputs. |

---


MIT License © 2025 [CP Waite](https://github.com/charles-waite)
