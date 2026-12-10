# VRXFILE-FW-TWatch-S3 (v2.0.0)

Alternative modular Arduino firmware (`VRXFILE-FW-TWatch-S3.ino` + all 60 application `.h` modules + `boot_splash_manul.h`, **62 files total**) for the **LILYGO T-Watch S3 Plus** smartwatch, created with **Google AI Studio (Neon 4)**. It provides a flicker-free 240×240 graphical interface (automatically offloaded to PSRAM when available), true ESP32-S3 Light Sleep with stationary-safe hardware step counting, **11 UI languages**, **10 color themes**, and **60 built-in applications** across **7 main menu pages** — covering timekeeping, multi-calendar systems, GNSS telemetry & UBX diagnostics, RF/SDR spectrum analysis (Wi-Fi, GPS L1, LoRa Sub-GHz), Wi-Fi CSI motion sensing, Wi-Fi SoftAP, NASA DSCOVR EPIC satellite imagery, Bluetooth HID wireless peripherals, acoustic/vibration FFT spectrometry, real-time PDM microphone **DTMF** & **Morse** decoders, electronics calculators, scientific references (including the **Standard Model** of elementary particles), weather, emergency utilities, and classic board & arcade games.

## Build & Installation

### Requirements

* **Arduino IDE** with the **ESP32** board support package (compatible with both ESP32 Arduino Core 3.x / ESP-IDF v5 and Core 2.x).
* Place `VRXFILE-FW-TWatch-S3.ino` and all **61 `.h` header files** (`60 app_*.h` modules + `boot_splash_manul.h`) together in the same sketch folder (`VRXFILE-FW-TWatch-S3/`).
* External libraries installed via the Arduino IDE **Library Manager**:
  1. **LovyanGFX** (by `lovyan03`) — *required*
  2. **TinyGPSPlus** (by `Mikal Hart`) — *required*
  3. **SensorLib** (by `Lewis He`) — *optional* (enables Bosch BMA423 hardware ASIC pedometer microcode; if absent, the firmware automatically uses raw I2C + 25 Hz BMA423 hardware FIFO step counting during Light Sleep)

### Sketch File Structure (62 Files)

| File | Responsibility |
| --- | --- |
| `VRXFILE-FW-TWatch-S3.ino` | Core runtime, AXP2101 PMU & Light Sleep controller, display/touch/I2S/radio drivers, status bar, 7-page main menu, and modular app dispatchers |
| `boot_splash_manul.h` | Embedded 240×240 baseline JPEG boot splash image (Manul, `BOOT_SPLASH_MANUL_JPG`, 15,325 bytes in `PROGMEM`) |
| `app_about_firmware.h` | Firmware metadata and author information screen |
| `app_accel_sensor.h` | Real-time 3-axis (`X/Y/Z`) BMA423 acceleration chart |
| `app_accel_spectrometer.h` | 200 Hz BMA423 128-pt vibration FFT spectrometer and waterfall |
| `app_alarm.h` | Dual independent alarms with Snooze and wake-on-alert modal |
| `app_arkanoid.h` | Classic Arkanoid brick-breaker (5×9 bricks, paddle angle physics, 3 lives, multi-level progression) |
| `app_ascii_table.h` | Full 0–255 ASCII + Windows-1251 Cyrillic character table |
| `app_bt_keyboard.h` | Full 104-key BLE HID keyboard (`T-Watch S3 KB`) across 8 pages with sticky modifiers & host LEDs |
| `app_bt_mouse.h` | BLE HID tilt air mouse (`T-Watch S3 Mouse`) driven by BMA423 at 40 Hz with scroll wheel & buttons |
| `app_bt_presenter.h` | Single-screen BLE HID presentation slide clicker (`T-Watch S3 Pres`, 9 slide controls) |
| `app_bt_scan.h` | Non-blocking asynchronous 3 s BLE 5.0 scanner with Wi-Fi coexistence |
| `app_calc.h` | 5-page scientific calculator (`F`–`F4`) & signed BIN/OCT/DEC/HEX converter (`F5`) |
| `app_calendar.h` | 5-system multi-calendar (Gregorian, Julian, Islamic, Persian, Hebrew via JDN) |
| `app_checkers.h` | 8×8 Checkers (Draughts) with mandatory jumps, multi-jump chains, kings, and AI / 2P modes |
| `app_chess.h` | Full-rules 8×8 Chess (check/checkmate/stalemate, castling, en passant, promotion, AI / 2P) |
| `app_clock.h` | PCF8563 RTC viewer/editor with one-tap GPS and NTP sync |
| `app_color_table.h` | 32-color RGB / CMYK / HEX / RGB565 reference table with detail modal |
| `app_dtmf_decoder.h` | Real-time PDM microphone 8-frequency Goertzel DTMF decoder (`0–9, A–D, *, #`) |
| `app_dtmf_table.h` | Interactive ITU-T Q.23 16-key DTMF frequency table with dual-tone audio playback |
| `app_earth_sat.h` | Interactive 3D Earth globe with GPS pin and J2 orbital tracking (Kinosputnik & ISS) |
| `app_flappy_bird.h` | Flappy Bird arcade with parallax night sky, dynamic green pipes, READY hover start, medals, and best score |
| `app_flashlight.h` | 8-color screen floodlight with independent brightness slider and sleep inhibit |
| `app_food_additives.h` | Offline directory of 100 food E-additives (`E100–E967`) with hazard ratings |
| `app_gps.h` | 5-page MIA-M10Q GNSS monitor (Telemetry, Skyplot, SNR, UBX-MON-VER/RF, UBX-NAV-STATUS) + UBX parser |
| `app_gps_sdr.h` | GNSS L1 spectrum analyzer & waterfall via `UBX-MON-SPAN` (`0x0A 0x31`) |
| `app_hosts_scan.h` | Non-blocking `/24` LAN ARP scanner with NetBIOS, OUI vendor, RTT, and TCP port probes |
| `app_inclinometer.h` | 20 Hz dual-axis digital bubble level with ±1.5° level indicator |
| `app_ir.h` | LEDC infrared remote control (33/36/38 kHz, NEC / RC-5 / RC-6) |
| `app_lora_sdr.h` | Sub-GHz LoRa spectrum analyzer & waterfall via bare-metal SX1262 SPI (`GetRssiInst`) |
| `app_morse_code.h` | 87-character Morse code reference (`EN`/`RU`/`0–9`/`SYM`) with 800 Hz CW playback |
| `app_morse_decoder.h` | Real-time PDM microphone adaptive Morse decoder with `EN`/`RU` language toggle |
| `app_nasa_epic.h` | NASA DSCOVR EPIC Earth satellite photo viewer (`natural`/`aerosol`/`cloud`) in PSRAM |
| `app_note_chart.h` | Equal-temperament (`A4 = 440 Hz`) musical note chart (`C0–B8`) with MAX98357A preview tone |
| `app_pacman.h` | 15×15 Pac-Man maze with pellets, power pellets, 4 colored ghosts, warp tunnel, and 3 lives |
| `app_paint.h` | 120×86 pixel editor with 4 brush types and Flash persistence |
| `app_pcb_trace.h` | IPC-2221 PCB trace width calculator (`EXT`/`INT`, `mm`/`mil`, 10 cm resistance & voltage drop) |
| `app_periodic_table.h` | 4-page 118-element Periodic Table with property cards |
| `app_resistor_table.h` | Interactive IEC 60062 12-color reference and 4-band / 5-band axial resistor decoder |
| `app_settings.h` | 12-item system settings UI, radio power gating, and NVS Flash persistence (`watch_cfg`) |
| `app_sos_signal.h` | Synchronized ITU SOS beacon (2400 Hz tone, 100% strobe, DRV2605L vibration) |
| `app_sound_generator.h` | 20 Hz–12 kHz 6-waveform MAX98357A I2S synthesizer |
| `app_sound_spectrometer.h` | 16 kHz PDM mic 256-pt FFT acoustic spectrometer and Spectroid waterfall |
| `app_space_invaders.h` | Space Invaders arcade with 4×7 alien formation, Mystery UFO, 3 destructible shields, and wave progression |
| `app_standard_model.h` | Interactive Standard Model of Elementary Particles (17 particles, cards, Forces & Legend) |
| `app_step_counter.h` | Stationary-safe BMA423 ASIC / 25 Hz Light Sleep FIFO pedometer and Flash persistence |
| `app_stopwatch.h` | 0.01 s background-capable stopwatch |
| `app_sun_activity.h` | NOAA SWPC space weather client using PSRAM file/HTTP buffers (`Kp`, `R/S/G`, `F10.7`, `Dst`) |
| `app_system_info.h` | 23-row system & AXP2101 telemetry viewer (+ 6 live GNSS UBX rows when GPS power is ON) |
| `app_temp_sensor.h` | Triple live temperature monitor (ESP32, BMA423, AXP2101) in `°C`/`K`/`°F` |
| `app_tetris.h` | Classic 10×20 Tetris game with wall-kick rotation, ghost piece, and 15 levels |
| `app_timer.h` | Background countdown timer (`23:59:59`) with wake-on-finish alert modal |
| `app_voltage_divider.h` | Interactive resistive voltage divider calculator (`Vin`/`R1`/`R2`, schematic, `Vout`, `I`, `P`) |
| `app_weather.h` | WeatherAPI client with 32 KB streaming PSRAM buffer, 7-day forecast, and astronomy |
| `app_wifi_analyzer.h` | Real-time 2.4 GHz Wi-Fi channel occupancy analyzer (Ch 1–11) |
| `app_wifi_ap.h` | Wi-Fi SoftAP hotspot manager with NVS credentials/channel and client sleep guard |
| `app_wifi_connect.h` | Wi-Fi AP scanner (up to 32 APs), 4-page keyboard, and LIFO Flash credential saver |
| `app_wifi_csi.h` | Wi-Fi CSI motion detector (`Promiscuous` / `STA` modes, 52 LLTF subcarriers, baseline calibration) |
| `app_wifi_info.h` | 14-metric active Wi-Fi diagnostic viewer with internet probe and OUI lookup |
| `app_wifi_jam.h` | Promiscuous-mode Deauth/Disassoc jamming detector (Ch 1–11, 0–250 pkt/s) |
| `app_wifi_list.h` | Saved Wi-Fi network manager (up to 64 networks, connect/delete) |
| `app_wifi_sdr.h` | 2.4 GHz promiscuous Wi-Fi SDR spectrum analyzer & 48-row waterfall (Ch 1–13, `SCAN`/`LOCK`) |

### Pre-Build Configuration

> **WeatherAPI Key Required:** For the **Weather** application to work properly, generate your own API key on WeatherAPI and set it in the `WEATHER_API_KEY` constant inside `VRXFILE-FW-TWatch-S3.ino` before compiling:
>
> ```cpp
> #define WEATHER_API_KEY "YOUR_WEATHERAPI_KEY"
> ```

### First Boot

On startup, the firmware loads saved settings from Flash (including CPU frequency `80/160/240 MHz`, LoRa regional band, UI language, and color style), initializes the AXP2101 PMU rails, brings up the ST7789V display (with PSRAM framebuffer offload), and displays the 240×240 JPEG boot splash screen (Manul, stored in `boot_splash_manul.h`) for **1 second** while buzzing the DRV2605L haptic motor for **250 ms**. Simultaneously, it initializes the BMA423 accelerometer & pedometer, IR LEDC transmitter, FT6236/FT6336U touch controller, MIA-M10Q GPS (38400 baud, NMEA + UBX), temperature sensors (ESP32, BMA423, AXP2101), and Wi-Fi stack (if enabled), then opens Page 1 of the main menu.

## Hardware Pinout (T-Watch S3 Plus)

| Component | Bus / Address | GPIO Pins | Notes |
| --- | --- | --- | --- |
| **ST7789V** Display (240×240) | SPI2 (3-wire DMA) | MOSI: 13, SCLK: 18, DC: 38, CS: 12, BL: 45 | 40 MHz write, 12 kHz PWM backlight, PSRAM sprite |
| **AXP2101** PMU | I2C0 (`0x34`) | SDA: 10, SCL: 11 | 3.3 V LDO rails, charge current, fuel gauge, die temp |
| **PCF8563** RTC | I2C0 (`0x51`) | SDA: 10, SCL: 11 | 1 Hz polling |
| **BMA423** Accelerometer | I2C0 (`0x18`/`0x19`) | SDA: 10, SCL: 11, INT1: 14 | 50 Hz active / 25 Hz sleep FIFO / 200 Hz FFT, temp sensor, tilt wake |
| **DRV2605L** Haptic Driver | I2C0 (`0x5A`) | SDA: 10, SCL: 11 | 3.0 V ERM 0827 motor (Open-Loop RTP) |
| **FT6236 / FT6336U** Touch | I2C1 (`0x38`) | SDA: 39, SCL: 40, INT: 16 | 60 Hz active / Monitor mode in Light Sleep, reg. `0x80` (30–80) |
| **MIA-M10Q** GNSS | UART1 (`8N1`) | RX: 41, TX: 42, PPS: 0 | Fixed 38400 baud, NMEA 0183 + UBX binary (`BLDO1` rail) |
| **SX1262** LoRa Transceiver | SPI (`HSPI`) | SCLK: 3, MISO: 4, MOSI: 1, CS: 5, BUSY: 7, RST: 8, DIO1: 9 | Bare-metal `<SPI.h>` RSSI sweep (`ALDO4` rail), 433/868/915/920 MHz |
| **IO0 Side / Boot Button** | GPIO (active LOW) | IO0: 0 | Instant Light Sleep / Wake toggle (shared with GPS PPS) |
| **IR12-21C** IR Emitter | LEDC (T1 / Ch2) | TX: 2 | 33 / 36 / 38 kHz carrier (NEC, RC-5, RC-6) |
| **SPM1423HM4H-B** PDM Mic | I2S0 (PDM RX) | CLK: 44, DATA: 47 | 16 kHz, 16-bit mono |
| **MAX98357A** Speaker Amp | I2S1 (STD TX) | BCK: 48, WS: 15, DOUT: 46 | 22050 Hz, 16-bit stereo (Core 0 task) |

## Navigation, Light Sleep & Flash Storage

* **Menu Navigation & Power-Gated Icons:** **7 pages** of hexagonal icons (3×3 grid, **60 active apps**: Pages 1–6 are completely full with 9 apps each, and Page 7 hosts 6 classic board & arcade games). Top-left/top-right arrows switch pages; inside apps, the top-left red **X** returns to the main menu. Disabling **GPS power** in Settings automatically grays out and locks **GPS** and **GPS SDR**; disabling **LoRa power** locks **Lora SDR**; disabling **Wi-Fi** locks all 12 Wi-Fi-dependent apps (*Wi-Fi connect/list/analyzer/info/jam/SDR/CSI/AP*, *Hosts scan*, *Weather*, *Sun activity*, *NASA EPIC photo*) as well as the *Wi-Fi autoconnect* toggle.
* **Backlight, Light Sleep & Wake:** Active brightness (5%–100%, default 94%) dims by 50% after 10 s and enters true **ESP32-S3 Light Sleep** (`BL_STATE_OFF`) after the configured timeout (default 30 s; `0 s` = always on; saving a non-zero timeout via **OK** uses wrap-safe idle timing and keeps the screen awake for the full configured duration) or on pressing the **IO0 hardware button**. During Light Sleep, unused AXP2101 rails (`DLDO1`, `ALDO4`, `BLDO2`) are gated off while `BLDO1` (GPS) stays powered only if enabled in Settings. Wake sources are independently configurable in *Settings → Wake condition*: **Touch** (`2x`/`3x TAP`), **BMA423** (`INT1` motion/tilt), and **IO0 Button**.
* **Stationary-Safe Sleep-Mode Step Counting:** Steps continue counting during ESP32-S3 Light Sleep — either autonomously inside the BMA423 hardware ASIC pedometer (when `SensorLib` is installed) or via the BMA423 1024-byte 25 Hz XYZ hardware FIFO drained silently every 4 s via RTC timer wake (`ESP_SLEEP_WAKEUP_TIMER`). Before draining the FIFO, the firmware exits `adv_power_save` (`600 µs` datasheet settle + chip ID verification), filters out `0x8000` over-read sentinel and glitch frames, applies a stationary batch gate (`< 0.22g` span), and requires 3 consecutive rhythmic steps before committing — eliminating phantom step counts when the watch rests motionless on a table.
* **Background Tasks:** Continuous 1 Hz RTC/battery/triple-temp polling, BMA423 step counting, GPS NMEA + UBX parsing, 2 alarms + countdown timer monitoring, and 60 s Wi-Fi auto-reconnect (paused during scanning, BLE HID, Wi-Fi AP, and SDR/CSI modes).
* **Flash Persistence (`Preferences`):** `watch_cfg` (all 12 system settings, step count auto-saved every 10 min, Weather & NASA EPIC location/layer settings, Wi-Fi AP SSID/password/channel, alarms/timer), `wifi_creds` (up to 64 networks in LIFO order), and `paint_img` (120×86 4-bit canvas).

## Built-in Applications (60 Total)

### Page 1 — Utilities & Navigation

* **Calendar:** Multi-system calendar (`2000–2099`) with top-right switcher across **5 calendars** (Gregorian, Julian, Islamic/Hijri, Persian/Solar Hijri, and Hebrew via JDN).
* **Calc:** 5-page scientific calculator (`F`–`F5`) with 12-digit precision, `±∞`, complex roots, factorials, trig/hyperbolic/inverse hyperbolic functions, `rnd`, and a **BIN/OCT/DEC/HEX number base converter** (`F5`).
* **Clock:** RTC viewer/editor (`UTC-12`..`UTC+14`) with one-tap **GPS** and **NTP** (`pool.ntp.org` / `time.nist.gov`) sync.
* **GPS:** **5-page** GNSS monitor — `1/5` Telemetry + HDOP, `2/5` Polar Skyplot (GPS/GLONASS/Galileo/BeiDou), `3/5` SNR Bar Chart, `4/5` **UBX-MON-VER & UBX-MON-RF** (FW/HW version, antenna, CW jamming, AGC, noise, I/Q), and `5/5` **UBX-NAV-STATUS** (fix state, iTOW, TTFF, MSSS, spoofing/PSM flags).
* **IR remote control:** Hex code keypad (up to 8 digits), camera-visible **Test LED**, protocol (`NEC`/`RC-5`/`RC-6`) and carrier (`33`/`36`/`38 kHz`) settings.
* **Step counter:** Background & Light Sleep BMA423 pedometer (ASIC or 25 Hz FIFO) with Flash persistence and zero reset.
* **Inclinometer:** 20 Hz dual-axis digital bubble level with ±1.5° level indicator.
* **Earth / Satellites:** Interactive 3D globe with lighting, GPS pin, and live J2 orbital tracking for **Kinosputnik** and the **ISS** (NORAD 25544).
* **Settings:** **12-item** system configuration — Wi-Fi power & autoconnect, display brightness, screen timeout, touch vibration, touch sensitivity (`0x80`) & wake tap (`2x`/`3x`), AXP2101 charge current (`100`–`400 mA`), GPS/LoRa power rails, **Wake condition** (Touch / BMA423 / IO0 Button), **Interface language** (11 languages), **Interface style** (10 themes), **Lora frequency** (`433/868/915/920 MHz`), and **CPU frequency** (`80/160/240 MHz`).

### Page 2 — Networking, RF & Audio

* **Wi-Fi connect:** Scans up to 32 APs, 4-page on-screen keyboard, LIFO Flash save.
* **Wi-Fi list:** View saved SSIDs/passwords, reconnect, or delete entries.
* **Wi-Fi analyzer:** Real-time 2.4 GHz channel load monitor (Ch 1–11).
* **Wi-Fi info:** 14 connection metrics including internet probe, PHY modes, RSSI, OUI vendor, auth, WPS, and ciphers.
* **Wi-Fi jam detect:** Promiscuous-mode Deauth/Disassoc frame rate monitor (0–250 pkt/s, Ch 1–11).
* **Hosts scan:** Non-blocking `/24` LAN ARP scanner with NetBIOS lookup, OUI vendor, RTT, and TCP port probes (`22, 53, 80, 443, 8080`).
* **Bluetooth scan:** Non-blocking asynchronous 3-second BLE 5.0 scanner with Wi-Fi coexistence handling, RSSI, TX power, Company ID/OUI vendor, appearance, and UUID details.
* **Sound spectrometer:** PDM mic 256-pt FFT (62.5 Hz–8 kHz) with Peak Hold and Spectroid waterfall.
* **Sound generator:** 20 Hz–12 kHz synthesizer (`Sine`, `Square`, `Tri`, `Saw`, `White`, `Pink`) with volume and step controls.

### Page 3 — References, Telemetry & Weather

* **ASCII table:** Full 0–255 ASCII + Windows-1251 Cyrillic table (`DEC`, `HEX`, `CHR`).
* **Periodic table:** All 118 elements across 4 pages with physical/chemical property cards.
* **Food e-additives:** 100 additives (`E100`–`E967`) with hazard ratings and notes.
* **Temp. sensor:** Triple live chart (**ESP32** red + **BMA423** orange + **AXP2101** yellow) with selectable `°C`, `K`, and `°F` units.
* **Accel. sensor:** Live 3-axis (`X`, `Y`, `Z`) acceleration chart and readouts in `m/s²`.
* **Sun activity:** Live NOAA SWPC space weather (`Kp`, `R/S/G` scales, solar wind, IMF `Bt/Bz`, 3-day forecast, 30-day `F10.7` flux, and 24-hour Kyoto `Dst`) fetched and parsed inside **PSRAM** (`MALLOC_CAP_SPIRAM`) to keep internal ESP32 DRAM free.
* **Weather:** WeatherAPI current conditions, astronomy, and 7-day forecast processed in a **32 KB streaming PSRAM buffer** (`AUTO` Wi-Fi/GPS or `MANUAL` 53 world capitals). *Requires your own `WEATHER_API_KEY`.*
* **System info:** **23 base rows** (ESP32 CPU/Heap/PSRAM/Flash/Serial, temperatures, battery stage, AXP2101 `VBAT`/`VBUS`/`VSYS`/regs `0x15`/`0x16`/`0x62`/rails) plus **6 live GPS rows** (`UBX-MON-VER` & `UBX-MON-RF` = **29 rows total**) when GPS power is enabled.
* **About firmware:** Firmware version, target device, and author details.

### Page 4 — Timekeeping, Signaling, Games & Vibration

* **Alarm:** 2 independent alarms with `Beep`/`Bell` ringtones, configurable Snooze (5–30 min), and wake-on-alert modal.
* **Stopwatch:** 0.01 s precision with background counting.
* **Timer:** Countdown up to `23:59:59` with wake-on-finish alert modal.
* **Flashlight:** 8-color screen floodlight with independent 5%–100% brightness slider (keeps screen awake).
* **SOS signal:** Continuous ITU `... --- ...` beacon using max-volume 2400 Hz tone, 100% screen strobe, and DRV2605L vibration.
* **Morse code:** 87-character table covering EN (`A–Z`), RU (`А–Я`, `Ё`), Digits (`0–9`), and Punctuation (`SYM`) with quick section jumps and tap-to-play 800 Hz CW audio.
* **Tetris:** 10×20 well, wall-kick rotation, ghost piece, next preview, levels 1–15, and pause.
* **Paint:** 120×86 canvas (2×2 scaled), 10 brush colors, 6 backgrounds, 4 widths, 4 brush types (`RND`/`SQR`/`SPR`/`DSH`), and Flash save/auto-load.
* **Accel. spectrometer:** 200 Hz BMA423 128-pt vibration FFT (1.56–100 Hz) with Peak Hold, waterfall, and selectable `MAG`/`X`/`Y`/`Z` axis.

### Page 5 — Bluetooth HID, References, Electronics & 2.4 GHz SDR

* **Bluetooth keyboard:** Full 104-key BLE HID keyboard (`T-Watch S3 KB`, LE Secure Connections + Bonding) across 8 pages (`1/8`–`8/8`), sticky `Ctrl`/`Shift`/`Alt`/`Win` modifiers, and host Lock LED feedback.
* **Bluetooth mouse:** BLE HID tilt mouse (`T-Watch S3 Mouse`) driven by BMA423 at 40 Hz (`ZERO` recalibration), with `L CLICK`, `2x L`, `R CLICK`, `M CLICK`, and an interactive drag/tap scroll wheel (`WHL`).
* **Bluetooth presenter:** Single-screen BLE HID slide clicker (`T-Watch S3 Pres`) with `< Left`, `Right >`, `Page Up`, `Page Down`, `F5`, `Shift + F5`, `Esc`, `B`, and `.`.
* **Color table:** 32 named colors with RGB/CMYK toggle, `#RRGGBB` hex codes, and detail modal showing `RGB`, `CMYK`, `HEX`, and `RGB565`.
* **Resistor table:** Interactive IEC 60062 12-color reference and 4-band (`4B`) / 5-band (`5B`) axial resistor decoder.
* **Voltage divider:** Interactive resistive divider calculator (`Vin` 0.1–100 V, 48 E-series values for `R1`/`R2` in `Ohm`/`kOhm`/`MOhm`) displaying live schematic, `Vout`, ratio `%`, current `I`, and power `P`.
* **Note chart:** Equal-temperament (`A4 = 440 Hz`) musical note & frequency reference across octaves `0–8` (`C0–B8`), showing note name, solfège, MIDI number, exact frequency, and optional MAX98357A preview tone (`SND`/`MUTE`).
* **PCB trace width:** IPC-2221 copper trace width calculator (`EXT`/`INT` layer, current `0.1–30.0 A`, `ΔT`, copper `0.5–4.0 oz`) displaying width in `mm`/`mil`, 10 cm resistance, and voltage drop.
* **Wi-Fi SDR:** 2.4 GHz RF spectrum analyzer & 48-row Inferno/Magma waterfall across channels 1–13 (`2407–2477 MHz`, 52 bins), with Peak Hold, `SCAN`/`LOCK` dwell, `M/D/C` frame counters, and optional audio demodulation (`AUD`).

### Page 6 — RF Sensing, SoftAP, Space, SDR, Audio Decoders & Physics

* **Wi-Fi CSI:** Channel State Information motion detector (`Promiscuous` optimized mode + `STA` mode toggle), analyzing 52 active LLTF subcarriers with AGC-invariant normalization, rapid calibration (`6` frames in Promiscuous), baseline reset, and real-time motion history graph. *Requires Wi-Fi enabled.*
* **Wi-Fi AP:** Configurable Wi-Fi SoftAP hotspot with **Start**/**Stop**, channel selector (`CH 1–13`), **Set name** & **Set password** (4-page keyboard, saved to Flash), top-left **X** auto-stop, and connected-client sleep guard (sleeps only when 0 stations are connected). *Requires Wi-Fi enabled.*
* **NASA EPIC photo:** Downloads live full-disc Earth satellite imagery from the NASA DSCOVR EPIC API into PSRAM (`natural`, `aerosol`, `cloud` layers) with `AUTO` geolocation or `MANUAL` selection across 53 world capitals and dedicated photo/settings screens. *Requires Wi-Fi enabled.*
* **GPS SDR:** GNSS L1 spectrum analyzer & waterfall powered by u-blox **`UBX-MON-SPAN`** (`0x0A 0x31`, 256 raw bins peak-preserved into 52 bins, PGA gain, center/span/resolution), movable frequency cursor, Peak Hold, `SCAN`/`HOLD`, and audio demodulation. *Requires `GPS power (BLDO1)` enabled in Settings.*
* **Lora SDR:** Sub-GHz spectrum analyzer & waterfall using bare-metal **SX1262 SPI** (`GetRssiInst 0x15`) swept across the regional band configured in *Settings → Lora frequency* (`433`: 430–440, `868`: 863–873, `915`: 902–928, `920`: 915–928 MHz), with Peak Hold, `SCAN`/`LOCK`, audio demodulation, and cold sleep on exit. *Requires `LoRa power (ALDO4)` enabled in Settings.*
* **DTMF table:** Interactive ITU-T Q.23 dual-tone keypad & frequency table (`0–9, A–D, *, #`; low group `697/770/852/941 Hz`, high group `1209/1336/1477/1633 Hz`) with tap-to-play dual-tone audio synthesis via MAX98357A.
* **DTMF decoder:** Real-time PDM microphone (`16 kHz`) 8-frequency Goertzel DTMF tone detector displaying decoded digits/letters, active frequency pair, signal level, scrolling history, and **CLR**.
* **Morze decoder:** Real-time PDM microphone adaptive CW/Morse decoder with automatic speed (WPM) tracking, tone/signal meter, scrolling decoded characters, **EN / RU** alphabet toggle, and **CLR**.
* **Standard Model:** Interactive 2-page **Standard Model of Elementary Particles** reference (`app_standard_model.h`) modeled after *Periodic table*: Page `1/2` displays all **17 fundamental particles** in a color-coded 5×4 layout (6 Quarks, 6 Leptons, 4 Gauge Bosons, Higgs Boson) with tap-to-inspect property cards (mass, charge, spin, forces, discovery year + **OK**); Page `2/2` summarizes the **Forces & Particle Legend**.

### Page 7 — Classic Board & Arcade Games

* **Chess:** Full-rules 8×8 chess (`app_chess.h`) modeled after *Tetris*, featuring check/checkmate/stalemate detection, castling, en passant, auto-queen promotion, highlighted legal moves, last-move trail, **AI / 2P** mode toggle (2-ply material + positional Black AI), top-right **RST**, and a Game Over modal with **OK**.
* **Checkers:** 8×8 draughts (`app_checkers.h`) with mandatory jumps, chained multi-jump captures, automatic king crowning, piece-count HUD, **AI / 2P** mode toggle (2-ply AI favoring captures and kings), top-right **RST**, and a Game Over modal with **OK**.
* **Pac-Man:** 15×15 classic maze arcade (`app_pacman.h`) featuring pellets (+10), 4 corner power pellets (+50, frightened blue ghosts +200 each), 4 colored ghosts (Blinky, Pinky, Inky, Clyde), horizontal warp tunnel, 3 lives, progressive levels, bottom 5-button touch pad (`<`, `^`, `v`, `>`, Pause), top-right **RST**, and a Game Over modal.
* **Arkanoid:** Classic brick-breaker (`app_arkanoid.h`) with a 5×9 colored brick wall, angle-based paddle deflection, multi-level speed progression (+150 level clear bonus), 3 lives, bottom controls (`<<`, `<`, `>`, `>>`, Pause) plus direct playfield tap-to-steer/launch, top-right **RST**, and a Game Over modal.
* **Flappy Bird:** Side-scrolling arcade (`app_flappy_bird.h`) with a twinkling night sky, parallax clouds, scrolling ground, 3 pairs of green pipes with dynamic gap narrowing (`48→36 px`) and speed scaling, safe `READY` hover-bob start, bottom `FLAP` / `HOP` / Pause buttons + playfield tap, best score tracking, bronze/silver/gold medals, and a Game Over modal.
* **Space Invaders:** Retro space shooter (`app_space_invaders.h`) featuring a 4×7 animated alien formation (30/20/10 pts with dynamic march speedup), Mystery UFO (+100), 3 destructible 4×2 green shields, laser cannon (2 player bolts, 3 enemy plasma bolts), 3 lives, wave-clear bonus (`+200 × wave`), bottom 5-button controls (`<<`, `<`, `FIRE`, `>`, Pause) + playfield tap-to-move-and-fire, and a Game Over modal.

## Troubleshooting

* **Screen won't wake on a single tap:** Use the configured wake source in *Settings → Wake condition* (double/triple tap `2x`/`3x TAP` spaced 60–450 ms apart, wrist tilt via BMA423, or the **IO0** hardware button).
* **GPS or *GPS SDR* icon is grayed out / shows `Error`:** Enable `GPS power (BLDO1)` in *Settings → Power settings* and test outdoors.
* **Lora SDR icon is grayed out / won't launch:** Enable `LoRa power (ALDO4)` in *Settings → Power settings* and verify your regional band in *Settings → Lora frequency*.
* **Wi-Fi apps / *Weather* / *NASA EPIC* / *Sun activity* icons are grayed out:** Enable **Wi-Fi** in *Settings → Wi-Fi* (this also re-enables *Wi-Fi autoconnect*), check internet reachability in *Wi-Fi info*, and confirm your personal `WEATHER_API_KEY` is configured for *Weather*.
* **Wi-Fi pauses in *Wi-Fi jam detect*, *Wi-Fi SDR*, *Wi-Fi CSI*, *Wi-Fi AP*, or *Bluetooth HID*:** Normal behavior for promiscuous channel hopping, SoftAP mode, or freeing DRAM/radio for BLE HID; exiting (**X**) automatically restores Wi-Fi STA.
* **Host won't reconnect to BLE HID after reflashing:** Remove ("Forget") `T-Watch S3 KB/Mouse/Pres` in host Bluetooth settings and pair again.

## Author, Development & Support

* **Author:** Rostislav Varzar
* **Development Tool:** Created with Google AI Studio (Neon 4)
* **Email:** `vrxfile@mail.ru` / `vrxfile1987@gmail.com`
