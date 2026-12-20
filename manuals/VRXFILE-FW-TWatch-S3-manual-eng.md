# VRXFILE-FW-TWatch-S3 Firmware — User Documentation

Alternative firmware for the **LILYGO T-Watch S3 Plus** smartwatch (Version 2.0.0)

| Parameter | Value |
| --- | --- |
| **Firmware Name** | VRXFILE-FW-TWatch-S3 (`VRXFILE-FW-TWatch-S3.ino` + all 69 modular `app_*.h` files + `boot_splash_manul.h`) |
| **Version** | 2.0.0 |
| **Target Device** | LILYGO T-Watch S3 Plus |
| **Author** | Rostislav Varzar |
| **Development Tool** | Created with Google AI Studio (Neon 4) |
| **Contact & Support** | `vrxfile@mail.ru`, `vrxfile1987@gmail.com` |
| **Built-in Applications** | 69 applications organized across 8 main menu pages (Pages 1–7 full + 6 apps on Page 8) |
| **Localization, Styles & UI** | 11 interface languages, 16 color styles, 8 clock faces, Icons & Pip-Boy menu designs with smooth horizontal swipe |

## Table of Contents & Navigation

| Section | Subsections & Applications |
| --- | --- |
| [1. Overview & Purpose](#1-overview-and-purpose) | Firmware scope, 71-file modular architecture, and functional domains |
| [2. Installation & First Boot](#2-installation-compilation-and-first-boot) | Arduino IDE libraries, 71-file layout, `WEATHER_API_KEY`, startup splash |
| [3. Hardware Pinout](#3-hardware-architecture-and-pinout) | Buses, I2C addresses, SX1262 SPI, wake pins, USB D-/D+ TV Out, and GPIO assignments |
| [4. Interface & Power](#4-user-interface-navigation-and-power-management) | [4.1 Status Bar, Menu & Pip-Boy Mode](#41-top-status-bar-and-main-menu), [4.2 Backlight, Light Sleep & Wake](#42-backlight-light-sleep-and-wake-conditions), [4.3 Background & Flash](#43-background-services-and-flash-persistence) |
| [5. Page 1: Utilities](#5-main-menu-page-1-utilities-and-navigation) | [5.1 Calendar](#51-calendar), [5.2 Calc](#52-calc-scientific-calculator--base-converter), [5.3 Clock](#53-clock-real-time-clock-8-watch-faces), [5.4 GPS](#54-gps-mia-m10q-gnss-receiver), [5.5 IR](#55-ir-remote-control), [5.6 Step counter](#56-step-counter), [5.7 Inclinometer](#57-inclinometer), [5.8 Earth / Satellites](#58-earth--satellites), [5.9 Settings](#59-settings) |
| [6. Page 2: Network & Audio](#6-main-menu-page-2-networking-rf-and-audio) | [6.1 Wi-Fi connect](#61-wi-fi-connect), [6.2 Wi-Fi list](#62-wi-fi-list), [6.3 Wi-Fi analyzer](#63-wi-fi-analyzer), [6.4 Wi-Fi info](#64-wi-fi-info), [6.5 Wi-Fi jam detect](#65-wi-fi-jam-detect), [6.6 Hosts scan](#66-hosts-scan), [6.7 Bluetooth scan](#67-bluetooth-scan), [6.8 Sound spectrometer](#68-sound-spectrometer), [6.9 Sound generator](#69-sound-generator) |
| [7. Page 3: References](#7-main-menu-page-3-references-telemetry-and-weather) | [7.1 ASCII table](#71-ascii-table), [7.2 Periodic table](#72-periodic-table), [7.3 Food e-additives](#73-food-e-additives), [7.4 Temp. sensor](#74-temp-sensor), [7.5 Accel. sensor](#75-accel-sensor), [7.6 Sun activity](#76-sun-activity-noaa-swpc), [7.7 Weather](#77-weather), [7.8 System info](#78-system-info), [7.9 About firmware](#79-about-firmware) |
| [8. Page 4: Time, Diagnostics & Paint](#8-main-menu-page-4-timekeeping-signaling-diagnostics-and-vibration) | [8.1 Alarm](#81-alarm), [8.2 Stopwatch](#82-stopwatch), [8.3 Timer](#83-timer), [8.4 Flashlight](#84-flashlight), [8.5 SOS signal](#85-sos-signal), [8.6 Morse code](#86-morse-code), [8.7 Test watch](#87-test-watch-hardware-diagnostics), [8.8 Paint](#88-paint), [8.9 Accel. spectrometer](#89-accel-spectrometer) |
| [9. Page 5: BLE HID, Electronics & Wi-Fi SDR](#9-main-menu-page-5-bluetooth-hid-electronics-and-wi-fi-sdr) | [9.1 Bluetooth keyboard](#91-bluetooth-keyboard-ble-hid-keyboard), [9.2 Bluetooth mouse](#92-bluetooth-mouse-ble-hid-air-mouse), [9.3 Bluetooth presenter](#93-bluetooth-presenter-ble-hid-slide-clicker), [9.4 Color table](#94-color-table-rgb--cmyk-reference), [9.5 Resistor table](#95-resistor-table-iec-60062-decoder), [9.6 Voltage divider](#96-voltage-divider-divider-calculator), [9.7 Note chart](#97-note-chart-musical-frequency-reference), [9.8 PCB trace width](#98-pcb-trace-width-ipc-2221-calculator), [9.9 Wi-Fi SDR](#99-wi-fi-sdr-24-ghz-spectrum-analyzer) |
| [10. Page 6: RF, SDR, Audio Decoders & Physics](#10-main-menu-page-6-rf-sensing-softap-space-imagery-sdr-decoders-and-physics) | [10.1 Wi-Fi CSI](#101-wi-fi-csi-motion-detector), [10.2 Wi-Fi AP](#102-wi-fi-ap-wireless-access-point), [10.3 NASA EPIC photo](#103-nasa-epic-photo-dscovr-earth-imagery), [10.4 GPS SDR](#104-gps-sdr-gnss-l1-spectrum-analyzer), [10.5 Lora SDR](#105-lora-sdr-sx1262-sub-ghz-spectrum-analyzer), [10.6 DTMF table](#106-dtmf-table-itu-t-q23-tone-reference), [10.7 DTMF decoder](#107-dtmf-decoder-microphone-goertzel-decoder), [10.8 Morze decoder](#108-morze-decoder-microphone-morse-decoder), [10.9 Standard Model](#109-standard-model-elementary-particles-reference) |
| [11. Page 7: Board, Arcade & Fallout Games](#11-main-menu-page-7-classic-board-arcade-and-fallout-76-games) | [11.1 Chess](#111-chess), [11.2 Checkers](#112-checkers), [11.3 Pac-Man](#113-pac-man), [11.4 Arkanoid](#114-arkanoid), [11.5 Flappy Bird](#115-flappy-bird), [11.6 Space Invaders](#116-space-invaders), [11.7 Tetris](#117-tetris), [11.8 Wastelad](#118-wastelad), [11.9 Atomic Command](#119-atomic-command) |
| [12. Page 8: Holotape Games, Maps & TV Out](#12-main-menu-page-8-fallout-76-holotape-games-openstreetmap-and-tv-out) | [12.1 Zeta Invaders](#121-zeta-invaders), [12.2 Grognak & the Ruby Ruins](#122-grognak--the-ruby-ruins), [12.3 Automatron](#123-automatron), [12.4 Nuka Tapper](#124-nuka-tapper), [12.5 OpenStreetMap](#125-openstreetmap), [12.6 TV Out](#126-tv-out-composite-video-pal--ntsc--secam) |
| [13. Troubleshooting](#13-troubleshooting) | Common symptoms and recommended actions |

---

## 1. Overview and Purpose

**VRXFILE-FW-TWatch-S3** is a standalone alternative firmware for the **LILYGO T-Watch S3 Plus** smartwatch, structured as a fully modular Arduino sketch (`VRXFILE-FW-TWatch-S3.ino`, **all 69 pure-ASCII `app_*.h` application headers**, and `boot_splash_manul.h` — **71 files total**) and created with **Google AI Studio (Neon 4)**. It turns the watch into a multifunction engineering, RF diagnostic, mapping, composite video output, audio-decoding, wireless peripheral, classic & Fallout 76 gaming, and everyday utility device featuring flicker-free 16-bit 240×240 offscreen sprite rendering (automatically offloaded to PSRAM when available), selectable **Icons** or Fallout **Pip-Boy** menu layouts with **smooth horizontal swipe** page transitions, an upgraded status bar (Wi-Fi, **USB/TV** mode icon, time, **ESP32 temperature**, and battery icon with **% inside**), true ESP32-S3 Light Sleep with stationary-safe sleep-mode step counting, **11 interface languages**, **16 visual color styles**, and **8 selectable clock faces**.

Its **69 built-in applications** across **8 main menu pages** span nine domains:

* **Timekeeping and scheduling:** 8-face watch display (7-Seg, Analog, Matrix, Metro 2033, GTA Miami, Fallout Pip-Boy, Umbrella Corp., New Year) with RTC editor & GPS/NTP sync in Settings, 5-system multi-calendar, 2 alarms, stopwatch, countdown timer.
* **Satellite navigation, maps, space imagery, and orbital tracking:** 5-page GNSS monitor with UBX binary diagnostics, live **OpenStreetMap** tile viewer in PSRAM, 3D Earth with live satellite orbits, and NASA DSCOVR EPIC satellite Earth photos.
* **Networking, SoftAP, and RF / SDR diagnostics:** Wi-Fi station manager, SoftAP hotspot, channel analyzer, deauthentication detector, 2.4 GHz Wi-Fi SDR, Wi-Fi CSI motion detector, GPS L1 SDR (`UBX-MON-SPAN`), LoRa Sub-GHz SDR (`SX1262`), LAN ARP host scanner, asynchronous BLE 5.0 scanner, and IR remote control.
* **Hardware diagnostics and video output:** 8-mode **Test watch** hardware test suite (display, touch, vibro, speaker, PDM mic, BMA423, GPS, RTC) and live **TV Out** composite video CVBS mirroring (**PAL / NTSC / SECAM**) over GPIO19/GPIO20.
* **Wireless Bluetooth HID peripherals:** 104-key keyboard, accelerometer air mouse, slide presenter.
* **Sensing, spectral analysis, and acoustic decoding:** triple temperature monitor, 3-axis accelerometer, bubble inclinometer, stationary-safe ASIC/FIFO pedometer, acoustic and vibration FFT spectrometers, waveform generator, ITU-T Q.23 **DTMF table**, real-time microphone **DTMF decoder**, and bilingual (`EN/RU`) microphone **Morze decoder**.
* **Offline scientific references and electronics calculators:** scientific calculator with arbitrary-base `log_y` and base converter, ASCII/CP1251, Periodic table, **Standard Model** of elementary particles, food E-additives, RGB/CMYK color table, IEC 60062 resistor decoder, voltage divider calculator, musical note chart, IPC-2221 PCB trace width calculator.
* **Weather and space weather:** PSRAM-buffered WeatherAPI forecasts & astronomy, PSRAM-buffered NOAA SWPC solar & geomagnetic activity.
* **Emergency tools, classic games, and Fallout 76 holotapes:** flashlight, SOS beacon, expanded Morse code table, Paint, **Chess** & **Checkers** (with game sounds), **Pac-Man**, **Arkanoid**, **Flappy Bird**, **Space Invaders**, **Tetris**, **Wastelad**, **Atomic Command**, **Zeta Invaders**, **Grognak & the Ruby Ruins**, **Automatron**, and **Nuka Tapper**.

---

## 2. Installation, Compilation, and First Boot

Compile and flash the firmware using the **Arduino IDE** with the ESP32 board support package installed. The codebase supports both ESP32 Arduino Core 3.x (ESP-IDF v5) and Core 2.x, automatically selecting the appropriate I2S and BLE APIs at compile time.

### Sketch Folder Layout (71 Files)

Place the main `.ino` file and all 70 header files inside the same Arduino sketch directory (`VRXFILE-FW-TWatch-S3/`):

| File | Module Scope |
| --- | --- |
| `VRXFILE-FW-TWatch-S3.ino` | Core hardware setup, AXP2101 PMU & Light Sleep, display/touch/I2S/radio drivers, status bar (Wi-Fi, USB/TV, time, ESP32 temp, battery % inside), 16 UI style LUTs, 8-page menu (Icons & Pip-Boy designs, smooth horizontal swipe), and modular app dispatchers |
| `boot_splash_manul.h` | Embedded 240×240 baseline JPEG Manul boot splash (`BOOT_SPLASH_MANUL_JPG`, 15,325 bytes in `PROGMEM`) |
| `app_about_firmware.h` | Firmware version, target hardware, and author credits screen |
| `app_accel_sensor.h` | 5 Hz 3-axis (`X/Y/Z`) BMA423 acceleration chart |
| `app_accel_spectrometer.h` | 200 Hz BMA423 128-pt vibration FFT spectrometer and waterfall |
| `app_alarm.h` | Dual independent alarms with Snooze and wake-on-alert modal |
| `app_arkanoid.h` | Classic Arkanoid brick-breaker (5×9 bricks, angle paddle physics, 3 lives, multi-level progression) |
| `app_ascii_table.h` | 256-code ASCII + Windows-1251 Cyrillic table |
| `app_atomic_command.h` | Fallout 76 Pip-Boy missile defense arcade (defend 4 landmarks from ICBMs, MIRVs, and bombers) |
| `app_automatron.h` | Fallout 4/76 Pip-Boy Robotron-style arena survival shooter (Protectrons, Eyebots, Assaultrons) |
| `app_bt_keyboard.h` | Full 104-key BLE HID keyboard (`T-Watch S3 KB`) across 8 pages with sticky modifiers & host LEDs |
| `app_bt_mouse.h` | BLE HID tilt air mouse (`T-Watch S3 Mouse`, 40 Hz BMA423) with interactive scroll wheel & buttons |
| `app_bt_presenter.h` | Single-screen BLE HID presentation clicker (`T-Watch S3 Pres`, 9 slide controls) |
| `app_bt_scan.h` | Asynchronous 3 s BLE 5.0 scanner with Wi-Fi coexistence and detail cards |
| `app_calc.h` | Scientific calculator (`F`–`F4`, incl. arbitrary-base `log_y`) and signed BIN/OCT/DEC/HEX base converter (`F5`) |
| `app_calendar.h` | Multi-calendar engine (Gregorian, Julian, Islamic, Persian, Hebrew via JDN) |
| `app_checkers.h` | 8×8 Checkers (Draughts) with mandatory jumps, multi-jump chains, kings, AI / 2P modes, and sound effects |
| `app_chess.h` | Full-rules 8×8 Chess (check/checkmate/stalemate, castling, en passant, promotion, AI / 2P, and sound effects) |
| `app_clock.h` | 8 selectable watch faces (`7-Seg`, `Analog`, `Matrix`, `Metro 2033`, `GTA Miami`, `Fallout Pip-Boy`, `Umbrella Corp.`, `New Year`) |
| `app_color_table.h` | 32-color RGB / CMYK / HEX / RGB565 reference table with detail modal |
| `app_dtmf_decoder.h` | Real-time PDM microphone 8-frequency Goertzel DTMF decoder |
| `app_dtmf_table.h` | ITU-T Q.23 16-code DTMF frequency table with dual-tone speaker synthesis |
| `app_earth_sat.h` | 3D interactive Earth globe with GPS pin and J2 orbits (Kinosputnik & ISS) |
| `app_flappy_bird.h` | Flappy Bird arcade with parallax night sky, dynamic green pipes, READY start, medals, and high score |
| `app_flashlight.h` | 8-color screen floodlight with brightness slider and sleep inhibit |
| `app_food_additives.h` | 100-entry offline food E-additives reference (`E100–E967`) |
| `app_gps.h` | 5-page MIA-M10Q GNSS monitor and binary UBX parser (`MON-VER`, `MON-RF`, `NAV-STATUS`, `MON-SPAN` dispatch) |
| `app_gps_sdr.h` | GNSS L1 spectrum analyzer & waterfall driven by `UBX-MON-SPAN` (`0x0A 0x31`) |
| `app_grognak.h` | Fallout 76 Pip-Boy *Grognak & the Ruby Ruins* fantasy dungeon RPG (13×7 map, turn-based combat) |
| `app_hosts_scan.h` | Non-blocking `/24` LAN ARP scanner with NetBIOS, OUI vendor, RTT, and TCP probes |
| `app_inclinometer.h` | 20 Hz dual-axis digital bubble level |
| `app_ir.h` | IR12-21C remote transmitter (LEDC 33/36/38 kHz, NEC / RC-5 / RC-6) |
| `app_lora_sdr.h` | Sub-GHz LoRa spectrum analyzer & waterfall via bare-metal SX1262 SPI (`GetRssiInst`) |
| `app_morse_code.h` | 87-character Morse code reference (`EN/RU/0-9/SYM`) with 800 Hz CW playback |
| `app_morse_decoder.h` | Real-time PDM microphone adaptive Morse decoder with `EN/RU` toggle |
| `app_nasa_epic.h` | NASA DSCOVR EPIC API downloader and PSRAM JPEG/image viewer |
| `app_note_chart.h` | Equal-temperament (`A4 = 440 Hz`) musical note chart (`C0–B8`) with MAX98357A tone preview |
| `app_nuka_tapper.h` | Fallout 76 Pip-Boy *Nuka Tapper* 4-lane bartender arcade |
| `app_openstreetmap.h` | Live OpenStreetMap raster tile viewer (`tile.openstreetmap.org`, custom `User-Agent`, 16-slot PSRAM LRU cache, pan/zoom/refresh) |
| `app_pacman.h` | 15×15 Pac-Man maze with pellets, power pellets, 4 colored ghosts, warp tunnel, and 3 lives |
| `app_paint.h` | 120×86 canvas editor with 4 brush styles and Flash save/load |
| `app_pcb_trace.h` | IPC-2221 copper trace width calculator (`EXT`/`INT`, `mm`/`mil`, 10 cm resistance & voltage drop) |
| `app_periodic_table.h` | 4-page 118-element Periodic Table with detail cards |
| `app_resistor_table.h` | Interactive IEC 60062 12-color reference and 4-band / 5-band resistor decoder |
| `app_settings.h` | 17-item system settings (incl. Clock editor/sync, Start app, Sound, Touch swipe, Menu design), power gating, and NVS persistence |
| `app_sos_signal.h` | Continuous ITU SOS beacon (2400 Hz tone, strobe, vibration) |
| `app_sound_generator.h` | 20 Hz–12 kHz 6-waveform MAX98357A I2S synthesizer |
| `app_sound_spectrometer.h` | 16 kHz PDM mic 256-pt FFT acoustic spectrometer and waterfall |
| `app_space_invaders.h` | Space Invaders arcade with 4×7 alien formation, Mystery UFO, 3 destructible shields, and wave progression |
| `app_standard_model.h` | 2-page Standard Model of Elementary Particles reference (17 particles + Forces & Legend) |
| `app_step_counter.h` | Stationary-safe BMA423 hardware ASIC / 25 Hz Light Sleep FIFO pedometer and Flash auto-save |
| `app_stopwatch.h` | 0.01 s background stopwatch |
| `app_sun_activity.h` | NOAA SWPC space weather client using PSRAM buffers (`MALLOC_CAP_SPIRAM`) |
| `app_system_info.h` | 23-row system/AXP2101 telemetry viewer (+ 6 live GNSS UBX rows when GPS is ON) |
| `app_temp_sensor.h` | Triple onboard temperature monitor (ESP32, BMA423, AXP2101) |
| `app_test_watch.h` | 8-mode interactive hardware diagnostics suite (Display, Touch, Vibro, Speaker, Mic, BMA423, GPS, RTC) |
| `app_tetris.h` | 10×20 Tetris game with wall-kick rotation, ghost piece, and 15 levels |
| `app_timer.h` | Countdown timer (`23:59:59`) with wake-on-finish alert modal |
| `app_tv_out.h` | Composite video CVBS mirroring (**PAL / NTSC / SECAM**) on GPIO19/20, 14.4 KB PSRAM buffer, pin swap, RAM-only mode, auto USB Serial restore on charge, Micro USB (2,3,5) + ESD + RCA schematic |
| `app_voltage_divider.h` | Interactive resistive voltage divider calculator (`Vin`/`R1`/`R2`, schematic, `Vout`, `I`, `P`) |
| `app_wastelad.h` | Fallout 76 Pip-Boy *Wastelad* RPG minigame (13×7 overworld map, turn-based combat, XP/level-up) |
| `app_weather.h` | WeatherAPI client using a 32 KB streaming PSRAM buffer (`MALLOC_CAP_SPIRAM`) |
| `app_wifi_analyzer.h` | 2.4 GHz Wi-Fi channel occupancy monitor (Ch 1–11) |
| `app_wifi_ap.h` | Wi-Fi SoftAP hotspot controller, Flash credential storage, and active-client sleep guard |
| `app_wifi_connect.h` | Wi-Fi AP scanner (up to 32 APs), 4-page keyboard, and LIFO Flash credentials |
| `app_wifi_csi.h` | Wi-Fi CSI motion detector (`Promiscuous` / `STA` modes, 52 LLTF subcarriers, baseline calibration) |
| `app_wifi_info.h` | 14-metric active Wi-Fi diagnostic viewer with internet probe and OUI vendor |
| `app_wifi_jam.h` | Promiscuous-mode Deauth/Disassoc frame detector (Ch 1–11) |
| `app_wifi_list.h` | Saved Wi-Fi network list manager (up to 64 entries) |
| `app_wifi_sdr.h` | 2.4 GHz promiscuous Wi-Fi SDR spectrum analyzer & 48-row waterfall (Ch 1–13, `SCAN`/`LOCK`) |
| `app_zeta_invaders.h` | Fallout 76 Pip-Boy *Zeta Invaders* retro alien shooter (4×7 Zetans, UFO, bunkers, waves) |

### Required & Optional Libraries

Before compiling, install the following libraries via the Arduino IDE *Library Manager*:

1. **LovyanGFX** (by `lovyan03`) — *required* — ST7789V SPI display driver, PWM backlight control, offscreen sprite rendering, and JPEG/PNG decoding (boot splash, NASA EPIC, and OpenStreetMap tiles).
2. **TinyGPSPlus** (by `Mikal Hart`) — *required* — NMEA 0183 sentence parsing for the MIA-M10Q GNSS receiver.
3. **SensorLib** (by `Lewis He`) — *optional* — automatically detected via `__has_include("SensorBMA423.hpp")`. Enables the Bosch BMA423 hardware ASIC pedometer microcode during both active use and Light Sleep. Without it, the firmware seamlessly falls back to raw I2C plus the stationary-safe BMA423 25 Hz hardware FIFO during Light Sleep.

All other required headers (`Wire`, `SPI`, `WiFi`, `WiFiUdp`, `WiFiClientSecure`, `HTTPClient`, `Preferences`, `BLEDevice`, `BLEServer`, `BLEHIDDevice`, `esp_sleep.h`, `esp_heap_caps.h`, `driver/ledc.h`, `driver/i2s*`, `driver/gpio.h`) are bundled with the ESP32 core.

### WeatherAPI Key Configuration

For the **Weather** application to work properly, generate your own API key on WeatherAPI and specify it in the `WEATHER_API_KEY` constant near the top of `VRXFILE-FW-TWatch-S3.ino` before compiling:

```cpp
#define WEATHER_API_KEY "YOUR_WEATHERAPI_KEY"
```

### Startup Sequence

On power-up or reboot, the firmware loads saved settings from Flash, applies the saved **CPU frequency** (`80 / 160 / 240 MHz`, default `80 MHz`), initializes the AXP2101 PMU rails and charge current, brings up the ST7789V display (offloading the 115 KB framebuffer to PSRAM when present), and shows the embedded 240×240 JPEG boot splash screen (Manul, stored in `boot_splash_manul.h`) for **1 second** while buzzing the DRV2605L haptic motor for **250 ms**. Simultaneously, it initializes the BMA423 accelerometer and step counter, IR LEDC transmitter, FT6236/FT6336U touch controller, MIA-M10Q GPS UART (38400 baud, NMEA + UBX), temperature sensors (ESP32, BMA423, AXP2101), and Wi-Fi stack (if enabled), then automatically launches the screen configured in *Settings → Start application* (default: Main Menu Page 1). `GPIO19`/`GPIO20` always initialize in **USB Serial** mode on reboot.

### First-Use Notes

Online and Wi-Fi features (*Wi-Fi connect/list/analyzer/info/jam/SDR/CSI/AP*, *Hosts scan*, *Weather*, *NASA EPIC photo*, *Sun activity*, *OpenStreetMap*, NTP clock sync) require Wi-Fi enabled in *Settings → Wi-Fi* (otherwise their icons and the *Wi-Fi autoconnect* switch are automatically deactivated). For **GPS** and **GPS SDR**, enable `GPS power (BLDO1)` under *Settings → Power settings*. For **Lora SDR**, enable `LoRa power (ALDO4)` under *Settings → Power settings* and choose your region under *Settings → Lora frequency*.

---

## 3. Hardware Architecture and Pinout

All pin definitions and bus parameters follow the LILYGO T-Watch S3 Plus schematics directly inside the sketch, requiring no external library configuration files.

| Component / IC | Bus & Address | GPIO Pins | Operating Parameters |
| --- | --- | --- | --- |
| **ST7789V** Display (240×240) | SPI2 (3-wire, DMA) | MOSI: 13, SCLK: 18, DC: 38, CS: 12, BL: 45 | 40 MHz write, 12 kHz PWM backlight, PSRAM sprite |
| **AXP2101** PMU | I2C0 (400 kHz), `0x34` | SDA: 10, SCL: 11 | 3.3 V rails (ALDO1–4, BLDO1–2, DLDO1), 14-bit ADC, die temp |
| **PCF8563** RTC | I2C0 (400 kHz), `0x51` | SDA: 10, SCL: 11 | 1 Hz polling, BCD time and calendar registers |
| **BMA423** Accelerometer | I2C0 (400 kHz), `0x18`/`0x19` | SDA: 10, SCL: 11, INT1: 14 | 50 Hz active / 25 Hz sleep FIFO / 200 Hz FFT, temp sensor, tilt wake |
| **DRV2605L** Haptic | I2C0 (400 kHz), `0x5A` | SDA: 10, SCL: 11 | 3.0 V ERM 0827 motor, Open-Loop RTP mode |
| **FT6236 / FT6336U** Touch | I2C1 (400 kHz), `0x38` | SDA: 39, SCL: 40, INT: 16 | 60 Hz active / Monitor sleep mode, threshold reg. `0x80` (30–80) |
| **MIA-M10Q** GNSS | UART1 (`8N1`) | RX: 41, TX: 42, PPS: 0 | Fixed 38400 baud, NMEA 0183 + UBX binary (`BLDO1` rail) |
| **SX1262** LoRa Radio | SPI (`HSPI`) | SCLK: 3, MISO: 4, MOSI: 1, CS: 5, BUSY: 7, RST: 8, DIO1: 9 | Bare-metal `<SPI.h>` RSSI sweep (`ALDO4` rail), 433/868/915/920 MHz |
| **IO0 User / Boot Button** | GPIO (active LOW) | IO0: 0 | Hardware Light Sleep / Wake toggle (shared with GPS PPS) |
| **IR12-21C** IR Emitter | LEDC (Timer 1, Ch. 2) | TX: 2 (via Q15) | 33 / 36 / 38 kHz carrier, NEC / RC-5 / RC-6 |
| **SPM1423HM4H-B** Mic | I2S0 (PDM RX) | CLK: 44, DATA: 47 | 16 kHz, 16-bit mono (acoustic FFT spectrometer) |
| **MAX98357A** Speaker | I2S1 (STD TX) | BCK: 48, WS: 15, DOUT: 46 | 22050 Hz, 16-bit stereo (FreeRTOS tasks on Core 0) |
| **USB D- / D+ (TV Out CVBS)** | USB Serial / GPIO | D- (Pin 2): 19, D+ (Pin 3): 20, GND (Pin 5) | USB Serial by default; RAM-only 2-bit CVBS DAC (`1 kΩ` Sync + `470 Ω` Luma + ESD TVS → RCA) |

---

## 4. User Interface, Navigation, and Power Management

### 4.1 Top Status Bar and Main Menu

A persistent 28-pixel status bar occupies the top of the screen, arranged left-to-right between the corner navigation buttons:

1. **Wi-Fi status icon:** green when connected, gray with a red slash when disconnected.
2. **USB Serial / TV Out mode badge:** compact cyan USB plug icon (**`USB`**) when `GPIO19`/`GPIO20` operate in standard USB Serial mode, switching to a green CRT TV icon with V-antennas (**`TV`**) whenever **TV Out** CVBS mirroring is active.
3. **Current RTC time:** `HH:MM` centered in crisp high-contrast font.
4. **ESP32 internal die temperature:** live readout in `°C`, color-coded cyan (`< 48 °C`), amber (`48–64 °C`), or red (`≥ 65 °C`).
5. **Battery icon with charge percentage inside:** the numeric charge level (`0%–100%`) is rendered directly centered inside the battery gauge (green fill above 20%, red fill at or below 20%); during charging, the frame turns yellow and a compact yellow lightning bolt appears on the left edge of the battery icon.

The main menu spans **8 pages** (**69 active apps**: Pages 1–7 are completely full with 9 apps each, and Page 8 hosts 6 apps). Through *Settings → Menu design*, you can switch between the classic 3×3 hexagonal **Icons** grid and the Fallout **Pip-Boy** phosphor-green tabbed list UI (with enlarged readable fonts and dedicated up/down page-scroll buttons). Navigating between pages performs a **smooth horizontal sliding animation** (`220 ms` cubic ease-out, clipped strictly below the steady top status bar) in both **Icons** and **Pip-Boy** modes — whether tapping the top-left/top-right `<`/`>` arrows, tapping Pip-Boy category tabs, or dragging horizontally with a finger when *Settings → Touch swipe* is enabled (live finger-tracking drag with smooth finish or snap-back on release). Inside any app, the top-left red **X** returns to the main menu, while the top-right hosts a context-sensitive action button. All UI chrome, labels, and accents dynamically adapt to the selected **Interface language** (11 languages) and **Interface style** (**16 themes**).

**Hardware Power- & Charge-Gated Icons:** Main menu tiles automatically render dimmed and ignore launches when required hardware rails are disabled or blocked by charging safety:
* Disabling **GPS power (`BLDO1`)** deactivates **GPS** and **GPS SDR**.
* Disabling **LoRa power (`ALDO4`)** deactivates **Lora SDR**.
* Disabling **Wi-Fi** deactivates all 13 Wi-Fi-dependent apps (**Wi-Fi connect**, **Wi-Fi list**, **Wi-Fi analyzer**, **Wi-Fi info**, **Wi-Fi jam detect**, **Hosts scan**, **Wi-Fi SDR**, **Wi-Fi CSI**, **Wi-Fi AP**, **Weather**, **Sun activity**, **NASA EPIC photo**, **OpenStreetMap**) and also deactivates the **Wi-Fi autoconnect** toggle inside *Settings → Wi-Fi*.
* Connecting a USB charger (**Battery Charging**) automatically forces `GPIO19`/`GPIO20` back to **USB Serial** mode (stopping **TV Out** if active) and deactivates the **TV Out** icon in the main menu until charging ends.

### 4.2 Backlight, Light Sleep, and Wake Conditions

Display and CPU power management uses three stages configured under **Settings**:

* **Active (Full Brightness):** 5%–100% user brightness (default 94%, hardware minimum PWM 13/255 prevents zero active brightness).
* **Dimmed (Half Brightness):** Drops by 50% after 10 seconds of inactivity (or half the timeout if shorter than 10 s). A single tap restores full brightness and triggers the tapped control.
* **Screen Off (`BL_STATE_OFF` — True ESP32-S3 Light Sleep):** Entered automatically after the configured timeout (default 30 s; `0 s` keeps the display permanently on; saving a non-zero timeout via **OK** uses wrap-safe idle timing so the screen remains awake for the full configured interval) or immediately when pressing the **IO0** side button. On entry, unused AXP2101 rails (`DLDO1` speaker, `ALDO4` LoRa, `BLDO2` haptic) are gated off while core rails (`ALDO1–3`) stay on; `BLDO1` (GPS) stays powered only if *GPS power* is enabled in Settings (otherwise GPS UART pins are set Hi-Z).
* **Configurable Wake Conditions (*Settings → Wake condition*):**
  * **Touch:** FT6336U enters low-power Monitor mode and wakes on **double tap** (`2x TAP`, default) or **triple tap** (`3x TAP`) spaced 60–450 ms apart.
  * **BMA423:** Hardware `INT1` (`GPIO 14`) wakes the watch on wrist tilt/motion (step interrupts are intentionally masked off `INT1` so walking does not turn on the display).
  * **IO0 Button:** Pressing the hardware side button (`GPIO 0`) wakes the watch immediately.

Auto-sleep is inhibited while **Flashlight** is ON, during an active **SOS signal**, while an **Alarm / Timer** alert is ringing, while tilting in **Bluetooth mouse** mode, and while **Wi-Fi AP** has one or more connected stations (once 0 stations remain connected, normal auto-sleep resumes). Short touch haptic pulses (35 ms) are automatically silenced during Wi-Fi/BLE scanning, network fetches, and BLE HID bring-up.

### 4.3 Background Services and Flash Persistence

Background tasks run continuously regardless of the active screen: 1 Hz RTC, battery, and triple-temperature polling; stationary-safe BMA423 step counting (including during ESP32-S3 Light Sleep via the hardware ASIC pedometer or 25 Hz hardware FIFO drained silently every 4 seconds via RTC timer wake with `adv_power_save` wake delay, sentinel rejection, stationary batch gating, and 3-step rhythmic confirmation); GPS NMEA + UBX parsing; alarm, snooze, and countdown timer monitoring; and 60-second Wi-Fi auto-reconnect (paused during scanning, audio, active network apps, Wi-Fi AP, SDR/CSI modes, and BLE HID sessions).

Data persists in ESP32 NVS Flash via *Preferences* across three namespaces:

| Flash Namespace | Stored Data and Write Behavior |
| --- | --- |
| `watch_cfg` | All 17 system settings (Wi-Fi power & auto-connect, display brightness, screen timeout, touch vibration, touch sensitivity & wake tap count, AXP2101 charge current, GPS/LoRa rails, wake conditions, UI language, UI style, LoRa frequency, CPU frequency, Clock UTC/RTC sync, Start application, Sound enable/volume, Touch swipe, Menu design), selected Clock watch face (`clk_face`), step count (auto-saved every 10 min and on reset), Weather / NASA EPIC / OpenStreetMap preferences, Wi-Fi AP SSID/password/channel, both alarm schedules, and timer ringtone. *(Note: **TV Out** settings are strictly RAM-only and never written to Flash.)* |
| `wifi_creds` | Up to 64 saved Wi-Fi SSID/password pairs in LIFO order (most recently joined network first). |
| `paint_img` | Saved Paint canvas (120×86 pixels, 4 bpp, 5160 bytes in two chunks) plus foreground/background color, stroke size, and brush type. |

---

## 5. Main Menu Page 1: Utilities and Navigation

### 5.1 Calendar

Multi-system monthly calendar (`Mo–Su`) spanning years 2000–2099 with exact Julian Day Number (JDN) conversion. Upper triangles step the year; the second row steps the month. Weekends are highlighted in red and today's RTC date is outlined in cyan.

The top-right calendar badge cycles through **5 calendar systems**:

* **GRE:** Gregorian calendar (default)
* **JUL:** Julian calendar
* **ISL:** Islamic (Tabular Hijri) calendar
* **PER:** Persian (Solar Hijri / Jalali) calendar
* **HEB:** Hebrew lunisolar calendar

### 5.2 Calc (Scientific Calculator & Base Converter)

Up to 12 significant digits, signed infinities (`∞`, `−∞`), and complex number output. The top-right badge cycles through **5 pages** (`F → F2 → F3 → F4 → F5`):

* **Page 1 (`F`):** Digits `0–9`, decimal point, `C`, `+/-`, `%`, `+`, `−`, `×`, `÷`, `=`.
* **Page 2 (`F2`):** Factorial `n!` (exact up to `170!`, log-gamma scientific notation up to `10,000,000!`), `√x`, `ln`, `lg`, `e^x`, `2^x`, `10^x`, `1/x`, `x²`, arbitrary-base logarithm **`log_y`** (`log_y(x)`), `x^y`, `ʸ√x`, constants `π` and `e`, `|x|`, and hardware random `rnd ∈ [0, 1)`.
* **Page 3 (`F3`):** Trigonometric and hyperbolic functions (radians): `sin`, `cos`, `tan`, `cot`, `asin`, `acos`, `atan`, `acot`, `sinh`, `cosh`, `tanh`, `coth`, `sech`, `csch`.
* **Page 4 (`F4`):** Inverse hyperbolic functions: `asinh`, `acosh`, `atanh`, `acoth`, `asech`, `acsch`.
* **Page 5 (`F5`, Number Base Converter):** Converts signed integers and fractions across **BIN (2)**, **OCT (8)**, **DEC (10)**, and **HEX (16)** while preserving exact value across base switches. Keypad provides `0–9`, `A–F`, radix point `.`, `+/-`, `DEL`, and `CLR`; digits invalid for the active base are automatically disabled. Automatically syncs from/to the decimal Calc display when entering or leaving `F5`.

### 5.3 Clock (Real-Time Clock — 8 Watch Faces)

Displays live PCF8563 time and date across **8 selectable watch faces** (`app_clock.h`), cycled via the top-right badge (`1/8`–`8/8`) and automatically persisted to Flash NVS (`clk_face`):

1. **7-Segment Digital (`1/8`):** High-contrast LED/LCD `HH:MM:SS`, timezone offset (`UTC-12..UTC+14`), date, and weekday.
2. **Classic Analog (`2/8`):** 60-tick analog dial with 12 hour markers, hour/minute/second hands, and date window.
3. **Matrix Digital Rain (`3/8`):** Animated falling green glyph columns behind a glowing digital time HUD.
4. **Metro 2033 Nixie (`4/8`):** Armored steel bezel with four bolts, glowing orange Nixie tubes (`HH:MM` + mini `SS`), blue stealth visibility LED, 10-segment gas-mask filter bar, and Geiger counter readout.
5. **GTA Vice City / Miami 86 (`5/8`):** Synthwave sliced sunset, palm-tree silhouettes, neon grid horizon, retro Miami typography, and wanted stars.
6. **Fallout Pip-Boy 3000 Mk IV (`6/8`):** Phosphor-green CRT watch face with Vault-Boy silhouette, scanlines, and HP/AP status bars.
7. **Umbrella Corporation (`7/8`):** 8-segment red-and-white emblem with Bio-Level 4 laboratory terminal time readout.
8. **New Year (`8/8`):** Festive winter night scene with a twinkling multi-color hanging garland, two decorated spruce trees topped with golden stars, animated falling snowflakes, a geometric snowflake emblem and golden year readout, a snow-capped midnight `HH:MM:SS` time card framed in gold and crimson, and a crimson `* HAPPY NEW YEAR! *` footer showing date, weekday, and UTC offset.

*(Manual RTC time/date editing, UTC timezone selection, and one-tap **GPS** / **NTP** clock synchronization live under **Settings → Clock**.)*

### 5.4 GPS (MIA-M10Q GNSS Receiver)

Communicates at 38400 baud (NMEA 0183 + binary UBX protocol) across **5 pages** toggled via the top-right badge (`1/5`–`5/5`):

* **Page 1/5 (Telemetry):** Latitude, longitude (6 decimals), altitude (m), speed (km/h), satellite UTC time, tracked satellite count, and status (`HDOP` or `Error` if no UART bytes arrive for >5 s).
* **Page 2/5 (Skyplot):** Polar projection (N/E/S/W, 0°, 30°, 60° rings) for up to 24 satellites across GPS (`G`, green), GLONASS (`R`, cyan), Galileo (`E`, orange), and BeiDou (`B`, magenta). Filled circles show active SNR; white outlines mark satellites used in fix (`$xxGSA`).
* **Page 3/5 (SNR Bar Chart):** Signal-to-noise ratio (0–60 dB-Hz) for the 12 strongest satellites, average SNR, and color quality bands (`<15`, `15–24`, `25–34`, `35+` dB).
* **Page 4/5 (UBX-MON-VER & UBX-MON-RF):** Polls and decodes `UBX-MON-VER` (`0x0A 0x04`: software version, hardware version, ROM/FW/protocol extensions) and `UBX-MON-RF` (`0x0A 0x38`: antenna status & power, CW jamming indicator, AGC %, noise per ms, and I/Q offsets).
* **Page 5/5 (UBX-NAV-STATUS):** Polls and decodes `UBX-NAV-STATUS` (`0x01 0x03`: `gpsFix` type, `gpsFixOk`, `iTOW`, `TTFF` time-to-first-fix, `MSSS` uptime since startup, `flags`/`fixStat`, PSM state, Spoofing Detection state, and Carrier Phase solution flags).

### 5.5 IR remote control

Transmits custom hex codes (up to 8 hex digits) over the IR12-21C emitter. Page 1 offers `0–9`, `A–F`, `CLR`, **Test LED** (5 flashes of 150 ms visible on a phone camera; shows `TEST`), and **Send** (shows `SENT`). The gear opens settings for protocol (**NEC** 32-bit, **RC-5** 14-bit, **RC-6** Mode 0) and carrier frequency (**33, 36, or 38 kHz**).

### 5.6 Step counter

Shows cumulative steps counted continuously in both active mode and **ESP32-S3 Light Sleep**, alongside the active sensor mode (`BMA423 HW Pedometer` when compiled with `SensorLib`, or `BMA423 FIFO Sleep+Active` using the 1024-byte 25 Hz hardware FIFO burst-drained silently during Light Sleep). During sleep drains, `app_step_counter.h` exits `adv_power_save` (`600 µs` settle + chip ID `0x13` check), discards `0x8000`/zero/`0xFF` sentinel frames, gates out stationary batches (`< 0.22g` span), and requires 3 consecutive rhythmic steps before committing — preventing false step counts when the watch rests motionless on a table. Steps auto-save to Flash every 10 minutes; top-right **0** resets the counter and writes zero to Flash immediately.

### 5.7 Inclinometer

Dual-axis digital bubble level (20 Hz) with 15°, 30°, and 45° rings (`app_inclinometer.h`). Within ±1.5° on both axes, the bezel and bubble turn green (`LEVEL`); beyond 25°, the bubble turns orange. Numeric `X ANGLE` and `Y ANGLE` readouts sit at the bottom.

### 5.8 Earth / Satellites

Interactive 3D globe (72×64 continent bitmap, sunlight, twilight, atmospheric glow, 7 continent labels, 7 cities, and yellow live GPS pin; `app_earth_sat.h`). Drag to rotate. Top-right **S** toggles real-time J2-precessed orbital tracks and icons for **Kinosputnik** (cyan dashed, 97.77° inclination) and the **ISS** (NORAD 25544, orange dashed, 51.63° inclination).

### 5.9 Settings

Scrollable list of **17 system items** (`app_settings.h`; tap **OK** to save to Flash, **Cancel** to discard):

| # | Setting | Range / Options (Default) | Description |
| --- | --- | --- | --- |
| 1 | **Wi-Fi** | `ON / OFF` (`ON`); Autoconnect `ON / OFF` (`ON`) | Master Wi-Fi power switch and 60 s background auto-reconnect toggle. When Wi-Fi is OFF, *Wi-Fi autoconnect* and all 13 Wi-Fi-dependent app icons are automatically deactivated. |
| 2 | **Display light intensity** | `5%–100%` (`94%`) | Active screen brightness with live slider preview. |
| 3 | **Display light time** | `0..180 s` (`30 s`) | Inactivity timeout before Light Sleep (`0 s` = `NEVER OFF`). Confirming any non-zero value with **OK** resets the wrap-safe idle timer cleanly and keeps the display awake for the full selected timeout. |
| 4 | **Touch vibration** | `ON / OFF` (`ON`) | Short 35 ms haptic feedback on screen taps. |
| 5 | **Touch sensitivity** | Reg. `0x80`: 30–80 (`50`); `2x`/`3x TAP` | FT6236/FT6336U threshold register and wake tap gesture count. |
| 6 | **Charge current** | `100 / 200 / 300 / 400 mA` (`200 mA`) | AXP2101 battery charge current (reg. `0x62`). |
| 7 | **Power settings** | `GPS power`, `LoRa power` | Independent 3.3 V rail toggles for GPS (`BLDO1`, gates **GPS** & **GPS SDR**) and LoRa (`ALDO4`, gates **Lora SDR**). |
| 8 | **Wake condition** | `Touch`, `BMA423`, `IO0 Button` | Independent checkboxes selecting which hardware sources wake from Light Sleep. |
| 9 | **Interface language** | **11 languages** (`English`) | English, Russian, Simplified Chinese, Arabic, Persian (Farsi), Hebrew, French, German, Italian, Spanish, Polish. |
| 10 | **Interface style** | **16 themes** (`Color`) | 10 classic palettes (Color, Red, Green, Blue, White, Yellow, Pink, Cyan, Orange, White Inverted) plus **6 thematic multi-stop color styles** with 3-stripe preview swatches: **Matrix**, **Metro 2033**, **GTA (Miami)**, **Fallout (Pip-Boy)**, **Umbrella Corporation**, and **New Year theme**. |
| 11 | **Lora frequency** | `433 / 868 / 915 / 920 MHz` (`868 MHz`) | Regional SX1262 LoRa frequency band used by **Lora SDR** and saved to Flash. |
| 12 | **CPU frequency** | `80 / 160 / 240 MHz` (`80 MHz`) | ESP32-S3 CPU clock applied live via `setCpuFrequencyMhz()` and saved to Flash. |
| 13 | **Clock** | Date/time, `UTC-12..+14`, **GPS** / **NTP** | Full PCF8563 RTC field editor with orange underline selector and one-tap **GPS** (valid fix) or **NTP** (`pool.ntp.org` / `time.nist.gov`) sync. |
| 14 | **Start application** | **70 screens** (`Main menu`) | Scrollable picker selecting which screen launches automatically in `setup()` after the 1-second boot splash (`Main menu` or any of the 69 apps; saved in NVS `"start_app"`). |
| 15 | **Sound** | `ON / OFF` (`ON`); `0%–100%` | Global audio enable switch and speaker volume slider for UI and game sound effects on MAX98357A (`snd_en`, `snd_vol`). |
| 16 | **Touch swipe** | `ON / OFF` (`OFF`) | Enables or disables smooth live-drag horizontal finger-swipe page flipping in the main menu (Icons & Pip-Boy designs; `OK` saves to NVS `"touch_swipe"`, `Cancel` discards). |
| 17 | **Menu design** | `Icons` / `Pip-Boy` (`Icons`) | Switches main menu between standard 3×3 hexagonal icons and Fallout **Pip-Boy** phosphor-green tabbed list mode with enlarged font, scroll buttons, and smooth page transitions (`OK` saves to NVS `"menu_design"`, `Cancel` discards). |

---

## 6. Main Menu Page 2: Networking, RF, and Audio

### 6.1 Wi-Fi connect

Cleanly releases the BLE radio and scans up to 32 nearby APs (with automatic recovery retry if needed, sorted by RSSI, padlocks on encrypted networks). Encrypted APs open a 4-page keyboard (`1/4–4/4`, `abc/ABC`, `<-`, `Enter`). Successful joins (10 s timeout) save credentials to Flash in LIFO order.

### 6.2 Wi-Fi list

Displays up to 64 saved networks (newest at top). Tapping an entry shows its SSID and stored password with **OK**, **Connect**, and **Delete** buttons.

### 6.3 Wi-Fi analyzer

Monitors 2.4 GHz channel occupancy across channels 1–11 every 2.5 s, weighting RSSI and adjacent-channel overlap (±1, ±2). Color scale: green (<35%), orange (35–69%), red (≥70%).

### 6.4 Wi-Fi info

Scrollable 14-item view of the active AP: SSID, saved password, internet reachability (TCP port 53 probe to `1.1.1.1`/`8.8.8.8`), PHY modes (`802.11 b/g/n/LR`), RSSI (dBm and %), gateway IP, local IP, channel and width (20/40 MHz), BSSID, OUI vendor, auth mode, WPS state, unicast cipher, and group cipher.

### 6.5 Wi-Fi jam detect

Uses promiscuous mode hopping across channels 1–11 (200 ms dwell) to count **Deauthentication** (`0x0C`) and **Disassociation** (`0x0A`) frames (0–250 pkt/s; ≥30 pkt/s triggers `WI-FI JAM ALERT`). Pauses active Wi-Fi during monitoring and reconnects automatically on exit (**X**).

### 6.6 Hosts scan

Non-blocking ARP sweep of the current `/24` subnet (`.1–.254` in batches of 6 IPs, up to 32 hosts; gateway and watch pinned first). Selecting a host queries NetBIOS (`UDP 137`) and probes TCP ports `80`, `443`, `22`, `53`, `8080`, showing IP, MAC, OUI vendor, role, RTT (ms), and open ports.

### 6.7 Bluetooth scan

Runs a non-blocking asynchronous 3-second BLE 5.0 active scan (up to 32 devices sorted by RSSI, 5.5 s watchdog timeout, 50% duty cycle for Wi-Fi coexistence). Enables Wi-Fi modem sleep if connected or pauses Wi-Fi if disconnected, then cleanly deinits BLE and restores Wi-Fi STA afterward. Detail cards display name, MAC, vendor (Bluetooth SIG Company ID or OUI), RSSI, TX power, address type, GAP appearance, and Service UUID.

### 6.8 Sound spectrometer

PDM microphone FFT spectrum analyzer and Spectroid-style waterfall (16 kHz, 256-point Hann FFT, ≈18 Hz refresh). Upper chart plots 112 logarithmic bands from 62.5 Hz to 8000 Hz with Peak Hold and interpolated peak Hz/dB; lower area scrolls a 32-color Inferno/Magma waterfall.

### 6.9 Sound generator

Continuous MAX98357A I2S synthesizer (22050 Hz, Core 0 FreeRTOS task): frequency 20–12000 Hz (center tap cycles ±1, ±10, ±100, ±1000 Hz), volume 0–100% (5% steps), 6 waveforms (`Sine`, `Square`, `Tri`, `Saw`, `White`, `Pink`), and `SOUND: ON/OFF` toggle.

---

## 7. Main Menu Page 3: References, Telemetry, and Weather

### 7.1 ASCII table

Full 256-code table covering ASCII (0–127, including control mnemonics `NUL–US`, `SP`, `DEL`) and Windows-1251 Cyrillic (128–255, 5×7 bitmap glyphs). Shows `DEC`, `HEX`, and `CHR` (32 pages of 8 rows).

### 7.2 Periodic table

All 118 elements across 4 pages (1/4: Groups 1–6, 2/4: 7–12, 3/4: 13–18, 4/4: Lanthanides 57–71 & Actinides 89–103) color-coded across 10 categories. Tapping any element shows symbol, name, category, atomic number, atomic mass (u), STP density (g/cm³), melting point, and boiling point (°C).

### 7.3 Food e-additives

Offline database of 100 additives (`E100–E967`, 20 pages of 5 rows) with color-coded hazard ratings (green = Safe, cyan = Low, orange = Moderate, red = High) and detail cards.

### 7.4 Temp. sensor

Auto-scaled 60-sample (1 Hz) live chart tracking **three onboard sensors simultaneously**: **ESP32** die (red), **BMA423** accelerometer (orange), and **AXP2101** PMU die (yellow, 14-bit ADC reg. `0x3C`/`0x3D`). Three bottom cards show live readouts for all three sensors in °C, K, and °F; tapping any card switches the chart's unit.

### 7.5 Accel. sensor

Live 3-axis acceleration plot (5 Hz, 60 samples) for **X** (red), **Y** (green), and **Z** (cyan) in m/s² with three numeric cards below.

### 7.6 Sun activity (NOAA SWPC)

Fetches space weather over HTTPS from `services.swpc.noaa.gov` (Wi-Fi required; `app_sun_activity.h`) using **PSRAM-allocated buffers** (`MALLOC_CAP_SPIRAM`) for downloaded JSON payloads so internal ESP32 DRAM is never exhausted. Top-right badge cycles 3 views:

* **Now:** Planetary `Kp` (1–9, `Quiet` to `G5 Extreme`), NOAA R/S/G scales, solar wind (km/s), IMF `Bt/Bz` (nT), `F10.7` flux (sfu), Kyoto `Dst` (nT), and **REFRESH**.
* **3d:** Observed and predicted 3-hour `Kp` timeline (storm threshold `Kp = 5`) plus a 3-day NOAA forecast table (G, peak Kp, R%/S%).
* **Dst:** 30-day 10.7 cm solar radio flux chart and 24-hour Kyoto Dst bar chart (0 nT and −50 nT thresholds).

### 7.7 Weather

Fetches current conditions, astronomy, and a 7-day forecast from **WeatherAPI** (Wi-Fi required) using a **32 KB streaming PSRAM buffer** (`MALLOC_CAP_SPIRAM`) with a zero-copy JSON extractor to prevent internal ESP32 DRAM fragmentation; PSRAM is automatically freed after parsing and on exit (**X**). Bottom controls toggle **AUTO** (Wi-Fi IP with automatic GPS fallback) / **MANUAL** and open a list of **53 world capitals**. Displays temperature, feels-like, humidity, wind, pressure, sunrise/sunset, and moon phase; top-right **7d** opens the 7-day forecast.

> **API Key Requirement:** For the **Weather** application to work properly, generate your own API key on WeatherAPI and enter it in the `WEATHER_API_KEY` constant before compiling.

### 7.8 System info

Scrollable live telemetry viewer (5 rows per screen): **23 base rows** covering device, firmware, version, RTC time/date/timezone, Wi-Fi status and IP/RSSI, ESP32 eFuse serial, CPU/cores/frequency, Heap RAM, PSRAM, Flash, ESP32 and BMA423 temperatures, battery charge stage (`Pre-charge`/`CC`/`CV`/`Full`/`Discharging`), AXP2101 `VBAT`/`VBUS`/`VSYS`, PMU die temperature, active rail count, and AXP2101 register telemetry (`0x15` input limit, `0x16` current limit, `0x62` charge current). When **GPS power** is enabled in Settings, **6 additional GNSS rows** (29 rows total) append live **UBX-MON-VER** (SW/HW/FW version) and **UBX-MON-RF** (antenna, CW jamming, AGC, noise) telemetry.

### 7.9 About firmware

Displays firmware name (`VRXFILE-FW-TWatch-S3`), version (`2.0.0`), target device (`LILYGO T-Watch S3 Plus`), author (`Rostislav Varzar`), and contact emails.

---

## 8. Main Menu Page 4: Timekeeping, Signaling, Diagnostics, and Vibration

### 8.1 Alarm

Two independent alarms (**ALARM 1** and **ALARM 2**) with time editor, `ON/OFF` toggle, ringtone (`Beep` 2400 Hz or `Bell` 880 Hz), and **Snooze** (5, 10, 15, 20, or 30 min). Wakes the display from any screen with a pulsing modal offering **Cancel** and **Snooze**.

### 8.2 Stopwatch

0.01 s precision (20 Hz refresh), auto-switches to `HH:MM:SS` past 1 hour, 60-second progress bar, **Start/Stop/Reset** controls, and background counting.

### 8.3 Timer

Countdown up to `23:59:59` with `Beep`/`Bell` ringtone selection and **Start/Pause/Reset** controls. Wakes the display on completion with a `TIMER FINISHED` modal and **OK** button.

### 8.4 Flashlight

8-color screen floodlight (`White`, `Red`, `Green`, `Blue`, `Yellow`, `Orange`, `Pink`, `Cyan`) with independent 5%–100% brightness slider. Keeps display awake while ON and restores normal brightness on OFF or exit (**X**).

### 8.5 SOS signal

Immediately transmits continuous ITU `... --- ...` (160 ms unit) across three synchronized channels: maximum-volume 2400 Hz dual-harmonic tone, 100% screen strobe, and DRV2605L vibration. Tap **X** to stop.

### 8.6 Morse code

Expanded interactive table of **87 entries**: 26 English letters (`EN`: A–Z), 33 Russian letters (`RU`: А–Я, Ё), **10 Digits** (`0-9`: 0–9 per ITU-R M.1677), and **18 Punctuation marks** (`SYM`: `. , ? ! : ; - / ( ) " ' = + @ & _ $`). Top-right button jumps across sections (`EN → RU → 0-9 → SYM`). Tapping any row plays its Morse code at 800 Hz CW (110 ms dot, 330 ms dash) with synchronized visual element highlighting.

### 8.7 Test watch (Hardware Diagnostics)

Interactive **8-mode hardware diagnostics suite** (`app_test_watch.h`) presented as a scrollable menu (`UP`/`DOWN` buttons on the right) for verifying every major T-Watch S3 Plus subsystem:

1. **Test display:** Cycles ST7789V solid R/G/B/W/K fills, color bars, gradient, and checkerboard patterns.
2. **Test touch:** Displays live FT6236/FT6336U `(X, Y)` coordinates, touch state, and finger drawing trail.
3. **Test vibro:** Triggers repeatable DRV2605L ERM haptic pulses with live status confirmation.
4. **Test speaker:** Plays test tones and melodies over the MAX98357A I2S amplifier.
5. **Test microphone:** Captures 16 kHz SPM1423HM4H-B PDM I2S audio, rendering a live VU meter, peak hold, and 32-sample waveform.
6. **Test BMA423:** Probes I2C chip ID (`0x13`) and renders live 3-axis `X/Y/Z` acceleration bars, tilt angles, die temperature, and step counter.
7. **Test GPS:** Monitors `BLDO1` rail status, UART 38400 baud byte rate, valid NMEA sentences, satellite count, and coordinates.
8. **Test RTC:** Checks PCF8563 (`0x51`) I2C ACK, 32.768 kHz second ticks, and live date/time registers.

### 8.8 Paint

120×86 logical canvas (2×2 scaled into 240×172) that auto-loads saved artwork from Flash. Top-right **CLR** clears the canvas; bottom toolbar cycles 10 brush colors (`COL`), 6 backgrounds (`BG`), 4 widths (`2px–12px`), 4 brush types (`RND`, `SQR`, `SPR`, `DSH`), and saves to Flash (`SAVE`).

### 8.9 Accel. spectrometer

BMA423 vibration FFT spectrometer: switches the accelerometer to **200 Hz** on entry (100 Hz Nyquist, 128-point Hann FFT, 1g DC removal, ≈12.5 Hz refresh) and restores 50 Hz on exit. Plots 112 logarithmic bands (1.56–100 Hz), Peak Hold, and a 32-color waterfall. Top-right badge cycles **MAG**, **X**, **Y**, and **Z**.

---

## 9. Main Menu Page 5: Bluetooth HID, Electronics, and Wi-Fi SDR

| Grid Position (3×3) | Application | Summary |
| --- | --- | --- |
| Row 1 (1–3) | Bluetooth keyboard / mouse / presenter | Wireless BLE HID peripherals for PCs and mobile devices |
| Row 2 (4–6) | Color table / Resistor table / Voltage divider | Color reference, IEC resistor decoder, divider calculator |
| Row 3 (7–9) | Note chart / PCB trace width / Wi-Fi SDR | Musical note frequencies, IPC-2221 trace width, 2.4 GHz SDR |

> **Bluetooth HID Radio & Security Note (9.1–9.3):** While any BLE HID app is open, Wi-Fi STA is temporarily paused to free ≈65 KB of internal DRAM and prevent 2.4 GHz radio contention. All HID profiles use LE Secure Connections + Bonding (compatible with Windows, Android, iOS, macOS, and Linux). Exiting (**X**) cleanly disconnects BLE HID and automatically restores Wi-Fi.

### 9.1 Bluetooth keyboard (BLE HID Keyboard)

Emulates a full 104-key PC keyboard advertised as `T-Watch S3 KB`. The header displays BLE status (`Starting...` / `Pairing` / `Connected` / `Error`), last transmitted combo, and 4 sticky modifier chips: **Ctrl, Shift, Alt, and Win** (tapping an armed `Win` chip again sends standalone Left GUI / Start / Spotlight). Host Lock LEDs (`Caps`, `NumLk`, `ScrLk`) highlight green when active. The persistent bottom row provides `abc/ABC` (Shift), `Space`, `<-` (Backspace), and `Enter`. The top-right badge cycles **8 pages**:

* **1/8–3/8:** Full QWERTY letters and punctuation (including `\` and `` ` ``).
* **4/8:** Digits `1–0`, `-`, `=` (shifted: `! @ # $ % ^ & * ( ) _ +`).
* **5/8:** Function keys `F1–F12`.
* **6/8:** Navigation and editing (`Esc`, `Tab`, `Ins`, `Del`, `Home`, `End`, `PgUp`, `PgDn`, arrows).
* **7/8:** System locks and numpad operators (`Caps`, `NumLk`, `ScrLk`, `PrtSc`, `Pause`, `Menu`, `KP/`, `KP*`, `KP-`, `KP+`, `KP.`, `KPEnt`).
* **8/8:** Full numeric keypad (`KP0–KP9`, `KP.`, `KPEnt`).

### 9.2 Bluetooth mouse (BLE HID Air Mouse)

Emulates a wireless mouse advertised as `T-Watch S3 Mouse`. Cursor motion streams at **40 Hz** from the BMA423 accelerometer (5° deadzone, smooth quadratic acceleration, live mini tilt radar). Tap top-right **ZERO** (or the radar) to recenter the neutral wrist angle.

Three control columns provide: left — single left click (**L CLICK**) and double left click (**2x L**); center — interactive scroll wheel (**WHL**: drag up/down in 12 px steps or tap top/bottom arrows); right — right click (**R CLICK**) and middle click (**M CLICK**).

### 9.3 Bluetooth presenter (BLE HID Slide Clicker)

Single-screen presentation remote advertised as `T-Watch S3 Pres` (BLE HID Keyboard profile). Provides 9 large buttons across 4 rows: `< Left` and `Right >`, `Page Up` and `Page Down`, `F5` (start from beginning), `Shift + F5` (start from current slide), `Esc` (exit slideshow), `B`, and `.` (screen blackout shortcuts).

### 9.4 Color table (RGB / CMYK Reference)

Directory of **32 named colors** with swatches and `#RRGGBB` hex codes (6 rows per screen with right scrollbar). Top-right badge toggles list values between **RGB** and **CMYK**. Tapping any row opens a detail card with a large swatch preview and all four encodings: `#RRGGBB`, `RGB`, `CMYK`, and 16-bit `RGB565` (`0xXXXX`).

### 9.5 Resistor table (IEC 60062 Decoder)

Interactive 12-color **IEC 60062** resistor code table and live axial resistor decoder. Top-right button toggles **4-band** (`4B`) and **5-band** (`5B`) modes. Tap a band chip (`B1`, `B2`, `B3`, `Mul`, `Tol`) below the resistor diagram, then select a valid color from the scrollable 12-color table to calculate resistance (`Ohm`, `kOhm`, `MOhm`, `GOhm`) and tolerance (`+/-%`) in real time.

### 9.6 Voltage divider (Divider Calculator)

Interactive resistive divider calculator (`Vout = Vin · R2 / (R1 + R2)`) featuring a live mini schematic (`Vin → R1 → Vout → R2 → GND`) alongside instant readouts for **Vout**, transfer ratio (**%**), current **I** (`uA`/`mA`/`A`), and dissipated power **P** (`uW`/`mW`/`W`).

Three SpinBox rows below (defaults: 5.0 V, 10 kOhm, 20 kOhm → 3.33 V):

* **Vin:** 0.1–100.0 V; tap center to cycle step (`0.1V`, `0.5V`, `1V`, `5V`).
* **R1 (top) & R2 (bot):** 48 standard E-series values (`1.0–820`); `-/+` step across decades and units, while tapping center cycles `Ohm / kOhm / MOhm`.

### 9.7 Note chart (Musical Frequency Reference)

Equal-temperament (`A4 = 440.00 Hz`) reference table covering **9 octaves (`0–8`, `C0`–`B8`)**. Displays the selected note name, solfège (`Do–Si`), MIDI note number, and exact frequency in Hz. Tap any of the 12 semitone tiles (`C` through `B`) or step octaves at the bottom; top-right **SND / MUTE** toggles 320 ms preview tones via the MAX98357A speaker (clamped to 80–5000 Hz).

### 9.8 PCB trace width (IPC-2221 Calculator)

Calculates minimum copper trace width using the **IPC-2221** formula for **External (`EXT`, `k = 0.048`)** or **Internal (`INT`, `k = 0.024`)** layers (toggled via the top-right badge). Displays required width in **mm** and **mil**, plus copper resistance and voltage drop over a 10 cm trace at `25 + ΔT °C`.

Three bottom parameter controls:

* **Current (`I`):** `0.1–30.0 A` (center tap cycles step `0.1A / 0.5A / 1.0A / 5.0A`).
* **Temp. rise (`ΔT`):** temperature rise in `°C` (center tap cycles step `1 / 5 / 10 °C`).
* **Copper thickness:** `0.5 / 1.0 / 1.5 / 2.0 / 3.0 / 4.0 oz` (`17.5–140 µm`).

### 9.9 Wi-Fi SDR (2.4 GHz Spectrum Analyzer)

Promiscuous-mode 2.4 GHz RF spectrum analyzer and 48-row Inferno/Magma waterfall spanning Wi-Fi **channels 1–13** (`2407–2477 MHz`, 52 spectral bins) with live Peak Hold and `M / D / C` (Management / Data / Control) frame counters.

* **Top-right badge:** toggles **SCAN** (65 ms hop across CH 1–13) and **LOCK** (85 ms dwell on the tuned channel).
* **Interactive tuning:** tap anywhere on the spectrum/waterfall or use bottom **CH−** / **CH+** buttons to move the tuned channel cursor.
* **Bottom controls:** **PK RST** clears Peak Hold; **AUD** toggles optional MAX98357A audio demodulation of RF activity. Active Wi-Fi STA is paused while open and restored on exit (**X**).

---

## 10. Main Menu Page 6: RF Sensing, SoftAP, Space Imagery, SDR, Decoders, and Physics

| Grid Position (3×3) | Application | Summary |
| --- | --- | --- |
| Row 1 (1–3) | Wi-Fi CSI / Wi-Fi AP / NASA EPIC photo | Motion sensing via CSI, SoftAP hotspot, DSCOVR Earth imagery |
| Row 2 (4–6) | GPS SDR / Lora SDR / DTMF table | GNSS L1 & LoRa Sub-GHz SDR analyzers, ITU-T Q.23 DTMF tone table |
| Row 3 (7–9) | DTMF decoder / Morze decoder / Standard Model | Live mic DTMF & EN/RU Morse decoders, Standard Model of Elementary Particles |

### 10.1 Wi-Fi CSI (Motion Detector)

Real-time Channel State Information (CSI) motion detector operating on 52 active 802.11n LLTF subcarriers with AGC-invariant amplitude normalization and fast alpha-max-beta-min magnitude estimation.

* **Modes (top-right toggle):**
  * **Promiscuous (optimized default):** Rate-limited ISR (`40 ms` floor), rapid `6`-frame calibration, `750 ms` channel hunting during calibration, and `180 ms` redraw cadence so Promiscuous mode calibrates swiftly without stalling the UI.
  * **STA:** Captures CSI from the active router connection using lightweight UDP keepalive probes.
* **Display & Controls:** Shows calibration progress, live motion delta score, subcarrier amplitude profile, scrolling motion history graph, and a **Set Baseline** button to recalibrate to the current room environment.

### 10.2 Wi-Fi AP (Wireless Access Point)

Turns the T-Watch S3 Plus into a standalone 2.4 GHz Wi-Fi SoftAP hotspot (`app_wifi_ap.h`):

* **Controls:** **Start** and **Stop** buttons launch or halt the SoftAP, **CH− / CH+** selects the Wi-Fi channel (`1–13`), and **Set name** / **Set password** open the 4-page on-screen keyboard (matching *Wi-Fi connect*) to customize the SSID and WPA2 password.
* **Flash Persistence:** SSID, password, and Wi-Fi channel are saved automatically to `watch_cfg` Flash memory.
* **Status & Sleep Guard:** Displays AP state, IP address (`192.168.4.1`), and connected station count (`STA: N`). While at least 1 client is connected, auto-sleep is inhibited; when 0 clients are connected, normal sleep behavior applies.
* **Safe Exit:** Tapping the top-left **X** button automatically stops the SoftAP, returns to the main menu, and restores normal Wi-Fi STA operation.

### 10.3 NASA EPIC photo (DSCOVR Earth Imagery)

Downloads and displays near-real-time full-disc Earth satellite photographs from the **NASA DSCOVR EPIC API** (`https://epic.gsfc.nasa.gov/api/...`) (`app_nasa_epic.h`):

* **PSRAM Processing:** All JSON metadata and downloaded satellite JPEG images are allocated and decoded strictly in **PSRAM** (`MALLOC_CAP_SPIRAM`) to prevent internal ESP32 DRAM exhaustion, and freed cleanly on exit.
* **Two-Screen Layout:** The primary screen displays the Earth satellite image cleanly without clutter; tapping the **top-right settings button** switches to the configuration screen.
* **Location & Layers:** Select **AUTO** (Wi-Fi IP with GPS fallback) or **MANUAL** (53 world capitals) to choose the satellite capture closest to the target longitude, and pick the imagery layer: **natural** (true color), **aerosol** (UV aerosol index), or **cloud** (cloud optical properties).
* **Exit (`X`):** Returns to the main menu, frees PSRAM buffers, and ensures any active SoftAP is disabled.

### 10.4 GPS SDR (GNSS L1 Spectrum Analyzer)

GNSS RF spectrum analyzer modeled after *Wi-Fi SDR* using u-blox **`UBX-MON-SPAN`** (`0x0A 0x31`) binary telemetry from the MIA-M10Q receiver (`app_gps_sdr.h`).

> **Power Requirement:** Launches **only when `GPS power (BLDO1)` is enabled** in *Settings → Power settings*. If GPS power is OFF, tapping the icon displays a clear prompt and returns safely.

* **Spectrum & Waterfall:** Requests 256-bin RF spectrum blocks from the MIA-M10Q, peak-preserving them into 52 display bins with live Peak Hold and a 48-row Inferno/Magma waterfall, plus header telemetry showing center frequency (`centerHz`, typically `1575.42 MHz` L1), span (`spanHz`), bin resolution (`resHz`), and receiver **PGA gain (dB)**.
* **Controls:** Top-right **SCAN / HOLD** freezes or resumes spectrum updates; bottom buttons provide **< FRQ / FRQ >** cursor tuning (or direct tap on the spectrum), **PK RST** (reset Peak Hold), and **AUD / AUD+** (optional audio demodulation).

### 10.5 Lora SDR (SX1262 Sub-GHz Spectrum Analyzer)

Sub-GHz RF spectrum analyzer modeled after *Wi-Fi SDR* driving the onboard **Semtech SX1262** directly over bare-metal SPI (`<SPI.h>`, `GetRssiInst` `0x15` with zero extra library dependencies) (`app_lora_sdr.h`).

> **Power & Band Requirement:** Launches **only when `LoRa power (ALDO4)` is enabled** in *Settings → Power settings*. The swept frequency band is read automatically from *Settings → Lora frequency*:
>
> * `433 MHz` → **430–440 MHz**
> * `868 MHz` → **863–873 MHz** (default)
> * `915 MHz` → **902–928 MHz**
> * `920 MHz` → **915–928 MHz**

* **Spectrum & Waterfall:** Performs non-blocking 4-bin incremental sweeps across 52 frequency bins (`-120` to `-30 dBm`), plotting live spectrum bars, Peak Hold trace, peak frequency/RSSI header, and a 48-row Inferno/Magma waterfall.
* **Controls & Shutdown:** Top-right **SCAN / LOCK** switches full-band sweep vs. locked-frequency monitoring; bottom controls provide **< FRQ / FRQ >** (or direct spectrum tap), **PK RST**, and **AUD / AUD+**. On exit (**X**), the SX1262 is placed into cold sleep (`SetSleep`) to conserve battery.

### 10.6 DTMF table (ITU-T Q.23 Tone Reference)

Interactive dual-tone multi-frequency (DTMF) reference modeled after *Morse code* (`app_dtmf_table.h`):

* **Full 16-Code Table (`0–9, A–D, *, #`):** Displays every standard ITU-T Q.23 symbol alongside its low-group frequency (`697 / 770 / 852 / 941 Hz`) and high-group frequency (`1209 / 1336 / 1477 / 1633 Hz`), organized with page navigation (`1/2–2/2`) and active row highlight.
* **Tap-to-Play Audio:** Tapping any row synthesizes the exact dual-sine DTMF tone pair through the MAX98357A speaker so it can be heard directly or decoded by telephony equipment and *DTMF decoder*.

### 10.7 DTMF decoder (Microphone Goertzel Decoder)

Real-time acoustic DTMF receiver powered by the onboard **SPM1423HM4H-B PDM microphone** (`16 kHz`) (`app_dtmf_decoder.h`):

* **8-Frequency Goertzel DSP:** Continuously evaluates all 4 low-group and 4 high-group DTMF frequencies with twist/SNR ratio checks and debounce gating to reject speech and background noise.
* **Live Display & History:** Displays the currently detected digit/letter (`0–9, A–D, *, #`), measured low/high frequency pair, signal bar, scrolling decoded character stream, and a top-right **CLR** button to clear the transcript.

### 10.8 Morze decoder (Microphone Morse Decoder)

Real-time acoustic CW/Morse code decoder using the **SPM1423HM4H-B PDM microphone** (`app_morse_decoder.h`):

* **Adaptive Tone & Speed Tracking:** Tracks the incoming CW carrier tone, computes an adaptive noise floor, measures dot/dash durations (`WPM`) and inter-character/word gaps, and decodes letters, digits, and punctuation into a scrolling text area.
* **Bilingual Switch (`EN / RU`):** Dedicated on-screen toggle switches seamlessly between **English (ITU Latin)** and **Russian (Cyrillic)** Morse code tables at any time, alongside a **CLR** button to reset the decoded buffer.

### 10.9 Standard Model (Elementary Particles Reference)

Interactive 2-page reference for the **Standard Model of Elementary Particles** modeled after *Periodic table* (`app_standard_model.h`):

* **Page 1/2 (5×4 Particle Grid — 17 Particles):** Color-coded grid organized by generation (`I`, `II`, `III`), Gauge Bosons (`G`), and Higgs (`H`): **6 Quarks** (`u, c, t, d, s, b` in violet), **6 Leptons** (`e, μ, τ, νe, νμ, ντ` in green), **4 Gauge Bosons** (`g, γ, Z, W` in red), and the **Higgs Boson** (`H` in gold).
* **Particle Properties Card:** Tapping any particle opens a detail dialog displaying its index (`#1–#17`), symbol, name, category, **Mass**, **Charge**, **Spin**, **Forces**, and **Discovery year / lab**, with a green **OK** button to return to the table.
* **Page 2/2 (Forces & Particle Legend):** Summarizes the **Strong Force** (`g`), **Electromagnetism** (`γ`), **Weak Force** (`W±, Z`), and **Higgs Field** (`H`), plus the **Fermions (spin 1/2)** vs. **Bosons (spin 1, 0)** breakdown.

---

## 11. Main Menu Page 7: Classic Board, Arcade, and Fallout 76 Games

| Grid Position (3×3) | Application | Summary |
| --- | --- | --- |
| Row 1 (1–3) | Chess / Checkers / Pac-Man | Full-rules 8×8 Chess & Draughts (AI / 2P + audio), classic 15×15 Pac-Man |
| Row 2 (4–6) | Arkanoid / Flappy Bird / Space Invaders | Brick-breaker, side-scrolling Flappy Bird, retro Space Invaders |
| Row 3 (7–9) | Tetris / Wastelad / Atomic Command | Classic 10×20 Tetris + Fallout 76 Pip-Boy RPG & missile defense |

All nine games on Page 7 follow the unified **Tetris** screen architecture (`240×240` offscreen sprite, top status bar with red **X** and top-right **RST** restart button, compact HUD strip, responsive touch controls, non-blocking `loop()` scheduling, sound effects honoring *Settings → Sound*, and a modal **Game Over** dialog with green **OK**).

### 11.1 Chess

Full-rules 8×8 chess engine (`app_chess.h`) supporting both single-player vs. built-in AI and pass-and-play two-player mode:

* **Complete Chess Rules:** Enforces strict legal move generation (king safety & check filtering), **check**, **checkmate**, **stalemate**, 50-move / insufficient-material **draw**, kingside & queenside **castling**, **en passant** captures, and automatic **queen promotion**.
* **Visual Aids, Audio & Controls:** Tap any friendly piece to highlight all legal destination squares (dots for moves, red borders for captures) plus last-move highlighting and red king warning in check. Plays distinct MAX98357A sound effects for piece moves, captures, checks, and game end. Bottom strip provides **AI / 2P** mode switching and move/turn telemetry; Black AI runs a non-blocking 2-ply minimax search with piece-square tables.

### 11.2 Checkers

Classic 8×8 draughts (`app_checkers.h`) with full tournament capture rules:

* **Mandatory Jumps & Multi-Jump Chains:** Highlights jump-capable pieces whenever a capture is available, enforces mandatory jumps, chains multi-jump sequences automatically on the active piece, and crowns pieces reaching the opposite back rank as **Kings** (4-diagonal movement).
* **AI / 2P Modes & Audio:** Plays synthesized move, jump/capture, king crowning, and win/loss sound effects over MAX98357A. Displays live White/Black piece counts and turn indicator; bottom strip toggles **AI / 2P** mode (2-ply Black AI prioritizing captures, multi-jumps, and promotions), while top-right **RST** starts a fresh game.

### 11.3 Pac-Man

Classic arcade maze game (`app_pacman.h`) rendered on a 15×15 blue-walled corridor grid:

* **Maze, Pellets & Ghosts:** Eat small pellets (`+10 pts`) and 4 corner **Power Pellets** (`+50 pts`) to turn all 4 colored ghosts (**Blinky**, **Pinky**, **Inky**, **Clyde**) frightened blue so they can be eaten for `+200 pts` each. Includes a wrap-around horizontal warp tunnel, 3 lives, and progressive level speedup upon clearing all pellets.
* **Controls & HUD:** Top HUD displays score (`SC`), level (`LV`), remaining lives, and `PLAY/PAUSE` state. Bottom 5-button touch pad provides **`<`**, **`^`**, **`v`**, **`>`**, and **Pause** (`||`), alongside top-right **RST** and a Game Over modal.

### 11.4 Arkanoid

Brick-breaker arcade (`app_arkanoid.h`) with responsive paddle deflection physics:

* **Playfield & Progression:** Features a 5×9 color-coded brick wall (rows worth 50 down to 10 pts), angled ball bounce based on paddle impact offset, 3 lives, and automatic multi-level progression (`+150 pts` level clear bonus with faster ball speed).
* **Controls:** Steer with the bottom 5 buttons (`<<`, `<`, `>`, `>>`, **Pause**) or tap directly inside the playfield to launch the ball and jump the paddle toward the tapped X position.

### 11.5 Flappy Bird

Side-scrolling arcade (`app_flappy_bird.h`) tuned for quick wrist gameplay:

* **Night-Sky Playfield & Dynamic Difficulty:** Renders twinkling stars, parallax clouds, scrolling ground, a golden animated bird, and 3 paired green pipes whose gap narrows (`48 → 36 px`) and scroll speed increases (`2.15 → 3.6 px/tick`) as score climbs.
* **Safe Start, Controls & Medals:** Launches in a hovering **`READY`** state until the first flap so you never crash immediately. Flap by tapping anywhere on the playfield or pressing the bottom **FLAP** / **HOP** buttons (plus **Pause** `||` and top-right **RST**). Tracks session `BEST` score and awards **Bronze** (`5+`), **Silver** (`10+`), and **Gold** (`20+`) medals in the Game Over modal.

### 11.6 Space Invaders

Retro arcade shooter (`app_space_invaders.h`) with classic destructible bunkers and wave escalation:

* **Formation, UFO & Shields:** Features a 4×7 animated alien formation across 3 sprite rows (`30 / 20 / 10 pts`) whose march speeds up as fewer invaders remain, periodic **Mystery UFO** flyovers (`+100 pts`), **3 destructible 4×2 green shields** eroded by both player and enemy fire, and wave-clear bonuses (`+200 × wave`).
* **Controls & HUD:** Top HUD shows score (`SC`), wave (`WV`), 3 life triangles, and `PLAY/PAUSE/OVER` status. Bottom 5 buttons provide **`<<`**, **`<`**, **`FIRE`**, **`>`**, and **Pause** (`||`), and tapping directly inside the arena steers the laser cannon and fires simultaneously.

### 11.7 Tetris

Classic falling-blocks puzzle (`app_tetris.h`): 10×20 well, 7 tetrominoes, wall-kick rotation, ghost landing preview, `NEXT` piece window, score, line count, and levels 1–15 (700 ms down to 120 ms drop interval). Bottom 5 buttons control Left, Right, Down, Rotate, and Pause; top-right **RST** restarts.

### 11.8 Wastelad

Fallout 76 Pip-Boy holotape RPG minigame (`app_wastelad.h`):

* **Overworld & Turn-Based Combat:** Explore a 13×7 phosphor-green Pip-Boy wasteland map collecting bottle caps and stimpaks while encountering Radroaches, Raiders, and Deathclaws. Entering combat transitions into a turn-based RPG battle view with **ATK** (Attack), **HEAL** (Stimpak), and **RUN** commands, XP leveling, and Pip-Boy sound effects.
* **Controls:** Bottom touch pad (`<`, `^`, `v`, `>`, **Pause** `||`) navigates the overworld and triggers combat actions; top-right **RST** starts a new expedition.

### 11.9 Atomic Command

Fallout 76 Pip-Boy missile defense arcade (`app_atomic_command.h`):

* **Defense & Scoring:** Protects 4 iconic landmarks from waves of incoming ICBMs, splitting MIRV warheads, and high-altitude bombers. Tap anywhere in the sky (or use the bottom crosshair/fire buttons) to launch anti-ballistic missiles that detonate into expanding blast rings capable of chaining multiple intercepts.
* **HUD & Progression:** Displays score (`SC`), wave (`WV`), surviving landmarks, and remaining interceptor ammo; awards wave bonuses and accelerates enemy trajectories each wave.

---

## 12. Main Menu Page 8: Fallout 76 Holotape Games, OpenStreetMap, and TV Out

| Grid Position (3×3) | Application | Summary |
| --- | --- | --- |
| Row 1 (1–3) | Zeta Invaders / Grognak & the Ruby Ruins / Automatron | Three Fallout 76 Pip-Boy holotape arcade & RPG minigames |
| Row 2 (4–6) | Nuka Tapper / OpenStreetMap / TV Out | 4-lane Pip-Boy bartender arcade, live OSM tile map, composite CVBS video out |
| Row 3 (7–9) | *(reserved slots)* | Available for future firmware modules |

### 12.1 Zeta Invaders

Fallout 76 Pip-Boy retro alien shooter (`app_zeta_invaders.h`): pits your phosphor-green laser defense cannon against a 4×7 formation of Zetan invaders, saucer UFO bonus flyovers, and destructible bunkers across escalating waves, controlled via bottom directional/fire buttons or direct arena tap.

### 12.2 Grognak & the Ruby Ruins

Fallout 76 Pip-Boy fantasy dungeon RPG (`app_grognak.h`): explore a 13×7 dungeon grid as Grognak the Barbarian, looting treasure chests and potions while fighting turn-based encounters against dungeon creatures and bosses with HP/MP/XP progression, axe strikes, and healing potions.

### 12.3 Automatron

Fallout 4/76 Pip-Boy Robotron-style arena survival shooter (`app_automatron.h`): survive waves of encroaching Protectrons, Eyebots, and Assaultrons inside an enclosed Pip-Boy CRT arena with directional movement, rapid laser fire, escalating robot density, and wave-clear scoring.

### 12.4 Nuka Tapper

Fallout 76 Pip-Boy 4-lane bartender arcade (`app_nuka_tapper.h`): hop between 4 counter lanes to slide chilled Nuka-Cola bottles toward advancing wasteland patrons before they reach the tap, catch sliding empty mugs before they shatter, and collect bonus bottle-cap tips.

### 12.5 OpenStreetMap

Live raster map viewer (`app_openstreetmap.h`, *requires Wi-Fi enabled*):

* **OSM Tile Usage Policy Compliance:** Downloads PNG map tiles from `https://tile.openstreetmap.org/{z}/{x}/{y}.png` (`https://openstreetmap.org`) using a mandatory custom HTTP `User-Agent` header (`VRXFILE-FW-TWatch-S3/2.0 (LILYGO T-Watch S3 Plus; contact: vrxfile@mail.ru)`), enforces request pacing (`120 ms`), respects `Cache-Control` / `ETag` (`If-None-Match`) conditional revalidation, and maintains a **16-slot PSRAM LRU tile cache** (`300 s` min / `3600 s` default TTL) to prevent redundant server hits and avoid OSM blocking.
* **Location & PSRAM Rendering:** Resolves your current position identically to **Weather** (Wi-Fi `auto:ip` → GPS → saved capital fallback) and plots a live position dot on the `240×168` map sprite allocated strictly in **PSRAM** (`MALLOC_CAP_SPIRAM` + `LGFX_Sprite.setPsram(true)`).
* **Controls:** Bottom toolbar provides **Pan** (`<`, `^`, `v`, `>`), **Zoom** (`-` / `+`, levels `2–18`, default `15`), **Auto-Refresh Interval** (`OFF`, `15s`, `30s`, `60s`, `5m`), and **LOC** (re-center on current coordinates). Zoom and refresh interval persist in Flash NVS (`watch_cfg`).

### 12.6 TV Out (Composite Video PAL / NTSC / SECAM)

Live composite video (CVBS) screen mirroring (`app_tv_out.h`) that duplicates the watch's `240×240` display onto a television or CRT monitor through the ESP32-S3 USB data pins **GPIO19 (`D-`)** and **GPIO20 (`D+`)**:

* **Strictly Volatile (RAM-Only) & Charge-Safe Mode Toggle:** The top card switches `GPIO19` / `GPIO20` between **USB Serial** (default) and **TV Out (CVBS)**, reflected immediately by the **`USB`** / **`TV`** badge in the top status bar. By design, **TV Out** state (enabled/disabled, pin swap, video standard) is **never saved to Flash/NVS**, so rebooting the watch always restores **USB Serial** safely. Whenever a USB charger is connected, the firmware automatically disables **TV Out**, switches `GPIO19`/`GPIO20` back to **USB Serial**, and deactivates the **TV Out** icon in the main menu until charging stops.
* **PSRAM Framebuffer:** Allocates the `14,400`-byte (`240×240`, 2 bits/pixel) CVBS mirror buffer in **PSRAM** (`MALLOC_CAP_SPIRAM`, with automatic internal DRAM fallback) on start and frees it via `heap_caps_free()` when stopped.
* **Pin Swap (`IO19 ⇔ IO20`) & Video Standard (`PAL / NTSC / SECAM`):**
  * Left card swaps `GPIO19 ⇔ GPIO20` live in software in case the resistors in your adapter cable are soldered reversed.
  * Right card cycles live through **PAL 50Hz** (`312` lines, `64.0 µs`/line, `240` active lines), **NTSC 60Hz** (`262` lines, `63.5 µs`/line, `224` active lines), and **SECAM 50Hz** (CCIR `312` lines, `64.0 µs`/line, `240` active lines).
* **2-Bit Resistor DAC & On-Screen Schematic (`uUSB(2,3,5) -> R+ESD -> RCA`):**
  * **Micro USB Pin 2 (`D-`, `GPIO19`)** — LSB / Sync via **`1 kΩ`** resistor (controls blanking/black level and sync pulses).
  * **Micro USB Pin 3 (`D+`, `GPIO20`)** — MSB / Luma via **`470 Ω`** resistor (controls pixel brightness/white level).
  * **Micro USB Pin 5 (`GND`)** — Common ground connected to the RCA outer shield and bidirectional **ESD TVS** protection diode clamp.
  * Both resistors sum into the **Yellow RCA** center tip (`75 Ω` load), yielding monotonic 2-bit CVBS voltages (`00` Sync `0.00 V`, `01` Black `~0.20 V`, `10` Gray `~0.43 V`, `11` White `~0.63 V`).

---

## 13. Troubleshooting

| Symptom / Indicator | Likely Cause | Recommended Action |
| --- | --- | --- |
| Display does not wake on a single tap | Watch entered ESP32-S3 Light Sleep (`BL_STATE_OFF`) | Use an enabled source from *Settings → Wake condition*: `2x`/`3x TAP` (60–450 ms apart), BMA423 wrist tilt, or press the **IO0** side button. |
| *GPS* or *GPS SDR* icon is grayed out, or *GPS* shows `Error` | `GPS power (BLDO1)` is disabled or no UART data for >5 s | Enable `GPS power (BLDO1)` in *Settings → Power settings* and test outdoors. |
| *Lora SDR* icon is grayed out | `LoRa power (ALDO4)` is disabled | Enable `LoRa power (ALDO4)` in *Settings → Power settings* and select your band in *Settings → Lora frequency*. |
| Wi-Fi apps, *Weather*, *NASA EPIC*, *Sun activity*, or *OpenStreetMap* icons are grayed out | Master Wi-Fi switch is disabled in *Settings → Wi-Fi* | Enable **Wi-Fi** in *Settings → Wi-Fi* (also unlocks *Wi-Fi autoconnect*), check `INTERNET` in *Wi-Fi info*, and set your personal `WEATHER_API_KEY` for *Weather*. |
| *TV Out* icon is grayed out or reverts to *USB Serial* automatically | Watch is connected to a USB charger (`batteryCharging`) | Normal charging protection — unplug the USB charger to re-enable *TV Out*. |
| USB Serial disappears while *TV Out* is ON, or CRT shows rolling/inverted picture | *TV Out* repurposes `GPIO19`/`GPIO20` for CVBS; cable resistors or TV standard may differ | Toggle **TV Out** off, connect a USB charger, or reboot the watch (always boots in **USB Serial**). Try **IO19 ⇔ IO20** (`SWAP`) and cycle **PAL / NTSC / SECAM** to match your television. |
| Wi-Fi disconnects in *Wi-Fi jam detect*, *Wi-Fi SDR*, *Wi-Fi CSI*, *Wi-Fi AP*, or *Bluetooth HID* | Expected during promiscuous scanning, SoftAP mode, or BLE HID DRAM/radio allocation | Tap **X** to exit; the watch automatically stops SoftAP/BLE/promiscuous mode and restores Wi-Fi STA. |
| Host won't reconnect to *BLE HID* after reflashing | Stale bonding keys cached on the host OS | Remove ("Forget") `T-Watch S3 KB/Mouse/Pres` in host Bluetooth settings and pair again. |
| Touchscreen too stiff or overly sensitive | FT6236/FT6336U threshold needs calibration | Adjust reg. `0x80` (30–80, default 50) in *Settings → Touch sensitivity* and tap **OK**. |
