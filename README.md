# Bikeputer

An open-source GPS bike computer built around my own custom 4-layer ESP32-S3 PCB, with offline street maps, ride logging and an Android companion app.

<img width="1126" height="2000" alt="WhatsApp Image 2026-12-07 at 23 14 30" src="https://github.com/user-attachments/assets/1de08873-5be6-4005-8671-bc129f98cb37" />

## Features

- **Ride screens:** big seven-segment numbers for speed, distance, moving time, elapsed time, average and max speed, climb, altitude and temperature, plus two live map pages (Street and Close)
- **GPS:** u-blox MAX-M10S on GPS, Galileo, GLONASS and BeiDou, with a detailed GPS screen showing every satellite, its signal, fix quality and tips when the fix is poor
- **Offline maps:**
  - **Built-in Europe map:** coastlines, lakes, rivers, roads, borders and town names, all in flash
  - **Street-level map of Ireland on the SD card:** every building, road (with names), path, river, park, wood and rail line, converted from OpenStreetMap
- **Satnav view:** north-up or heading-up, with your ride trail drawn on the map
- **Ride logging:** GPX files on the microSD card, with auto-pause, barometric altitude matched to GPS, and temperature
- **Temperature correction:** the board heats the sensor, so the firmware corrects for it using a model fitted against Met Éireann station data
- **Phone link:** Bluetooth LE file transfer to the Android app, with checksums and automatic resends
- **Developer menu:** battery tests (quick check, discharge, charge), live sensor readouts, a GPS simulator, NMEA console, and button, screen and SD speed tests
- **Battery:** USB-C charging, a battery % that can be calibrated from a full discharge test, and deep sleep at empty to protect the cell

<img width="280" height="425" alt="demo" src="https://github.com/user-attachments/assets/ec20c4ef-03f1-451c-becf-1ab6f0f81b98" />

## Hardware

| Part | Details |
|---|---|
| Microcontroller | ESP32-S3 (bare QFN56 chip, not a module), native USB |
| Flash | W25Q64, 8 MB, QSPI |
| PSRAM | ESP-PSRAM64H, 8 MB, QSPI |
| Display | 1.3" ST7789 240×240 IPS, SPI, P-FET switched backlight (PWM dimming) |
| GPS | u-blox MAX-M10S, external antenna, power switched by a P-FET |
| Sensor | BME280 (temperature, humidity, pressure) |
| Storage | microSD (shared SPI bus) |
| Power | Li-ion cell, TP4056 charger, USB-C, battery and USB voltage sensing |
| Input | 4 buttons: Up, OK, Down, Back |

### PCB

The board is a 4-layer PCB designed in KiCad, with a solid ground plane. The ESP32-S3, flash and PSRAM are placed directly on it rather than using a WROOM module, to keep it compact. It has stitching and thermal vias and a keep-out area under the antenna, and was checked against JLCPCB's design rules.

<img width="1126" height="2000" alt="WhatsApp Image 2026-12-07 at 23 14 30" src="https://github.com/user-attachments/assets/c54cb2d0-eab5-4ef7-9a6b-994e9ebe48e9" />
<img width="1126" height="2000" alt="2-12-07 at 23 14 30" src="https://github.com/user-attachments/assets/a052846b-302b-4e7c-bcad-ed81241dd27a" />


### Pin mapping

| Function | GPIO |
|---|---|
| Buttons: Up / OK / Down / Back | 4 / 5 / 6 / 0 (BOOT) |
| TFT CS / DC / RST / Backlight | 10 / 9 / 8 / 7 |
| SPI SCK / MOSI / MISO | 12 / 11 / 13 |
| SD card CS | 14 |
| GPS power enable (low = on) | 16 |
| GPS TX / RX (from the ESP32's side) | 17 / 18 (38400 baud) |
| I2C SDA / SCL (BME280) | 41 / 42 |
| Battery / USB voltage sense | 1 / 2 |
| Status LED | 21 |

## Firmware

Built with **PlatformIO** in VS Code, written in Arduino C++.
To flash, plug in USB-C and press Upload in PlatformIO. If the board doesn't show up, hold **BOOT**, press **RESET**, then release **BOOT** to enter the bootloader.

### Controls

| Screen | Up / Down | OK | Hold OK | Back |
|---|---|---|---|---|
| Menus | Move | Select | – | Back |
| Ride | Change page | Pause / resume | Ride menu (save / discard) | Ride menu |
| Map | Zoom in / out | Exit | North-up / heading-up | Exit |
| Developer screens | Move / scroll | Select | Back | Back |

### Code layout

| File | What it does |
|---|---|
| `main.cpp` | Screens, menus, ride logic, sensors, main loop |
| `MapView.h` | Map renderer: globe, built-in Europe map, SD street map, trail, labels, rotation |
| `MapTiles.h` | Reads the SD card map pack and keeps recent map tiles in PSRAM |
| `Features.h` / `Coast.h` | Built-in map data (Natural Earth) |
| `PhoneLink.h` | Bluetooth LE file service for the app |
| `GpsInfo.h` | Its own NMEA parser for satellites, signal and fix quality |
| `Ride.h` / `GpxLog.h` | Ride stats, auto-pause and GPX writing |
| `DevMode.h` | Developer menu, battery tests, GPS simulator |
| `SevenSeg.h` | Seven-segment digit drawing |

## Street maps

The SD card map is built from an OpenStreetMap extract by `tools/build_map.py`. It turns the extract into a single pack file with three zoom levels of vector tiles, which the bikeputer draws itself.

```bash
pip install osmium shapely numpy
# download e.g. ireland-and-northern-ireland-latest.osm.pbf from Geofabrik
python tools/build_map.py ireland-and-northern-ireland-latest.osm.pbf ireland.bpm
```

Copy the result to the SD card as `map/ireland.bpm`. All of Ireland comes to about 190 MB.

## Android app

An app with two buttons:

- **Link to device:** finds the bikeputer over Bluetooth LE, lists the rides on its SD card, and downloads them with checksum checks
- **View rides:** shows your downloaded rides, or any GPX file from your phone, with:
  - the route on a dark OpenStreetMap map, coloured by speed
  - elevation, speed, gradient and temperature graphs that move a marker along the map as you drag
  - full ride stats, per-km splits, best efforts, detected climbs and time in each speed zone
  - export to Downloads and sharing (e.g. to Strava)

It's a native Android WebView app, built without Gradle. The APK is in [Releases](../../releases).

<img width="1126" height="2000" alt="3" src="https://github.com/user-attachments/assets/2ea2b870-d26d-4235-bd73-71bdcc0ee071" />
<img width="945" height="2048" alt="WhatsAp44444p Image 2026-12-07 at 23 14 30" src="https://github.com/user-attachments/assets/d1040300-138d-4f22-a8b2-84d7cbe28db7" />

## Repository layout

```
firmware/     PlatformIO project (src/, platformio.ini)
app/          Android app (Java + web UI in assets/)
tools/        build_map.py (OpenStreetMap -> SD card map pack)
hardware/     KiCad project, schematic PDF, Gerbers
images/       Photos and screenshots for this README
```
