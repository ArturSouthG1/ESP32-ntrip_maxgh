# ESP32 NTRIP Duo (ESP32-C6)

Dual NTRIP caster client firmware for Seeed Studio XIAO ESP32-C6. Reads RTCM3 correction data from a [Unicore UM980](https://en.unicorecomm.com/products/detail/24) GNSS receiver and pushes it simultaneously to two NTRIP casters (e.g. RTK2go and Onocoy).

Added the ability to set and read base coordinates based on the UM980 GNSS receiver.

Based on [nebkat/esp32-xbee](https://github.com/nebkat/esp32-xbee), heavily modified.

---

## Features

- **Dual NTRIP output** — two independent caster connections running in parallel
- **Web UI** — configure WiFi, NTRIP credentials, UART settings from a browser
- **OTA firmware updates** — upload new firmware over WiFi at `http://<device-ip>/ota`
- **Live log** — stream device logs in real time at `http://<device-ip>/log.html`
- **Remote diagnostics** - `/status` JSON endpoint (heap, uptime, reset reason, stream stats, CPU temperature), `/core_dump` download
- **CPU temperature alerts** - temperature shown in the web UI; Telegram message immediately when crossing 50 °C up or down, then every full hour while above 50 °C
- **Auto-reconnect** — exponential backoff on caster disconnect, WiFi reconnect with watchdog restart
- **Heap watchdog** — auto-restarts if free heap drops below 20 KB to prevent silent lockups

---

## Hardware

| Component | Details |
|-----------|---------|
| MCU | Seeed Studio XIAO ESP32-C6 (ESP32-C6, 4 MB flash) |
| GNSS receiver | Unicore UM980 |
| UART to UM980 | UART1: TX GPIO16 (D6/TX), RX GPIO17 (D7/RX), 115200 8N1 |
| Console / logs | USB Serial/JTAG via USB-C (GPIO12/13); also available live at `/log.html` |
| LED | Onboard user LED GPIO15 (single colour, active low) |
| Reset button | GPIO9 (BOOT pin, internal pull-up) — long press > 5 s wipes config |
| Antenna | Onboard ceramic by default; RF switch GPIO3 (power, low) and GPIO14 (low = ceramic, high = external U.FL) are reserved |

![Wiring diagram](docs/wiring.svg)

**Power supply note:** The ESP32 and UM980 share a 5 V rail. Add a 470 µF + 100 nF capacitor across the 5 V rail at the UM980 power pins to prevent voltage sag during WiFi TX spikes.

---

## Pre-built firmware

**Use the [latest release](https://github.com/maxgh-maxgh/ESP32-ntrip_maxgh/releases/latest)** — binaries are built automatically by CI and attached to every release:

| File | Use for |
|------|---------|
| `ESP32-C6-NTRIP-DUO-merged.bin` | **First-time flash (ESP32-C6 only)** — full 4 MB image (bootloader + partition table + firmware + web UI + otadata). Flash at address `0x0` with ESPHome web flasher or `esptool.py`. |
| `ESP32-C6-NTRIP-DUO-ota.bin` | **OTA updates** — app binary only. Upload at `http://<device-ip>/ota` after the first flash. |

> **Important:** always use the matching pair from the same release. Do not OTA-flash the full `merged.bin` — it will fail validation. Do not first-flash with the `ota.bin` alone — it is missing the bootloader and partition table. Flashing `merged.bin` also overwrites NVS, so WiFi/NTRIP settings must be configured again.

Binaries in releases are built for **ESP32-C6** (`target: esp32c6` in CI) and will not run on ESP32-C3 or a classic ESP32. The old binaries previously committed in `firmware/` were removed in the ESP32-C3/C6 ports — build from source or take the latest release artifacts. ESP32-C3 support remains in the `master` branch; this branch targets ESP32-C6 only.

---

## Build & Flash

**Requirements:** [ESP-IDF v5.4.x](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32c6/get-started/)

The target is pinned to ESP32-C6 in `sdkconfig.defaults` (`CONFIG_IDF_TARGET="esp32c6"`), with ESP32-C6-specific settings in `sdkconfig.defaults.esp32c6`. `sdkconfig` itself is generated locally and is no longer committed.

If you previously built this project for another chip, delete the old `sdkconfig` and the `build/` directory before building (the old config has different chip, CPU frequency and console settings).

### Build

```cmd
python -c "import gzip,pathlib; p=pathlib.Path('www/index.html'); pathlib.Path('www/index.html.gz').write_bytes(gzip.compress(p.read_bytes(), mtime=0))"
idf.py build
idf.py merge-bin -o ESP32-C6-NTRIP-DUO-merged.bin
```

Equivalently, `idf.py set-target esp32c6` followed by `idf.py build` also works.

Output files:

| File | Use for |
|------|---------|
| `build\esp32-xbee.bin` | OTA updates via `http://<device-ip>/ota` |
| `build\ESP32-C6-NTRIP-DUO-merged.bin` | First-time flash of ESP32-C6 via ESPHome web flasher or esptool (address `0x0`) |

### First-time flash — ESPHome Web Flasher (no tools required)

1. Open [https://web.esphome.io](https://web.esphome.io) in Chrome or Edge
2. Connect the XIAO ESP32-C6 via USB-C, click **Connect**, select the COM port
3. Click **Install**, select `build\ESP32-C6-NTRIP-DUO-merged.bin`

Flashes bootloader + partition table + firmware + web UI in one step.

### First-time flash — idf.py (requires ESP-IDF)

```cmd
idf.py flash
```

### OTA updates (after first flash — no USB required)

Go to `http://<device-ip>/ota` and upload `build\esp32-xbee.bin`.

---

## Flash layout

| Partition | Size | Description |
|-----------|------|-------------|
| nvs | 24 KB | Configuration (WiFi, NTRIP credentials) |
| factory | 1280 KB | Primary firmware |
| ota_0 | 1280 KB | OTA update target |
| www | 1 MB | Web UI files (SPIFFS) |
| coredump | 192 KB | Crash core dump storage |
| otadata | 8 KB | OTA boot partition selector |

---

## First boot

1. Device starts a WiFi hotspot (`ESP_XBee_*`)
2. Connect and open `http://192.168.4.1`
3. Enter your WiFi credentials and NTRIP caster details
4. Save — device restarts and connects

---

## Remote diagnostics

Since the device is typically deployed without serial access:

| URL | Description |
|-----|-------------|
| `http://<ip>/log.html` | Live log stream |
| `http://<ip>/status` | JSON: heap, uptime, reset reason, stream byte counts, CPU temperature, satellites per constellation (NMEA GSA/GSV) |
| `http://<ip>/core_dump` | Download crash core dump (if available) |
| `http://<ip>/ota` | OTA firmware update page |

Satellite counts shown in the web UI footer (GPS / GLO / BDS / GAL): GPS, BDS
and GAL are taken from the NMEA GSA sentences of the receiver (satellites used
in the fix, grouped by NMEA 4.11 System ID or legacy talker). The UM980 base
configuration does not emit a GSA sentence for GLONASS (System ID 2 is absent
even though GLONASS satellites are tracked), so GLO is taken from the GLONASS
GSV sentence `$GLGSV` (satellites in view). The firmware sends `gpgsv com2 1`
at startup and the base configuration form includes it as well. The parser
scans the raw UART stream for '$' instead of splitting on newlines, so binary
RTCM frames mixed into the same stream no longer corrupt or drop sentences.

Analyse a core dump:

```cmd
idf.py coredump-info -c core_dump.bin
```

---

## Telegram temperature alerts

The on-chip temperature sensor is polled every 10 minutes by the background alert
task. The CPU temperature is shown in the web UI footer (`CPU 42.3°C`, highlighted
above the threshold) and exposed in `/status` as `chip_temp_c` (alert threshold in
`chip_temp_threshold_c`; `/status` reads the sensor on demand while the page is open).

When the CPU temperature rises above 50 °C the firmware sends a message through the
Telegram Bot API immediately. While the temperature stays above 50 °C another message
is sent at the start of every full hour (1:00, 2:00, ... MSK). As soon as the
temperature drops back to or below 50 °C a "normal" message is sent and the cycle is
reset. A failed delivery (no WiFi yet, Telegram unreachable, clock not yet synced) is
retried every 15 seconds. After boot a startup message with the current temperature
is sent once, to confirm that alerts work.

The firmware starts SNTP (`pool.ntp.org`) after Wi-Fi connects because HTTPS to
`api.telegram.org` is verified against the embedded GoDaddy CA certificates
(`main/telegram_ca.pem`) and therefore requires a valid system clock. Telegram
messages are only sent after the clock has synchronised.

Settings live in `idf.py menuconfig` -> **Telegram temperature alerts**:

| Option | Default | Description |
|--------|---------|-------------|
| `CONFIG_TELEGRAM_BOT_TOKEN` | bot token | Token from @BotFather |
| `CONFIG_TELEGRAM_CHAT_ID` | `-1001820304920` | Target chat/channel (`https://t.me/A09348318chanel`); empty = auto-detect from the latest message sent to the bot |
| `CONFIG_TELEGRAM_TEMP_THRESHOLD_C` | 50 | Alert threshold, °C |
| `CONFIG_TELEGRAM_TEMP_POLL_SEC` | 600 | Sensor poll period, s (10 minutes) |
| `CONFIG_TELEGRAM_STARTUP_MESSAGE` | y | Send a startup message with the current CPU temperature |

If `CONFIG_TELEGRAM_CHAT_ID` is empty, send any message (e.g. `/start`) to the bot once:
the firmware resolves the chat ID with `getUpdates` when it first needs to send.
HTTPS is verified against the CA certificates embedded in `main/telegram_ca.pem`.
