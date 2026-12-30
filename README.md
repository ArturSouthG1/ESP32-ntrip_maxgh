# ESP32 NTRIP Duo

Dual NTRIP caster client firmware for ESP32-C3. Reads RTCM3 correction data from a [Unicore UM980](https://en.unicorecomm.com/products/detail/24) GNSS receiver and pushes it simultaneously to two NTRIP casters (e.g. RTK2go and Onocoy).

Added the ability to set and read base coordinates based on the UM980 GNSS receiver.

Based on [nebkat/esp32-xbee](https://github.com/nebkat/esp32-xbee), heavily modified.

---

## Features

- **Dual NTRIP output** — two independent caster connections running in parallel
- **Web UI** — configure WiFi, NTRIP credentials, UART settings from a browser
- **OTA firmware updates** — upload new firmware over WiFi at `http://<device-ip>/ota`
- **Live log** — stream device logs in real time at `http://<device-ip>/log.html`
- **Remote diagnostics** — `/status` JSON endpoint (heap, uptime, reset reason, stream stats), `/core_dump` download
- **Auto-reconnect** — exponential backoff on caster disconnect, WiFi reconnect with watchdog restart
- **Heap watchdog** — auto-restarts if free heap drops below 20 KB to prevent silent lockups

---

## Hardware

| Component | Details |
|-----------|---------|
| MCU | ESP32-C3-WROOM-02 (4 MB flash) |
| GNSS receiver | Unicore UM980 |
| UART to UM980 | UART1: TX GPIO1, RX GPIO3 (default, 115200 8N1; only UART0/UART1 exist on ESP32-C3 — no UART2) |
| Console / logs | UART0: TX GPIO21, RX GPIO20 (also available live at `/log.html`) |
| LED (optional) | GPIO4 Red, GPIO5 Green, GPIO6 Blue (common anode, active low); RSSI LED GPIO7 |
| Reset button | GPIO9 (BOOT pin, internal pull-up) — long press > 5 s wipes config |

![Wiring diagram](docs/wiring.svg)

**Power supply note:** The ESP32 and UM980 share a 5 V rail. Add a 470 µF + 100 nF capacitor across the 5 V rail at the UM980 power pins to prevent voltage sag during WiFi TX spikes.

---

## Pre-built firmware

**Use the [latest release](https://github.com/maxgh-maxgh/ESP32-ntrip_maxgh/releases/latest)** — binaries are built automatically by CI and attached to every release:

| File | Use for |
|------|---------|
| `ESP32-C3-NTRIP-DUO-merged.bin` | **First-time flash (ESP32-C3 only)** — full 4 MB image (bootloader + partition table + firmware + web UI + otadata). Flash at address `0x0` with ESPHome web flasher or `esptool.py`. |
| `ESP32-C3-NTRIP-DUO-ota.bin` | **OTA updates** — app binary only. Upload at `http://<device-ip>/ota` after the first flash. |

> **Important:** always use the matching pair from the same release. Do not OTA-flash the full `merged.bin` — it will fail validation. Do not first-flash with the `ota.bin` alone — it is missing the bootloader and partition table. Flashing `merged.bin` also overwrites NVS, so WiFi/NTRIP settings must be configured again.

Binaries in releases are built for **ESP32-C3** (`target: esp32c3` in CI) and will not run on a classic ESP32 and vice versa. The old ESP32 binaries previously committed in `firmware/` were removed in the ESP32-C3 port — build from source or take the latest release artifacts.

---

## Build & Flash

**Requirements:** [ESP-IDF v5.4.x](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32c3/get-started/)

The target is pinned to ESP32-C3 in `sdkconfig.defaults` (`CONFIG_IDF_TARGET="esp32c3"`), with ESP32-C3-specific settings in `sdkconfig.defaults.esp32c3`. `sdkconfig` itself is generated locally and is no longer committed.

If you previously built this project for ESP32, delete the old `sdkconfig` and the `build/` directory before building (the old config has different chip, CPU frequency, dual-core and console settings).

### Build

```cmd
python -c "import gzip,pathlib; p=pathlib.Path('www/index.html'); pathlib.Path('www/index.html.gz').write_bytes(gzip.compress(p.read_bytes(), mtime=0))"
idf.py build
idf.py merge-bin -o ESP32-C3-NTRIP-DUO-merged.bin
```

Equivalently, `idf.py set-target esp32c3` followed by `idf.py build` also works.

Output files:

| File | Use for |
|------|---------|
| `build\esp32-xbee.bin` | OTA updates via `http://<device-ip>/ota` |
| `build\ESP32-C3-NTRIP-DUO-merged.bin` | First-time flash of ESP32-C3 via ESPHome web flasher or esptool (address `0x0`) |

### First-time flash — ESPHome Web Flasher (no tools required)

1. Open [https://web.esphome.io](https://web.esphome.io) in Chrome or Edge
2. Connect the ESP32-C3 via USB, click **Connect**, select the COM port
3. Click **Install**, select `build\ESP32-C3-NTRIP-DUO-merged.bin`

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

1. Device starts a WiFi hotspot (`ESP32_*`)
2. Connect and open `http://192.168.4.1`
3. Enter your WiFi credentials and NTRIP caster details
4. Save — device restarts and connects

---

## Remote diagnostics

Since the device is typically deployed without serial access:

| URL | Description |
|-----|-------------|
| `http://<ip>/log.html` | Live log stream |
| `http://<ip>/status` | JSON: heap, uptime, reset reason, stream byte counts |
| `http://<ip>/core_dump` | Download crash core dump (if available) |
| `http://<ip>/ota` | OTA firmware update page |

Analyse a core dump:

```cmd
idf.py coredump-info -c core_dump.bin
```
