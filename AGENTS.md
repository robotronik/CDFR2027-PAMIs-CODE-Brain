# AGENTS.md

Firmware for the BrainBoard of a PAMI robot (Coupe de France de Robotique 2027, Robotronik).
ESP32-S3, C++, ESP-IDF v6.0. It is the SPI master to the ControlBoard
([CDFR2027-PAMIs-CODE-Control](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control)).

## Build & test

```sh
. /opt/esp-idf/export.sh                 # required first
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build   # host tests
./tests/build/test_ota_push              # one test binary, with GoogleTest's per-suite output
```

Host tests use GoogleTest: the installed one, else `tests/cmake/dependencies.cmake` downloads it.

## Architecture

- `main/`: `app_main` and `board.hpp`, the pin map and single source of truth for pins.
- `components/<name>/`: one IDF component per module, with `include/<name>/` and `src/`.
  Create a component only when its code exists.
- `control_link`: SPI master to the ControlBoard + frame protocol. Wire format spec:
  [wiki](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol).
  `protocol.cpp` has no IDF includes, so `tests/` builds it on the host.
  Other modules call `stop`, `setTargetPos`, `setServo` (queued) and `getLastReply` (pose, flags).
  Replies run one exchange behind. A Nop is sent every 50 ms because the ControlBoard
  stops after 500 ms without a valid frame.
- `wifi`: station started from `app_main` (after `nvs_flash_init`) and left on: OTA uses it at boot, the
  vision mast during a match. Reconnects whenever the link drops. Menuconfig `Wi-Fi` menu: `WIFI_SSID`
  (empty = Wi-Fi off), `WIFI_PASSWORD`. `sdkconfig` holds the credentials: never commit it.
- `ota`: one-shot task at boot. Validates a trial image, downloads `brain.bin` (restarts if new) and
  `control.bin` (pushed to the ControlBoard over SPI, skipped when `control.crc` matches the last push),
  then reports to the server. Menuconfig `OTA` menu: `OTA_SERVER_URL`.
- `tools/ota-serve.sh`: builds both firmwares and serves them on port 8000 (IDF and espup sourced first).
  The first OTA-capable images (Brain and Control) must be flashed over USB.

## Code conventions

Follow [docs/style.md](docs/style.md).

## Working rules

- Commits go straight to `master`, message style `(type:) summary`
  (e.g. `(feat:)`, `(refactor:)`, `(cleanup:)`). Don't commit `.claude/`.

## Always keep it as simple as possible
