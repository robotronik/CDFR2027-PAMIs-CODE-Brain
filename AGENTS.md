# AGENTS.md

Firmware for the BrainBoard of a PAMI robot (Coupe de France de Robotique 2027, Robotronik).
ESP32-S3, C++, ESP-IDF v6.0. It is the SPI master to the ControlBoard
([CDFR2027-PAMIs-CODE-Control](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control)).
Human docs: [wiki](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Brain/wiki). Keep it in step when a change
affects what it describes.

## Build & test

```sh
. /opt/esp-idf/export.sh                 # required first
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build   # host tests
./tests/build/testOtaPush                # one test binary, with GoogleTest's per-suite output
```

Host tests use GoogleTest: the installed one, else `tests/cmake/dependencies.cmake` downloads it.

## Architecture

- `main/`: `app_main` and `board.hpp`, the pin map and single source of truth for pins.
- `components/<name>/`: one IDF component per module, with `include/<name>/` and `src/`.
  Create a component only when its code exists.
- Tasks: communication on core 0 with the IDF Wi-Fi stack (ControlLink 5 > mastLink 4 > OTA 1), logic and
  computation on core 1 (logic 10 > lidar 8 > pathfinding 2). Each created with `xTaskCreatePinnedToCore` and
  blocking every cycle (core 1's idle task feeds the watchdog). lwIP is pinned to core 0 in `sdkconfig.defaults`.
- `pami`: `Pami`, the state the tasks share. Each field is a `Shared<T>` (mutex + timestamp, latest value, one
  writer); readers pass `MAX_AGE` to `get` and treat older data as absent. Standard C++ only, tested on the host.
- `controlLink`: SPI master to the ControlBoard + frame protocol. Wire format spec:
  [wiki](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol).
  `protocol.cpp` has no IDF includes, so `tests/` builds it on the host.
  Only the logic calls `stop`, `setTargetPose`, `setPose`, `setServo` (queued, false if the queue is full).
  Each reply's pose and flags go to `pami.pose` and `pami.controlFlags`.
  At the start signal the logic sends `setPose(Config::start)` once: from then on every pose and target is in the
  table frame (mm from the table center, x across the 2000 mm width, y along the 3000 mm length, rad CCW), as on the
  main robot and the mast. Before it, poses are in the OTOS frame (origin at power-on).
  Replies run one exchange behind. A Nop is sent after 10 ms without a command (the ControlBoard's OTOS period),
  which keeps the pose fresh and the ControlBoard running (it stops after 500 ms without a valid frame).
- `wifi`: station started from `app_main` (after `nvs_flash_init`) and left on: OTA uses it at boot, the
  vision mast during a match. Reconnects whenever the link drops. Menuconfig `Wi-Fi` menu: `WIFI_SSID`
  (empty = Wi-Fi off), `WIFI_PASSWORD`. `sdkconfig` holds the credentials: never commit it.
- `ota`: one-shot task at boot. Validates a trial image, downloads `brain.bin` (restarts if new) and
  `control.bin` (pushed to the ControlBoard over SPI, skipped when `control.crc` matches the last push),
  then reports to the server (MAC as `id`). `otaFinished()` holds the match start: a push holds the SPI bus.
  Menuconfig `OTA` menu: `OTA_SERVER_URL`.
- `logic`: the only task that commands the ControlBoard, 20 ms cycle: match phase, the `Role` reads a
  `RobotState` and writes a `Goal` (pose, servo angles), next trajectory point, `mustStop`, then send only a changed
  move or servo angle (a dropped one is resent). `Role` has one method per phase, `Attacker` and `Defender`
  override them; `Role::run` blocks any move before the start and any command once finished. `app_main` picks the
  role from `identity.cpp`, which maps the MAC to `CONFIGS` (id, role, start pose); unknown MAC: no logic task,
  the PAMI stays still. `match.cpp`, `identity.cpp` and `Role.cpp` have no IDF includes and are tested on the host.
- `lidar`: RPLidar C1 on UART (460800 baud). `startLidar` checks its health and model, starts a scan, then the
  task blocks on each point and, every rotation (~500 points at 10 Hz), groups consecutive on-table points into globs
  (split on a 50 mm range jump, at least 3 points) and publishes each glob's mean point to
  `pami.table.opponents.fromLidar` in table coordinates. Each point is converted with the pose when it is read; a
  rotation with a point read without a fresh pose is not published. Mount offsets and minimum distance TODO.
  `scan.cpp` (node decoding, globs) has no IDF includes and is tested on the host.
- `pathfinding`, `mastLink`: skeleton tasks writing their `Pami` values (hardware and protocols TODO).
  `pathfinding/path.cpp` (pure) answers a straight line to the goal.
- `tools/ota-serve.sh`: builds both firmwares and serves them on port 8000 (IDF and espup sourced first).
  The first OTA-capable images (Brain and Control) must be flashed over USB.

## Code conventions

Follow [docs/style.md](docs/style.md).

## Working rules

- Commits go straight to `master`, message style `(type:) summary`
  (e.g. `(feat:)`, `(refactor:)`, `(cleanup:)`). Don't commit `.claude/`.

## Always keep it as simple as possible
