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
- Tasks: communication on core 0 with the IDF Wi-Fi stack (controlLink 5 > mastLink 4 > OTA 1), logic and
  computation on core 1 (logic 10 > lidar 8 > pathfinding 2). Each blocks every cycle (core 1's idle task feeds
  the watchdog). lwIP is pinned to core 0 in `sdkconfig.defaults`.
- `pami`: `Pami`, the state the tasks share. Each field is a `Shared<T>` (one writer); readers pass `MAX_AGE` to
  `get` and treat older data as absent.
- `controlLink`: SPI master to the ControlBoard. Wire format:
  [wiki](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol).
  Only the logic sends commands. Replies run one exchange behind. A ControlBoard restart sets
  `pami.controlRestarted` (its flag lasts one reply) until the logic clears it.
  Before the start signal (from the mast), poses are in the OTOS frame (origin at power-on). At it, the logic sends
  `setPose(teamPose(config.start, team))`: from then on everything is in the table frame (mm from the table center,
  x across the 2000 mm width, y along the 3000 mm length, rad CCW).
- `wifi`: station started from `app_main`, left on (OTA at boot, the vision mast during a match). Empty
  `WIFI_SSID` in menuconfig = Wi-Fi and OTA off. `sdkconfig` holds the credentials: never commit it.
- `ota`: one-shot task at boot, updates the Brain and the ControlBoard. `otaFinished()` holds the match start:
  a push holds the SPI bus. The first OTA-capable images (Brain and Control) must be flashed over USB.
  `tools/ota-serve.sh` builds both firmwares and serves them.
- `logic`: the only task that commands the ControlBoard. `app_main` picks the `Role` from `identity.cpp`, which
  maps the MAC to `PAMI_CONFIGS`; unknown MAC: no logic task, the PAMI stays still.
  At 85 s, both roles drive straight out of the stable (`isDirect`: no pathfinding), then to their `post`, or beside
  it if a robot is there. An `Attacker` stays in its moat. A `Defender` goes and holds its arm against an opposing
  PAMI that comes near its post in our half (`Goal::attacked`: the emergency stop and the path ignore that one). Not
  without the mast: it couldn't tell ours. The arm's angles and reach are TODO.
- `lidar`, `pathfinding`, `mastLink`: publish their `Pami` values; mount offsets are TODO. The lidar drops the points
  on what the mast knows: the rest is opposing PAMIs. The pathfinding grid follows the stones and robots. The emergency
  stop only trusts the lidar, and ignores the stones the mast sees: without lidar data, the PAMI doesn't move. It stops
  for anything close ahead, and after 0.5 s takes it for parked: then only what is in its lane counts.
- `mastLink`: UDP exchange with the vision mast (`protocol.hpp`), which gives the team, the start signal and what it
  sees on the table. Without it the match never starts.
- The [simulator](https://github.com/robotronik/CDFR2027-PAMIs-SIM) compiles `path.cpp`, `scan.cpp`, `Pami.cpp`,
  `mastLink/protocol.cpp` and `components/logic` (all but `logicTask.cpp`: no IDF includes in the other files) and plays
  a whole match with them: try the roles and the pathfinding there. Its `Robot::decide` follows `cycle()` there and
  its `brainRunRole` follows `readState`, its `brainPublishObjects` follows the lidar task: keep them in step.
- Debug: `DEBUG_ENABLE_*` in `main.cpp` turn tasks off. Never commit one set to `false`.
- Host tests: the files with no IDF includes (`protocol.cpp`, `match.cpp`, `identity.cpp`, `Role.cpp`,
  `Attacker.cpp`, `Defender.cpp`, `scan.cpp`, `path.cpp`, `Pami.cpp`) are built by `tests/`.

## Code conventions

Follow [docs/style.md](docs/style.md).

## Working rules

- Commits go straight to `master`, message style `(type:) summary`
  (e.g. `(feat:)`, `(refactor:)`, `(cleanup:)`). Don't commit `.claude/`.

## Always keep it as simple as possible
