# AGENTS.md

Firmware for the BrainBoard of a PAMI robot (Coupe de France de Robotique 2027, Robotronik).
ESP32-S3, C++, ESP-IDF v6.0. It is the SPI master to the ControlBoard
([CDFR2027-PAMIs-CODE-Control](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control)).

**Always keep it as simple as possible.** Code conventions: [docs/style.md](docs/style.md).

## Build & test

```sh
. /opt/esp-idf/export.sh                 # required first
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build   # host tests
```

`idf.py menuconfig` sets the Wi-Fi, the mast and the OTA server. Without Wi-Fi there is no mast, so no match.

## Architecture

- `main/`: `app_main` and `board.hpp`, the only place for pins. `components/<name>/`: one component per module.
- Communication tasks run on core 0 (controlLink 5 > mastLink 4 > OTA 1), computation on core 1 (logic 10 > lidar 8 >
  pathfinding 2). Each must block every cycle: core 1's idle task feeds the watchdog.
- `pami`: `Pami`, the state the tasks share. One writer per field. Readers pass `MAX_AGE` to `get`, so old data counts as
  absent, unless it stays true (team, stones, goal).
- `logic`: the only task that commands the ControlBoard. An unknown MAC (`PAMI_CONFIGS`) starts no logic: the PAMI
  stays still.
- `controlLink`: replies run one exchange behind.
- `mastLink`: the vision mast gives the team, the start signal, and the robots and stones it sees.
- `lidar`: what the mast doesn't know is an opposing PAMI. The emergency stop trusts only the lidar: without it, the PAMI
  doesn't move. It ignores the stones the mast sees: only the path avoids them.
- `ota`: updates both boards at boot. The match can't start before it ends: a push holds the SPI bus.

Frame: mm from the table center, x across the 2000 mm width, y along the 3000 mm length, rad counter-clockwise. Before the
start signal, poses are in the ControlBoard's own frame (origin at power-on).

## Change together

- SPI frames: `controlLink/protocol.cpp`, `protocol.rs` in the Control repo, and its
  [wiki page](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol).
- Mast messages: `mastLink/protocol.hpp`, `MAST_PROTOCOL_VERSION`, the mast and the simulator.
- The [simulator](https://github.com/robotronik/CDFR2027-PAMIs-SIM) plays whole matches with the files that have no IDF
  includes. It copies what it can't compile: `logicTask.cpp`, and what `lidarTask.cpp` and `pathfinding.cpp` do with the
  mast's data.
- The [wiki](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Brain/wiki) (its own git repo) describes `master`.

## Rules

- Never commit `sdkconfig` (Wi-Fi password), `.claude/`, or a `DEBUG_ENABLE_*` set to `false`.
- Files the host tests build have no IDF includes: keep it so.
- Placeholders still to measure or fill in: `grep -rn "TODO\|shortcut:" components main`.
- Commits go straight to `master`, message style `(type:) summary` (e.g. `(feat:)`, `(refactor:)`, `(cleanup:)`).
