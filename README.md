# CDFR2027-PAMIs-CODE-Brain

Firmware for the BrainBoard (ESP32-S3) of Robotronik's 2027 PAMI robots (Coupe de France de Robotique).
It is the SPI master to the ControlBoard, which runs [CDFR2027-PAMIs-CODE-Control](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control).
Wire format: [BrainBoard SPI Protocol](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol).

## Build & flash

```sh
. /opt/esp-idf/export.sh
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

## OTA

Over-the-air update of both boards at boot. The first OTA-capable images go over USB.

1. `idf.py menuconfig`: menu `Wi-Fi`, set `WIFI_SSID` (empty = Wi-Fi and OTA off) and `WIFI_PASSWORD`; menu `OTA`, set `OTA_SERVER_URL`.
2. On the laptop, with the IDF and espup environments sourced: `tools/ota-serve.sh`
   (builds Brain and Control, serves them on port 8000).
   The laptop must accept incoming TCP 8000 from the robot's network (e.g. a LAN-only firewall rule), or every download times out.
3. Reboot the robot: it downloads, updates both boards and reports to the server. Wi-Fi stays on.

## Host tests

```sh
cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build
```

## LSP

After a build: `ln -s build/compile_commands.json .`
