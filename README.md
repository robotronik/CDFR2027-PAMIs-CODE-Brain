# CDFR2027-PAMIs-CODE-Brain

Firmware for the BrainBoard (ESP32-S3) of Robotronik's 2027 PAMI robots (Coupe de France de Robotique).
It is the SPI master to the ControlBoard, which runs [CDFR2027-PAMIs-CODE-Control](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control).

Documentation: **[wiki](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Brain/wiki)** (architecture, ControlLink, OTA, logic, testing).
Wire format: [BrainBoard SPI Protocol](https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol).

## Build & flash

```sh
. /opt/esp-idf/export.sh
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

## Host tests

```sh
cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build
```
