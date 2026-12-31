# AERIS: fault-tolerant sensor node

AERIS keeps a measurement trustworthy when its own sensors, wiring or firmware fail. Three BMP280 temperature/pressure sensors are cross-checked by an ESP32 running FreeRTOS. Every fault is detected, isolated and recovered from automatically. A Python ground station logs CRC-protected telemetry, injects faults and produces the test evidence. It runs on a laptop over USB today and on a Raspberry Pi over UART (with a GPIO-switched power cut) next.

**Status:** prototype complete. On December 30, 2026 the real hardware passed all 10 automated tests ([results and telemetry](results/hardware-2026-12-30/)). The logic also passes 10 host unit-test groups and a 10/10 end-to-end run against a simulated ESP32.

**Running on a laptop:** set `kLinkOverUsb = true` in the firmware (the default), close the Arduino Serial Monitor, then run `python aeris.py test` (Windows uses COM7 by default; pass `--port` if yours differs). **On a Raspberry Pi:** set `kLinkOverUsb = false`, wire UART2 as below, and run the same command.

## Fault detection, isolation and recovery (FDIR)

| Check | What it catches | Rule |
|---|---|---|
| Timeout | Dead or disconnected sensor | no fresh sample for 200 ms |
| Range | Impossible values | outside −40 to 85 °C |
| Slew rate | Spikes, EMI glitches | faster than 5 °C/s |
| Stuck-at | Frozen sensor | identical temperature **and** pressure for 50 samples (1 s) |
| 2-of-3 voter | Slow drift that passes every other check | >1.5 °C from the median for 10 samples |
| Recovery hysteresis | Chattering between sensors | 10 consecutive clean samples before rejoining |
| CRC-16 | Corrupted telemetry or commands | CRC-16/CCITT on every UART frame |
| Link timeout | Dead communication link | Pi: no frame for 500 ms; ESP32: no ping for 1 s |
| Back-power guard | Unpowered sensor A kept half-alive through I²C pins | ESP32 internal pull-ups off on sensor A's bus; 10 ms bus timeout |
| Watchdog | Firmware hang | ESP32 task watchdog (2 s) resets the chip and reports `TASK_WDT` |

Failover latency (fault onset → exclusion) is measured on the ESP32 and end to end on the Pi.

## Layout

```
firmware/aeris_esp32/   ESP32 sketch, fault manager, CRC
pi/aeris.py             ground station (laptop or Pi): logger, fault injection, test runner
results/                hardware test runs
test/                   host unit tests for the fault manager
sim/                    host ESP32 simulator + end-to-end run (no hardware needed)
```

## Parts

- ESP32 dev board (WROOM module), Raspberry Pi 5
- 3× BMP280 breakout, 3.3 V boards without a regulator (GY-BMP280). BME280 boards also work.
- 1× 1.54" ST7789 SPI colour TFT, 240×240
- Breadboard and jumper wires (female-to-female for the Pi header)

## Wiring

| From | To | Notes |
|---|---|---|
| Sensor A VCC | Pi GPIO23 (pin 16) | Pi switches A's power for the hardware fault test |
| Sensor A GND | ESP32 GND | |
| Sensor A SDA / SCL | ESP32 GPIO32 / GPIO33 | A has wires of its own (bus 1, switched by firmware), so cutting its power can't hang the others or be back-powered by their pull-ups |
| Sensor C SDA / SCL | ESP32 GPIO25 / GPIO26 | bus 1; C jammed bus 0 when shared with B on this build |
| Sensor A SDO / CSB | GND / 3V3 | address 0x76; CSB high selects I²C mode |
| Sensor B VCC / GND | ESP32 3V3 / GND | |
| Sensor B SDA / SCL | ESP32 GPIO21 / GPIO22 | SDO → GND (0x76), CSB → 3V3 |
| Sensor C VCC / GND | ESP32 3V3 / GND | |
| Sensor C CSB / SDO | 3V3 / 3V3 | firmware also accepts SDO low (0x76) |
| TFT VCC / GND | ESP32 3V3 / GND | |
| TFT SCL / SDA | ESP32 GPIO18 / GPIO23 | SPI clock / data (labelled SCL/SDA on the board, but it is SPI) |
| TFT CS / DC / RES | ESP32 GPIO5 / GPIO4 / GPIO27 | |
| TFT BLK | 3V3 | backlight always on |
| ESP32 GPIO17 (TX2) | Pi GPIO15 RXD (pin 10) | |
| ESP32 GPIO16 (RX2) | Pi GPIO14 TXD (pin 8) | |
| ESP32 GND | Pi GND (pin 6) | **common ground is required** |
| ESP32 GPIO19 (fault line) | Pi GPIO24 (pin 18) | HIGH while sensor A is isolated; the Pi times power cut → isolation on its own clock |

The GY-BMP280 boards are 3.3 V-only, so the Pi GPIO can power sensor A directly. If you use a board with a VIN regulator instead, switch its power through a small P-channel MOSFET driven by GPIO23.

## Build and run

**ESP32:** in the Arduino IDE, install the ESP32 board package and the libraries *Adafruit BMP280*, *Adafruit ST7735 and ST7789* and *Adafruit GFX*. Open `firmware/aeris_esp32/aeris_esp32.ino`, select "ESP32 Dev Module" and upload.

**Pi 5:**
```bash
sudo raspi-config            # Interface Options -> Serial Port: login shell NO, hardware YES
sudo reboot
ls -l /dev/ttyAMA0           # the UART on GPIO14/15
cd aeris/pi
python3 aeris.py log         # live status + CSV
python3 aeris.py test        # full test suite -> results/<timestamp>/
```

**Without hardware:**
```bash
cd aeris/test && g++ -std=c++17 -I../firmware/aeris_esp32 test_fault_manager.cpp \
  ../firmware/aeris_esp32/fault_manager.cpp -o t && ./t
cd ../sim && g++ -std=c++17 -O2 -I../firmware/aeris_esp32 esp32_sim.cpp \
  ../firmware/aeris_esp32/fault_manager.cpp -o esp32_sim && python3 run_e2e.py
```

## Test suite

`python3 aeris.py test` runs each scenario and writes `results.md`, `results.json` and the full `telemetry.csv`:

1. Normal operation
2. Primary sensor power cut (real hardware fault via GPIO23)
3. Invalid reading rejected
4. Spike caught by the slew-rate check
5. Stuck-at sensor detected
6. Drift isolated by the 2-of-3 voter
7. Recovery hysteresis (no chattering)
8. Corrupted frames rejected by CRC-16
9. Communication timeout detected
10. Firmware hang → watchdog recovery

Simulation results (host ESP32 simulator, not hardware) are in `sim/sample-results.md`. Hardware results will replace them once the bench run is done.
