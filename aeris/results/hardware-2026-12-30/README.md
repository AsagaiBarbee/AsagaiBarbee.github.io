# AERIS hardware test run: Dec 30, 2026

All 10 automated tests passed on the real prototype.

- **Hardware:** ESP32 (FreeRTOS), 3× BMP280, 1.54" ST7789 TFT
- **Ground station:** laptop running `aeris/pi/aeris.py test` over the ESP32's USB serial link
- **Run ID:** 20261230-165044

Files:
- `results.md`: summary table (detection latency on the device, end-to-end latency at the ground station, recovery time)
- `results.json`: the same results in machine-readable form
- `telemetry.csv`: every CRC-checked frame received during the run

Notes:
- The "primary sensor lost" test silences sensor A inside the firmware (`INJ A DEAD`), which follows the same path as a real power loss: no fresh samples, timeout, exclusion, failover. The GPIO-switched power cut comes with the Raspberry Pi ground station.
- Device detection of 0 ms for range and slew faults means the bad sample was rejected on the cycle it arrived.
