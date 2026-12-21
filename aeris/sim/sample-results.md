# Simulation run (host ESP32 simulator, not hardware)

| Test | Result | Detection (device) | End-to-end | Recovery | Notes |
|---|---|---|---|---|---|
| Normal operation | PASS |  ms |  ms |  s | 49 frames (9.8 Hz), all NOMINAL=True, output 23.00 C +/- 0.000 |
| Primary sensor power cut (hardware) | PASS | 202 ms | 297 ms | 0.51 s | simulated power cut (GPIO23 on hardware); output gap=False; state=DEGRADED |
| Invalid reading rejected | PASS | 0 ms | 97 ms | 0.2 s | out-of-range 150 C: health=ROO state=DEGRADED output_valid=True invalid_leaked=False |
| Spike caught by slew-rate check | PASS | 0 ms | 99 ms | 0.2 s | +20 C spike: health=OSO state=DEGRADED output_valid=True invalid_leaked=False |
| Stuck-at sensor detected | PASS | 988 ms | 1004 ms | 0.2 s | frozen sensor: health=OOK state=DEGRADED output_valid=True invalid_leaked=False |
| Drift isolated by 2-of-3 voter | PASS | 182 ms | 1753 ms | 0.3 s | 1 C/s drift: health=DOO state=DEGRADED output_valid=True invalid_leaked=False |
| Recovery hysteresis (no chattering) | PASS |  ms |  ms | 0.21 s | 3 s of flicker: 1 exclusion(s), 0 rejoin(s) (want 1 and 0) |
| Corrupted frames rejected by CRC-16 | PASS |  ms |  ms |  s | 5 frames corrupted after CRC, 5 rejected by CRC check, 14 clean frames accepted |
| Communication timeout detected | PASS |  ms | 500 ms | 2.1 s | link silent for 2 s; timeout set at 500 ms |
| Firmware hang -> watchdog recovery | PASS |  ms | 2054 ms | 2.25 s | reset reason TASK_WDT; NOMINAL again=True |
