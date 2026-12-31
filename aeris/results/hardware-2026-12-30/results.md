# AERIS test run 20261230-165044

| Test | Result | Detection (device) | End-to-end | Recovery | Notes |
|---|---|---|---|---|---|
| Normal operation | PASS |  ms |  ms |  s | 50 frames (10.0 Hz), all NOMINAL=True, output 25.45 C +/- 0.005 |
| Primary sensor lost (power cut) | PASS | 220 ms | 307 ms | 0.29 s | sensor A silenced in firmware (INJ A DEAD); health=NOO state=DEGRADED; output gap=False |
| Invalid reading rejected | PASS | 0 ms | 185 ms | 0.31 s | out-of-range 150 C: health=ROO state=DEGRADED output_valid=True invalid_leaked=False |
| Spike caught by slew-rate check | PASS | 0 ms | 91 ms | 0.33 s | +20 C spike: health=OSO state=DEGRADED output_valid=True invalid_leaked=False |
| Stuck-at sensor detected | PASS | 980 ms | 1106 ms | 0.31 s | frozen sensor: health=OOK state=DEGRADED output_valid=True invalid_leaked=False |
| Drift isolated by 2-of-3 voter | PASS | 180 ms | 1599 ms | 0.32 s | 1 C/s drift: health=DOO state=DEGRADED output_valid=True invalid_leaked=False |
| Recovery hysteresis (no chattering) | PASS |  ms |  ms | 0.31 s | 3 s of flicker: 1 exclusion(s), 0 rejoin(s) (want 1 and 0) |
| Corrupted frames rejected by CRC-16 | PASS |  ms |  ms |  s | 5 frames corrupted after CRC, 5 rejected by CRC check, 15 clean frames accepted |
| Communication timeout detected | PASS |  ms | 498 ms | 2.1 s | link silent for 2 s; timeout set at 500 ms |
| Firmware hang -> watchdog recovery | PASS |  ms | 4619 ms | 5.13 s | reset reason TASK_WDT; NOMINAL again=True |
