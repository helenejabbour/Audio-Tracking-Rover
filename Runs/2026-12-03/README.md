# 3 Dec 2026: rover1 live controller runs (`rover.live`)

Folder names are UTC. Measured configuration (`config.json` → `Config/measured_config.json`: Phase E design, measured sensor, rover1 steering table), desired range 1.4 m, nominal speed 0.18 m/s, code `d034b6c`. Each folder has `commands.csv` (controller mode and commands every 50 ms), `measurement_decisions.csv` (accept/reject per packet), `raw_serial.jsonl` and `summary.json`.

Packets = horn measurement pairs received from the ESP32; accepted/rejected = measurement gate in the controller. Only the last run drove the motors (`hardware_driven`).

| Run | Duration s | Packets | Accepted | Rejected | Bad CRC/format | Modes reached | Motors |
|---|---|---|---|---|---|---|---|
| 20261203T070852_834148Z_live | 1 | 2 | 0 | 2 | 0 | ACQUIRE | no |
| 20261203T070929_229256Z_live | 15 | 28 | 0 | 28 | 2 | ACQUIRE | no |
| 20261203T073755_373868Z_live | 15 | 29 | 0 | 29 | 2 | ACQUIRE | no |
| 20261203T075725_929534Z_live | 15 | 29 | 7 | 22 | 0 | ACQUIRE, HOLD, TRACK | no |
| 20261203T080257_250812Z_live | 15 | 30 | 0 | 30 | 0 | ACQUIRE | no |
| 20261203T080447_927823Z_live | 15 | 29 | 0 | 29 | 0 | ACQUIRE | no |
| 20261203T081038_118618Z_live | 15 | 26 | 0 | 26 | 5 | ACQUIRE | no |
| 20261203T081220_217048Z_live | 3.6 | 3 | 0 | 3 | 2 | ACQUIRE | no |
| 20261203T081245_889867Z_live | 0 | 0 | 0 | 0 | 0 | – | no (aborted: no packets, no `commands.csv`) |
| 20261203T113324_437761Z_live | 15 | 31 | 13 | 18 | 0 | ACQUIRE, HOLD, TRACK | no |
| 20261203T113818_576974Z_live | 20 | 41 | 25 | 16 | 0 | ACQUIRE, HOLD, TRACK | no |
| 20261203T113940_576761Z_live | 15 | 30 | 21 | 9 | 0 | ACQUIRE, HOLD, TRACK | no |
| 20261203T114140_334473Z_live | 60 | 118 | 97 | 21 | 2 | ACQUIRE, HOLD, TRACK, STOP | **yes** |

Morning block (07:08–08:12): the gate rejected almost every packet; the controller stayed in ACQUIRE in 6 of 8 runs. Late block (11:33–11:41): 42–82 % accepted, TRACK reached in every run; the 60 s run drove the motors.
