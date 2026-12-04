# Closed-loop acoustic tracking of a moving rover

MECH 653 / EECE 660, System Analysis and Design. Helene Jabbour and Nour Raffoul.

A follower rover localizes and pursues a target rover **using sound only**, with no access to the target's position or velocity.

![Target rover with speaker (left) and follower rover with horn (right)](Docs/images/test_setup.jpg)

## System overview

**Research question:** to what extent can a low-cost acoustic sensing system enable a mobile robot to follow a moving target, and how accurately can the local LTI model predict system dynamics?

Both vehicles are SunFounder PiCar-S rovers (two rear DC motors, front steering servo, Raspberry Pi).

- **Target:** a Bluetooth speaker continuously emits 16 tones from 2.5 to 6.25 kHz.
- **Follower:** a MAX4466 microphone sits in a 3D-printed directional horn, rotated by an SG90 servo.
- **ESP32:** samples the microphone, drives the horn, computes tone amplitudes and sends them to the Pi over USB.
- **Raspberry Pi:** estimates range and bearing, then commands speed, steering and horn angle.

```mermaid
flowchart LR
    S["Target rover<br>speaker, 16 tones"] -. sound .-> M["Horn + microphone<br>on servo"]
    M -- analog --> E["ESP32<br>tone amplitudes, servo PWM"]
    E -- PWM --> M
    E <-- USB serial --> P["Raspberry Pi<br>estimation and control"]
    P -- commands --> D["Motors and steering"]
```

The system runs in four stages: **acquire** the beacon, **estimate** its relative position, **steer and advance**, and **stop** at the stand-off. The horn alternates between two angles; each pair of captures gives one range and bearing measurement (about 2 Hz), while control runs at 20 Hz.

![Estimator loop](Docs/images/ekf_loop_simple.png)

- **Estimation:** delay-compensated extended Kalman filter.
- **Following:** integral LQR (LQI), which rejects constant changes in target speed.
- **Approach:** gain-scheduled LQR, whose gain follows the unstable pole as the range shrinks (at least 48° phase margin).

## Where to find things

| Looking for | Location |
|---|---|
| **MATLAB design script** | [`Matlab/acoustic_pursuit_design.m`](Matlab/acoustic_pursuit_design.m) |
| **Simulink model** | [`Matlab/acoustic_pursuit_loop.slx`](Matlab/acoustic_pursuit_loop.slx), printout in [`Matlab/simulink.pdf`](Matlab/simulink.pdf) |
| Approach controller comparison (MATLAB) | [`Matlab/t1_approach_comparison.m`](Matlab/t1_approach_comparison.m) |
| **Results figures** | [`Results/`](Results): [control design](Results/control_design), [simulation](Results/simulation), [hardware](Results/hardware) |
| **Experiment runs and logs** | [`Runs/`](Runs/README.md), one folder per day with an index |
| Python runtime and simulation | [`rover/`](rover) |
| ESP32 firmware | [`firmware/esp32_acoustic_v2/`](firmware/esp32_acoustic_v2) (earlier sketches in `firmware/archive/`) |
| Horn design | [`Hardware/horn_design/`](Hardware/horn_design) |
| Parameters and calibrations | [`Config/`](Config) |
| Sensor characterization data | [`Data/`](Data/raw/README.md) |
| Utility scripts, unit tests | [`Tools/`](Tools), [`Tests/`](Tests) |
| Proof-of-concept scripts | [`POC/`](POC) |
| Progress report | [`Docs/Progress_Report/`](Docs/Progress_Report) |

## Main hardware results

| Config. | Law / program | Start | Target | Success |
|---|---|---|---|---|
| C1 | Scheduled LQR | 1.75 m | 1.0 ± 0.2 m | 5 / 7 |
| C2 | Scheduled LQR, confirmed stop | 1.75 m | 1.0 ± 0.1 m | 4 / 5 |
| A1 | Sweep program, start distance given | 2.0–3.2 m | arrival | 4 / 5 |
| A2 | Sweep program, acoustics only | – | arrival | 4 / 25 |
| F | Sweep program, follow | – | hold behind | 0 / 5 |

- Operator-excluded start errors are not counted (three drives in C1; two further starts without a stop in C2). Counting them as failures gives 5/10 and 4/7.
- The controller stopped within 5 cm (SD) of where its own estimate placed the stand-off, while the estimate was off by 19 cm: **final accuracy is limited by acoustic sensing, not by control**.
- Following a moving target was demonstrated in simulation only.

![Final range of the output-feedback approach runs](Results/hardware/hw_final_range.png)

## Running the code

Python 3.9+ with the packages in `requirements.txt`. Run from the repository root; no hardware is needed for these.

```powershell
pip install -r requirements.txt
python -m unittest discover -s Tests
python -m rover.validate --seeds 12
python -m rover.sensitivity --seeds 6 --seed-start 4000
python -m rover.live --config Config/simulation.json --replay Data/raw/2026-10-22_E0_baseline/E0_static_20261022_134646.csv
python Tools/t1_approach_sim.py
```

MATLAB (Control System Toolbox and Simulink):

```matlab
addpath('Matlab'); R = acoustic_pursuit_design();   % design + Simulink check
S = t1_approach_comparison();                       % run after Tools/t1_approach_sim.py
```

On the follower's Raspberry Pi (sweep program):

```bash
python3 -m rover.demo horn            # check the horn points straight
python3 -m rover.demo scan --n 4      # check detection and clipping
python3 -m rover.demo run             # approach; add --continuous or --cruise
```

`rover.live` records commands without driving unless given a calibrated configuration and `--drive`.

Large files are not committed: beacon `.wav` files (`Tools/make_tone.py`) and approach-simulation `traces.csv` (`Tools/t1_approach_sim.py`).
