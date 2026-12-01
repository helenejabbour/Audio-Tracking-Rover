# Audio Tracking Rover

Engineering reference implementation for EECE 660 / MECH 653.

The original report, data, MATLAB model and proof-of-concept scripts are retained.
The validated software path is `rover/`, with timestamped experiments in `Runs/`.
Simulation parameters are **assumptions**, not measured hardware values. Physical
tracking is not validated by a simulation pass.

```powershell
python -m unittest discover -s Tests        # 98 unit tests, no hardware needed
python -m rover.validate --seeds 12
python -m rover.sensitivity --seeds 6 --seed-start 4000
python -m rover.live --config Config/simulation.json --replay Data/raw/2026-10-22_E0_baseline/E0_static_20261022_134646.csv
python Tools/t1_approach_sim.py            # Tier 1 approach traces (open loop / pole placement / scheduled LQR)
```

```matlab
addpath('Matlab'); R = acoustic_pursuit_design();   % Phase E design + Simulink check -> Runs/<date>/<stamp>_matlab_phase_e
S = t1_approach_comparison();                      % figures + metrics into the latest *_t1_approach_sim run
```

Python 3.9+ (the code parses as 3.9; the Pi uses Raspberry Pi OS Bookworm, Python 3.11) with NumPy, SciPy,
Matplotlib and pyserial is required; see `requirements.txt`. The live controller defaults to recording commands without
driving. Hardware motion requires an explicit calibrated configuration and `--drive`.

| Folder | Purpose |
|---|---|
| `rover/` | Shared sensing, observer, controller, simulation, calibration (`calibrate`, in-room `bearing_cal`), vehicle identification (`identify`), trial evaluation (`evaluate_trial`), Phase E design (`phase_e`, `phase_e_course`) and Pi runtime |
| `Config/` | Explicit parameter provenance, measured sensor values and hardware calibration template |
| `firmware/esp32_acoustic_v2/` | Current versioned USB protocol (CRC, capture times, bounded servo commands) |
| `firmware/archive/` | Older sketches: wired and wireless v1, and the POC sketches (`poc/`, `poc_0_test_mic/`) |
| `Matlab/` | Phase E design `acoustic_pursuit_design.m` and Simulink loop `acoustic_pursuit_loop.slx` (both read `Config/phase_e.json`; `simulink.pdf` is a printout of the model and its MATLAB Function blocks), Tier 1 approach comparison `t1_approach_comparison.m`, gain cross-check `rover_reference_design.m`, measured horn parameters |
| `Hardware/` | Mechanical design files (horn and tube) |
| `Data/raw/` | Raw hardware logs, one folder per experiment (E0–E4, `small_Exp3`, `S_right45`). `2026-10-22_E0_baseline/` is the legacy static log used for replay |
| `Data/poc/`, `Data/stimuli/`, `Data/corrections.csv` | POC sweep results, beacon specs (regenerate the `.wav` files with `Tools/make_tone.py`), ground-truth corrections for raw logs (raw logs are never edited) |
| `Tools/` | Logging, plotting and beacon utilities (`esp_logger.py`, `plot_directivity.py`, `make_tone.py`, `beacon_spec.py`), Phase B session and analysis (`phase_b_session.py`, `phase_b_multitone.py`), capture check (`capture_summary.py`), measured-config builder (`make_measured_config.py`), bearing-model re-zero (`rezero_bin_model.py`), Pi readiness check (`pi_check.py`), bearing recalibration sets and range-law fit (`bcal_sets.py`, `fit_range_law.py`), Tier 1b trial config (`make_tier1b_config.py`), Tier 1 approach simulation (`t1_approach_sim.py`) |
| `Tests/` | Unit tests (`test_rover.py`) for the model, sensing protocol, observer, controller, calibration and tools |
| `POC/` | Original proof-of-concept analysis scripts |
| `Runs/YYYY-MM-DD/<UTC timestamp>_<task>/` | Hardware captures and closed-loop trials (20–29 Nov, incl. the Tier 1 and Tier 1b sessions and the 29 Nov bearing recalibration), validation, sensitivity, calibration, identification, Phase E, MATLAB design (30 Nov) and Tier 1 approach simulation (1 Dec) runs with config snapshots, metrics and source hashes; analysis runs also hold a generated `REPORT.md`. Index and per-day run logs (setup, results, exclusions): [`Runs/README.md`](Runs/README.md). The `traces.csv` of `*_t1_approach_sim` runs (>100 MB) is not committed: regenerate it with `Tools/t1_approach_sim.py` |
| `Docs/Progress_Report/` | Progress report source and figures |
| `Results/control_design/` | Controller design figures with the measured parameters (LQR/LQI/LQE/LQG, linear vs nonlinear, Simulink check), copied from the MATLAB run `Runs/2026-11-30/20261130T062859_matlab_phase_e`; structure, bandwidth, governor and demo-tier figures are in the `*_phase_e` runs (`python -m rover.phase_e`) |

Paths are case-sensitive (Pi).

The syllabus permits assistive AI use but reserves submitted work for students'
own understanding and effort. This package is a development and learning reference;
the team must understand the design, conduct the hardware experiments and write its
own submitted interpretation.
