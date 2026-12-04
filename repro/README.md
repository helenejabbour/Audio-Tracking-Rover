# repro/ — reproduce the Audio Tracking Rover results yourself

This folder regenerates every **simulation and software** result in the final report draft and the
final deck from the repository code. It then checks each stated number against the regenerated one.
It does not drive the rover, and it cannot re-run the hardware trials. Instead, it recomputes the
hardware statistics from the taped logs in `Runs/2026-11-29/`.

## Setup (once)

```powershell
git clone https://github.com/helenejabbour/Audio-Tracking-Rover
cd Audio-Tracking-Rover
# copy this repro/ folder into the repository root
python -m venv .venv
.venv\Scripts\activate            # Linux/macOS/Pi:  source .venv/bin/activate
pip install -r requirements.txt pandas
```

Python 3.9 or newer works. Tested on 2 Dec 2026 with Python 3.13, NumPy 2.5, SciPy 1.18 and pandas 3.0,
at repository commit `d034b6c`. pyserial is only needed for the hardware tools. MATLAB is not needed:
`t1_metrics.py` is a Python port of the metric block of `Matlab/t1_approach_comparison.m`, and it
matches the archived MATLAB CSVs to every printed digit.

## Run

```powershell
python repro/run_all.py                          # everything, about 4-6 min on 2 cores
python repro/run_all.py --only val_sim replay    # a subset; other steps reuse repro/out/runs.json
python repro/run_all.py --check-only             # re-check without re-running
```

The script exits with code 1 if any claim is a MISMATCH.

| Step | What it runs | Reproduces |
|---|---|---|
| `tests` | `python -m unittest discover -s Tests` | report §VIII-A |
| `val_sim` | `rover.validate`, `Config/simulation.json`, seeds 3000–3011 | report abstract, §VIII-B/C, Table V |
| `val_meas` | same, with `Config/measured_sensor.json` | the 20 Nov reference run (not in the report) |
| `val_motor` | same, with `Config/measured_config_motor.json` (measured sensor **and** vehicle) | following on measured parameters (in neither document) |
| `sens` | `rover.sensitivity`, seeds 4000–4005 | report §VIII-D |
| `replay` | `rover.live --replay` on the 22 Oct static log | report §IX-A |
| `phase_e` | `rover.phase_e`, `Config/measured_config_motor.json`, 16 seeds | deck slides 10–11 and 24 (O1, O5) |
| `t1` | `Tools/t1_approach_sim.py` (48 seeds) + `repro/t1_metrics.py` | deck slide 19 |
| `hw` | statistics from `tier1_log.csv` / `tier1b_log.csv` | deck slides 22 and 24, 29 Nov run notes |

Every step writes the usual timestamped folder under `Runs/<today>/`, with its config, source hashes
and per-seed metrics. `repro/out/` gets:

- `LEDGER.md` – one row per claim: source, claimed value, reproduced value, and MATCH / DIFFERS / MISMATCH
- `ledger.csv` – the same table as CSV
- `runs.json` – which run folder each step produced
- `<step>.log` – stdout and stderr of each step

The Tier 1 step writes a `traces.csv` of about 110 MB. Delete it when you are done.

## Reading the result

- **MATCH**: the regenerated value equals the claim, within the stated rounding.
- **DIFFERS (see note)**: the value changed for a documented reason, for example the scenario set has grown since 15 Nov.
- **MISMATCH**: the claim does not reproduce.
- The last table of `LEDGER.md` lists claims that **no committed script or log produces**. Ask the authors where those numbers came from.

## Which config gives which result

The report and the deck use different parameter sets, so they are not directly comparable:

| | Report (15 Nov) | Deck (28 Nov–1 Dec) |
|---|---|---|
| Config | `simulation.json` (assumed values) | `measured_config_motor.json` (measured) |
| d* | 1.20 m | 1.40 m |
| Horn σ / half-dither | 40° / 20° | 77° / 50° |
| Max speed | 0.35 m/s | 0.203 m/s |

With the **measured** sensor values (`val_meas`), none of the 468 comparison trials passes for any controller;
the supervisor holds. The report's 12/12 nominal passes hold only under the assumed values.

## Measured-parameter variants

```powershell
python repro/variant.py nominal_speed=0.10        # slower target; controller redesigned at that speed
python repro/variant.py nominal_speed=0.14 desired_range=1.2
```

This overrides keys of `Config/measured_config_motor.json`, writes the variant to `repro/out/configs/`, and runs the full following suite.

## Following study with plots (measured parameters)

```powershell
python -m rover.study --target-speed 0.10                 # 5 controller variants x 11 scenarios x 24 held-out seeds
python -m rover.study --target-speed 0.18 --seeds 12
python -m rover.study --config <Pi trial config> --set 'mission="follow"' desired_range=1.4   # the exact config the Pi runs
```

This writes `Runs/<date>/<stamp>_study/` with a pass-rate matrix, RMSE box plots, and one trace plot and one path
plot per scenario. Scenarios the follower cannot win because they need more than 95 % of its top speed are
marked infeasible. The variants are defined in `rover/study.py` (`VARIANTS`), and `rover.live --variant <name>`
runs the same settings on the rover.

## Adding or changing a claim

Edit `repro/claims.py`. Each entry has `exp` (the stated value), `tol` (`None` for an exact match) and
`get`, a function that reads the value from the loaded run outputs. Then run `python repro/run_all.py --check-only`.
