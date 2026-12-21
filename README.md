# A simulation-based Evaluation of Variable Speed Limits on Traffic Shockwave Propagation and Duration Using the Intelligent Driver Model

Companion simulation codebase for our Semester Project

**Authors:** Ana Bevanda, Rushil Kumar, Krithikaa Mathivanan, Cyril Vipul Makasare, Harshil Singhal, Bilge Yildirim  
**Supervisor:** Frederik M. Göbel

## Abstract & Scope

This repository provides a microscopic traffic simulation written in Python to investigate how automatic Variable Speed Limits (VSL) influence shockwave propagation, braking severity, and total vehicle delay following an abrupt motorway disturbance.

## About the project

When a vehicle brakes abruptly on a busy motorway, the resulting deceleration will propogate upstream through approaching traffic as a kinematic shockwave which often persists long after the initial vehicle has accelerated away. This simulation evaluates whether automatic Variable Speed Limits (VSL) can dampen the shockwave's spread, duration, and braking severity by lowering speed limits ahead of an emerging queue.

Our model simulates a 50-vehicles (`5 m` car length) along an `8 km` single-lane motorway using the Intelligent Driver Model (IDM), and is updated via a ballistic update scheme (`DT = 0.1 s` over `360 s`). The cars start at a steady equilibrium speed of `100 km/h` (`52.9 m` clear gap) and are split into a 10-car front group and a 40-car rear group, separated by a configurable gap (default `200 m`). At the `5 km` mark, the lead car brakes at `3.0 m/s^2` to a target speed and holds it during a `20 s` disturbance window before accelerating again.

To test whether the results hold beyond one fixed setup, the simulation supports three levels of testing:
- **Single-run comparison:** Compares a fixed `110 km/h` limit against automatic VSL for one chosen gap and braking target, using a no-braking run to measure delay.
- **Parameter sweeps:** Tests 100 combinations of group spacing (`50–500 m`) and lead-car braking speeds (`0–90 km/h`) to see when VSL works best.
- **Monte Carlo driver variation:** Runs 200 paired tests (`seed = 1..200`) where each follower's IDM parameters are randomized around the defaults (`±10%` for `T`, `a`, `b`; `±5 km/h` for `v0`) and initial equilibrium gaps are recalculated. Using **Common Random Numbers (CRN)** keeps the exact same drivers and starting positions across the reference, fixed-limit, and VSL runs so any difference comes from the speed limit rather than random variation.


Each simulation run executes three scenarios from the exact same starting setup:

- **Reference (`use_vsl=False`, `brake_target=None`):** An undisturbed baseline at `110 km/h` (no braking) used to measure how much time each car loses.
- **Fixed Limit (`use_vsl=False`):** A constant `110 km/h` limit throughout the braking disturbance.
- **Automatic VSL (`use_vsl=True`):** Virtual `250 m` detector sections check average speeds every `1.0 s` (`DETECTOR_STEPS = 10`). When a section with at least 2 cars drops below `60 km/h`, the controller waits `5 s` (to mimic real detection delay) and steps upstream speed limits down in `500 m` bands (`95 -> 85 -> 70 km/h`, changing by at most one step every `5 s`).

## Repository Structure

- `BP1_simulation.py` — Pure standard-library (`math`, `random`) simulation kernel: IDM equations, analytical equilibrium solver, virtual detector loop, VSL state machine, shockwave front tracking, $10 \times 10$ parameter grid sweeps, and paired Monte Carlo experiments using Common Random Numbers (CRN).
- `BP1_gui.py` — Interactive Matplotlib visualization and analysis: produces side-by-side playback (`FuncAnimation`), parameter sliders, space-time diagrams, speed/acceleration diagrams, per-vehicle delta plots, the theoretical fundamental diagram and a CSV data export.

### Requirements
- Python $\ge 3.8$
- `matplotlib` (required only for `BP1_gui.py`)

## Execution
```bash
python -m pip install matplotlib
python BP1_gui.py        # launches the interactive GUI and plots
python BP1_simulation.py # prints baseline comparison in terminal only