# NA583-Project: all_modifications branch

ABS control with perturbation-based extremum seeking (PESC), with **all three
disturbances applied at once**:

1. **Actuator lag**: first-order brake torque lag, `tau_a = 80 ms`
2. **Measurement noise**: friction feedback `y = mu + n`, noise SD 0.05
3. **Sudden road change**: dry -> wet -> icy (decreasing) and the reverse (increasing),
   switching at 45 m and 100 m

The single-disturbance cases are on the `with-lag`, `Noise-in-mu` and
`sudden-road-change` branches. This branch starts from `sudden-road-change`
(whose road-change scripts are still here) and adds the combined-case files
listed below. The core model files (`abs_plant.m`, `slip_controller.m`,
`pesc.m`) have the same code as `main` (only comments removed).

## How to run

Open MATLAB in this folder and run:

```matlab
run_pesc_combined
```

It runs 4 controllers x 2 road schedules x 10 noise seeds (about 3-5 minutes),
prints a summary table, and writes to `results_combined/`:

| File | Contents |
|---|---|
| `combined_runs.csv` | one row per run (time, distance, estimate error, friction use, detections) |
| `combined_summary.csv` | mean over seeds for each road / controller |
| `combined_decreasing.png`, `combined_increasing.png` | example time histories (seed 7) |

To reproduce the phase-retuning study (only the demodulation phase changes), run:

```matlab
run_phase_sweep
```

It runs the Stacked controller with phi = 0, 5, 10, 15, 20, 28.5, 40 and 53.9 deg
on both roads and 10 seeds (about 5-10 minutes), and writes `phase_sweep_runs.csv`,
`phase_sweep_summary.csv`, `combined_phi_decreasing.png` and
`combined_phi_increasing.png` (seed 8) to `results_combined/`.

To run a single case:

```matlab
p    = combined_params();
ctrl = combined_controllers(p);                 % 1 Original, 2 Stacked, 3 Guarded, 4 Retuned
out  = simulate_combined(p, ctrl(2), p.roads.decreasing, 0);   % seed 0
m    = combined_metrics(out, p, p.roads.decreasing)
```

## Controllers compared

| Name | Phase correction | Dead zone + decaying gain | Road detector |
|---|---|---|---|
| Original | no (phi = 0) | no | none |
| Stacked | yes (phi = 53.9 deg) | yes (delta = 0.005, k: 8 -> 1.5) | per-sample, reset + hold |
| Guarded | yes | yes | stricter thresholds, only above 5 m/s |
| Retuned | yes (phi = 10 deg) | yes | same as Stacked |

All controllers share the same settings (`c = 20`, `Omega = 10 rad/s`, `k = 8`,
`a = 0.02`, `wh = 2`, `wl = 3`), so only the controller logic differs. Every
controller sees the same noise for a given seed. The Stacked detector thresholds
are the same as in the road-change case.

## Phase retuning

With the formula phase (53.9 deg) the Stacked controller brakes worse than the
original PESC on decreasing grip. Adding the modifications one at a time shows
the phase correction is the cause: the formula treats the inner loop and the
actuator as separate first-order lags and over-corrects. Retuned keeps every
other setting of Stacked and only uses phi = 10 deg, which was chosen from
`run_phase_sweep.m` (same seeds and roads, so it is tuned to these conditions):

| Road | Original | Stacked, phi = 53.9 deg | Retuned, phi = 10 deg |
|---|---|---|---|
| Decreasing (dry -> ice) | 379.0 +/- 9.2 m | 408.3 +/- 33.5 m | 318.8 +/- 5.1 m |
| Increasing (ice -> dry) | 208.9 +/- 37.2 m | 180.9 +/- 6.2 m | 181.8 +/- 15.5 m |

## Files

| File | Role | Status |
|---|---|---|
| `abs_plant.m` | quarter-car plant, Zhang & Ordonez Eq. (6.1)-(6.3) | from `main`, code unchanged |
| `slip_controller.m` | feedback-linearizing slip controller, Eq. (6.5) | from `main`, code unchanged |
| `pesc.m`, `run_pesc_constant_mu.m` | original PESC and constant-road baseline | from `main`, code unchanged |
| `combined_params.m` | **all settings in one place** (plant, gains, disturbances, roads) | new |
| `combined_controllers.m` | definitions of Original / Stacked / Guarded / Retuned | new |
| `pesc_combined.m` | `pesc.m` plus phase, dead zone, gain schedule and hold | new |
| `road_detector.m` | per-sample road-change detection, filter reset and hold | new |
| `simulate_combined.m` | one braking run (fixed-step RK4, 1 ms) | new |
| `combined_metrics.m` | time / distance to 1 m/s, estimate error, detections | new |
| `run_pesc_combined.m` | runs everything, prints and saves results | new |
| `run_phase_sweep.m` | varies only phi in the Stacked controller, saves table and figures | new |

## Modeling notes

- The plant is driven by the **lagged** torque `Tb`, where `tau_a dTb/dt = T_cmd - Tb`.
- The wheel may lock but never spin backwards (`p.sim.no_reverse = true`).
- A fixed 1 ms RK4 step is used because the road detector is a per-sample rule.
  With noise switched off (`p.dist.noise_sd = 0`), this code reproduces the team's
  Python reference (`validate.py` / `combined_extension.py`) to within 0.004 m and
  with identical detection times. With noise on, per-seed values differ from the
  Python results because MATLAB and NumPy draw different random numbers. Only the
  statistics over seeds are comparable.
- Runs that hit `p.sim.t_end` before reaching 1 m/s are reported with
  `reached = false`.
