# NA583-Project

ABS control using perturbation-based extremum seeking (PESC), NAVARCH 583.

## Core files
| File | Purpose |
|---|---|
| `abs_plant.m` | Quarter-car plant (ideal actuator) |
| `slip_controller.m` | Feedback-linearising inner slip controller |
| `pesc.m` | PESC outer loop (HPF, demodulation with phase `phi`, LPF, integrator) |
| `run_pesc_constant_mu.m` | Baseline constant-road simulation |

## Case 1 – Phase lag (`with-lag` branch)
| File | Purpose |
|---|---|
| `run_pesc_lag_uncertainty.m` | **Main lag script** (self-contained; uses `pesc.m` and `slip_controller.m`). Part 1: nominal case, uncompensated vs. compensated (φ = 110.5°). Part 2: true actuator lag swept 0.25x to 3x the assumed value; reports friction utilization, stopping time and distance, slip RMS, estimate error, torque TV, saturation, wheel lock |
| `PHASE_COMPENSATION_EXPLAINED.md` | Plain-language explanation of why phase compensation is needed and where φ = 110.5° comes from |

Controllers compared: ES with `phi = 0`, ES with `phi` designed from the assumed lag,
and ES with `phi` designed from the true lag. Outputs go to `results/`.
