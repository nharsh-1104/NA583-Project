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
| `abs_plant_actuator_lag.m`, `run_pesc_phaselag.m` | Actuator lag: uncompensated vs. phase-compensated PESC |
| `run_pesc_lag_uncertainty.m` | **Lag-uncertainty study**: true actuator lag swept 0.25x to 3x the assumed value |
| `lag_default_params.m` | Parameters (true `tau_a` and assumed `tau_a_nom`) |
| `abs_plant_lags.m` | Actuator-lag plant; brake torque can lock the wheel but not reverse it |
| `simulate_lag_case.m` | Runs one closed-loop simulation and returns signals and metrics |
| `lag_phase_compensation.m` | Demodulation phase `phi` for a given actuator lag |
| `lag_metrics.m` | Report metrics: friction utilization, stopping time and distance, slip RMS, estimate error, torque TV, saturation, wheel lock |

Controllers compared: ES with `phi = 0`, ES with `phi` designed from the assumed lag,
and ES with `phi` designed from the true lag. Outputs go to `results/`.
