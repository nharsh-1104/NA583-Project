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
| `run_pesc_lag_uncertainty.m` | **Main script** for the measurement-uncertainty and extra-lag study |
| `lag_default_params.m` | All parameters, lag knobs and uncertainty knobs |
| `abs_plant_lags.m` | Plant with actuator lag, transport delay, sensor lags and uncertain measurements |
| `simulate_lag_case.m` | Runs one closed-loop simulation and returns signals and metrics |
| `lag_phase_compensation.m` | Demodulation phase `phi` computed from the *assumed* lags |
| `lag_metrics.m` | Report metrics: friction utilization, stopping time and distance, slip RMS, estimate error, torque TV, saturation |

### Sweeps in `run_pesc_lag_uncertainty.m`
* **A1** Vehicle-speed estimate scale error (±5 %)
* **A2** Accelerometer bias / road grade (±0.3 m/s²)
* **A3** Slip-sensor noise (held samples, 3 seeds)
* **A4** True actuator lag ≠ assumed lag (0.25×–3×)
* **B1** Friction-feedback measurement lag `tau_m`
* **B2** Wheel-speed / slip sensor filter lag `tau_s`
* **B3** Pure transport delay `Td` (CAN/ECU, Padé approximation)

Controllers compared: fixed slip target (no ES), ES with `phi = 0`, ES with `phi` from the nominal lags, and ES with `phi` from the true lags.
Outputs are written to `results/` (CSV metric tables and PNG figures).
