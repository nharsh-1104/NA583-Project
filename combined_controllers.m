function ctrl = combined_controllers(p)
%COMBINED_CONTROLLERS  The three controllers compared in the combined case.
%
%   ctrl = combined_controllers(p)
%
%   ctrl(1) Original : the baseline PESC (book design), no modifications.
%   ctrl(2) Stacked  : all three single-case fixes switched on together
%                      - phase-aligned demodulation       (lag fix)
%                      - dead zone + decaying gain         (noise fix)
%                      - road-change detector, reset, hold (road fix)
%   ctrl(3) Guarded  : Stacked, with a stricter road detector that only
%                      runs above 5 m/s (fewer false detections).
%   ctrl(4) Retuned  : Stacked with every setting unchanged except the
%                      demodulation phase, phi = 10 deg instead of the
%                      formula value 53.9 deg. The formula over-corrects
%                      here; 10 deg was chosen from run_phase_sweep.m.
%
%   To test another combination, copy an entry and switch fields on/off.

% Phase correction recomputed for the shared settings (about 53.9 deg)
phi_c = atan(p.es.w / p.c) + atan(p.es.w * p.dist.tau_a) - atan(p.es.wh / p.es.w);

% Road-change detector settings
%   an event needs |dy| >= max(abs_jump, rel_jump*|y_prev|) while |dlambda| <= slip_guard
det_none    = struct('type', 'none');
det_stacked = struct('type', 'sample', 'abs_jump', 0.025, 'rel_jump', 0.15, ...
                     'slip_guard', 0.015, 'v_min', 0, 'arm_time', 0.5, 'refractory', 0.7);
det_guarded = det_stacked;
det_guarded.abs_jump   = 0.035;
det_guarded.rel_jump   = 0.18;
det_guarded.slip_guard = 0.008;
det_guarded.v_min      = 5;

base = struct('name', '', ...
              'phi', 0, ...                % demodulation phase [rad]
              'deadzone', 0, ...           % gradient dead zone delta
              'gain_schedule', false, ...  % k(t) = k_final + (k - k_final) exp(-t/gain_tau)
              'k_final', 1.5, ...
              'gain_tau', 0.65, ...        % [s]
              'detector', det_none, ...
              'hold_drop', 0.30, ...       % adaptation hold after a grip drop [s]
              'hold_rise', 0.10, ...       % adaptation hold after a grip rise [s]
              'drop_scale', 0.70);         % lambda_hat <- 0.7 lambda_hat on a drop

ctrl = base;
ctrl.name = 'Original';

ctrl(2) = base;
ctrl(2).name          = 'Stacked';
ctrl(2).phi           = phi_c;
ctrl(2).deadzone      = 0.005;
ctrl(2).gain_schedule = true;
ctrl(2).detector      = det_stacked;

ctrl(3) = ctrl(2);
ctrl(3).name     = 'Guarded';
ctrl(3).detector = det_guarded;

ctrl(4) = ctrl(2);
ctrl(4).name = 'Retuned';
ctrl(4).phi  = deg2rad(10);     % empirically retuned phase (see run_phase_sweep.m)
end
