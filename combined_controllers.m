function ctrl = combined_controllers(p)

% Phase formula (report Eq. 8); gives 53.9 deg, which over-corrects here.
phi_c = atan(p.es.w / p.c) + atan(p.es.w * p.dist.tau_a) - atan(p.es.wh / p.es.w);

det_none    = struct('type', 'none');
det_stacked = struct('type', 'sample', 'abs_jump', 0.025, 'rel_jump', 0.15, ...
                     'slip_guard', 0.015, 'v_min', 0, 'arm_time', 0.5, 'refractory', 0.7);
det_guarded = det_stacked;
det_guarded.abs_jump   = 0.035;
det_guarded.rel_jump   = 0.18;
det_guarded.slip_guard = 0.008;
det_guarded.v_min      = 5;

base = struct('name', '', ...
              'phi', 0, ...
              'deadzone', 0, ...
              'gain_schedule', false, ...
              'k_final', 1.5, ...
              'gain_tau', 0.65, ...
              'detector', det_none, ...
              'hold_drop', 0.30, ...
              'hold_rise', 0.10, ...
              'drop_scale', 0.70);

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
ctrl(4).phi  = deg2rad(10);    % chosen with run_phase_sweep.m
end
