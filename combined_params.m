function p = combined_params()
%COMBINED_PARAMS  Default settings for the combined-disturbance case.
%
%   p = combined_params()
%
%   All three disturbances act at the same time:
%     1) brake actuator lag      (first-order, time constant tau_a)
%     2) noisy friction feedback (y = mu + n, n Gaussian)
%     3) sudden road-grip changes (distance-triggered road schedule)
%
%   Every controller uses these shared settings, so only the controller
%   logic differs between runs. Edit the values here to try other cases.

% ---- Vehicle / wheel (same values as run_pesc_constant_mu.m) ----
p.m    = 400;      % quarter-car mass             [kg]
p.g    = 9.81;     % gravity                      [m/s^2]
p.R    = 0.3;      % wheel radius                 [m]
p.I    = 1.0;      % wheel inertia                [kg m^2]
p.B    = 0.01;     % bearing friction coefficient [N m s]
p.Tmax = 5000;     % brake torque limit           [N m]

% ---- Inner slip loop and extremum seeking (shared baseline tuning) ----
p.c  = 20;                                         % slip-loop bandwidth [rad/s]
p.es = struct('a', 0.02, ...                       % dither amplitude
              'w', 10, ...                         % dither frequency    [rad/s]
              'wh', 2, ...                         % high-pass corner    [rad/s]
              'wl', 3, ...                         % low-pass corner     [rad/s]
              'k', 8);                             % adaptation gain
p.lambda_hat0 = 0.10;                              % initial optimal-slip guess
p.lambda_min  = 0.03;                              % estimate bounds
p.lambda_max  = 0.30;

% ---- Disturbances ----
p.dist.tau_a    = 0.08;    % actuator time constant         [s]
p.dist.noise_sd = 0.05;    % friction-measurement noise SD  [-]
p.dist.noise_Ts = 0.02;    % noise sample time (linearly interpolated) [s]

% Road schedules. Each row: [start distance (m), mu_star, lambda_star]
p.roads.decreasing = [  0  0.60  0.05     % dry
                       45  0.40  0.06     % wet
                      100  0.16  0.03 ];  % icy
p.roads.increasing = [  0  0.16  0.03
                       45  0.40  0.06
                      100  0.60  0.05 ];

% ---- Simulation ----
p.sim.v0         = 33.33;  % initial speed [m/s] (120 km/h)
p.sim.v_stop     = 1.0;    % stop when speed drops to this [m/s]
p.sim.t_end      = 40;     % maximum simulated time [s]
p.sim.dt         = 1e-3;   % fixed RK4 step [s] (detector runs every step)
p.sim.no_reverse = true;   % wheel may lock but never spin backwards
end
