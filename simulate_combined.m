function out = simulate_combined(p, ctrl, road, seed)
%SIMULATE_COMBINED  One braking run with actuator lag + noise + road changes.
%
%   out = simulate_combined(p, ctrl, road, seed)
%
%   p     settings from combined_params.m
%   ctrl  one controller from combined_controllers.m
%   road  road schedule, e.g. p.roads.decreasing
%   seed  noise seed (the same seed gives every controller the same noise)
%
%   States  X = [v; w; s; Tb; lambda_hat; y_lp; xi]
%       v, w, s      vehicle speed, wheel speed, distance   (abs_plant.m)
%       Tb           applied brake torque (lagged)
%       lambda_hat, y_lp, xi   extremum-seeking states       (pesc_combined.m)
%
%   Fixed-step RK4 is used because the road detector is a per-sample rule.
%
%   out.log columns: t, v, s, lambda_hat, lambda, mu, mu_star, lambda_star, y, hold
%   out.events     : detection times [s]

dt = p.sim.dt;
N  = round(p.sim.t_end / dt);

% Noise sequence, sampled every noise_Ts and linearly interpolated
rng(seed, 'twister');
noise = p.dist.noise_sd * randn(ceil(p.sim.t_end / p.dist.noise_Ts) + 2, 1);

% Initial state: free rolling (zero slip), lagged torque starts at zero
[mu_s, lam_s] = road_at(0, road);
X = [p.sim.v0; p.sim.v0 / p.R; 0; 0; ...
     p.lambda_hat0; mu_curve(p.lambda_hat0, mu_s, lam_s); 0];

st = struct('y_prev', NaN, 'lambda_prev', NaN, 'hold_until', -Inf, ...
            'rearm', 0, 't_restart', 0);
log    = nan(N + 1, 10);
events = [];

for i = 0:N
    t = i * dt;

    % Measurements this sample
    [lambda, mu, mu_s, lam_s] = observe(X, p, road);
    y = mu + noise_at(t, noise, p.dist.noise_Ts);

    % Discrete road-change detector (may reset ES states)
    [X, st, detected] = road_detector(t, X, y, lambda, st, ctrl);
    if detected
        events(end + 1) = t; %#ok<AGROW>
    end
    hold = t < st.hold_until;

    log(i + 1, :) = [t, X(1), X(3), X(5), lambda, mu, mu_s, lam_s, y, hold];
    if X(1) <= p.sim.v_stop || ~isfinite(X(1)) || i == N
        break
    end

    % RK4 step
    f  = @(tt, XX) closed_loop(tt, XX, p, ctrl, road, noise, hold, st.t_restart);
    k1 = f(t,          X);
    k2 = f(t + dt / 2, X + dt / 2 * k1);
    k3 = f(t + dt / 2, X + dt / 2 * k2);
    k4 = f(t + dt,     X + dt * k3);
    X  = X + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);

    X(5) = min(max(X(5), p.lambda_min), p.lambda_max);   % estimate projection
    if p.sim.no_reverse
        X(2) = max(X(2), 0);
    end
end

out.log    = log(1:i + 1, :);
out.events = events;
out.name   = ctrl.name;
end

% ======================================================================
function dX = closed_loop(t, X, p, ctrl, road, noise, hold, t_restart)
x  = X(1:3);
Tb = X(4);
z  = X(5:7);

% Road under the tyre at this distance
[mu_s, lam_s] = road_at(x(3), road);
p.mu_fun = @(l) mu_curve(l, mu_s, lam_s);

% Measurements: slip and acceleration exact, friction noisy
[~, meas] = abs_plant(x, 0, p);
y = meas.mu + noise_at(t, noise, p.dist.noise_Ts);

% Outer loop (ES) and inner loop (feedback linearization)
[zdot, lambda0] = pesc_combined(t, z, y, p, ctrl, hold, t_restart);
T_cmd = slip_controller(x, meas, lambda0, p);

% Plant driven by the LAGGED torque Tb, actuator: tau_a dTb/dt = T_cmd - Tb
xdot = abs_plant(x, Tb, p);
if p.sim.no_reverse && x(2) <= 0 && xdot(2) < 0
    xdot(2) = 0;
end
Tb_d = (T_cmd - Tb) / p.dist.tau_a;

dX = [xdot; Tb_d; zdot];
end

function [lambda, mu, mu_s, lam_s] = observe(X, p, road)
[mu_s, lam_s] = road_at(X(3), road);
lambda = (X(1) - p.R * X(2)) / X(1);
mu     = mu_curve(lambda, mu_s, lam_s);
end

function [mu_s, lam_s] = road_at(s, road)
k     = sum(s >= road(:, 1));
mu_s  = road(k, 2);
lam_s = road(k, 3);
end

function mu = mu_curve(lambda, mu_s, lam_s)
mu = 2 * mu_s * lam_s * lambda ./ (lam_s^2 + lambda.^2);   % Zhang & Ordonez Eq. (6.7)
end

function n = noise_at(t, noise, Ts)
j = floor(t / Ts);
f = t / Ts - j;
n = (1 - f) * noise(j + 1) + f * noise(j + 2);
end
