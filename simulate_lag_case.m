function res = simulate_lag_case(p)
%SIMULATE_LAG_CASE  Run one closed-loop ABS/PESC simulation and compute metrics.
%   res.t, res.sig (time series), res.X (states), res.metrics (struct)
%   Needs: abs_plant_lags.m, pesc.m, slip_controller.m, lag_metrics.m

% Pre-generate held slip-noise samples (reproducible via seed)
if p.unc.slip_sigma > 0
    rs = RandStream('mt19937ar', 'Seed', p.unc.seed);
    nS = ceil(p.sim.t_end/p.unc.slip_Ts) + 2;
    p.unc.slip_noise = p.unc.slip_sigma * randn(rs, nS, 1);
else
    p.unc.slip_noise = 0;
end

if strcmp(p.mode, 'fixed')            % fixed-slip ABS: no dither, no adaptation
    p.es.a = 0;  p.es.k = 0;  lam_hat0 = p.fixed_lambda;
else
    lam_hat0 = p.sim.lambda_hat0;
end

% Initial conditions: sensor-filter states start at their raw values
v0 = p.sim.v0;  w0 = v0/p.R;
p_raw = p;  p_raw.tau_m = 0;  p_raw.tau_s = 0;      % read raw (unfiltered) sensors
[~, m0] = abs_plant_lags(0, [v0; w0; 0; 0; 0; 0; 0], 0, p_raw);
x0 = [v0; w0; 0; 0; 0; m0.mu; m0.lambda];
z0 = [lam_hat0; p.mu_fun(lam_hat0); 0];    % same ES init as run_pesc_phaselag.m
X0 = [x0; z0];

opts = odeset('Events', @(t,X) stop_event(t, X, p.sim.v_stop), ...
              'RelTol', p.sim.RelTol, 'MaxStep', p.sim.MaxStep);
[t, X] = ode45(@(t,X) closed_loop(t, X, p), [0 p.sim.t_end], X0, opts);

% Recompute signals
n = numel(t);
f = {'lambda_true','lambda_meas','mu_true','mu_meas','u','u_cmd','lambda0','lambda_hat','xi'};
for k = 1:numel(f), sig.(f{k}) = zeros(n,1); end
for i = 1:n
    [~, s] = closed_loop(t(i), X(i,:)', p);
    for k = 1:numel(f), sig.(f{k})(i) = s.(f{k}); end
end
sig.v = X(:,1);  sig.w = X(:,2);  sig.s = X(:,3);

res.t = t;  res.X = X;  res.sig = sig;  res.p = p;
res.metrics = lag_metrics(t, sig, p);
end

%% ---------------------------------------------------------------------
function [dX, sig] = closed_loop(t, X, p)
x = X(1:7);  z = X(8:10);
[~, meas] = abs_plant_lags(t, x, 0, p);
[zdot, lambda0, xi] = pesc(t, z, meas.mu, p);
if p.es.k == 0, zdot(1) = 0; end
u_cmd = slip_controller([meas.v; meas.w], meas, lambda0, p);   % controller sees measured v
xdot  = abs_plant_lags(t, x, u_cmd, p);
dX = [xdot; zdot];

sig.lambda_true = meas.lambda_true;
sig.lambda_meas = meas.lambda;
sig.mu_true     = meas.mu_true;
sig.mu_meas     = meas.mu;
sig.u           = meas.u;
sig.u_cmd       = u_cmd;
sig.lambda0     = lambda0;
sig.lambda_hat  = z(1);
sig.xi          = xi;
end

function [val, term, dir] = stop_event(~, X, v_stop)
val = X(1) - v_stop;  term = 1;  dir = -1;
end
