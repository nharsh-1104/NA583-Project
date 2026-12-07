function res = simulate_lag_case(p)
%SIMULATE_LAG_CASE  Run one closed-loop ABS/PESC simulation and compute metrics.
%   res.t, res.sig (time series), res.X (states), res.metrics (struct)
%   Needs: abs_plant_lags.m, pesc.m, slip_controller.m, lag_metrics.m

v0 = p.sim.v0;
x0 = [v0; v0/p.R; 0; 0];                              % [v; w; s; u]
z0 = [p.sim.lambda_hat0; p.mu_fun(p.sim.lambda_hat0); 0];  % same ES init as run_pesc_phaselag.m

opts = odeset('Events', @(t,X) stop_event(t, X, p.sim.v_stop), ...
              'RelTol', p.sim.RelTol, 'MaxStep', p.sim.MaxStep);
[t, X] = ode45(@(t,X) closed_loop(t, X, p), [0 p.sim.t_end], [x0; z0], opts);

n = numel(t);
f = {'lambda','mu','u','u_cmd','lambda0','lambda_hat','xi'};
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
x = X(1:4);  z = X(5:7);
[~, meas] = abs_plant_lags(x, 0, p);
[zdot, lambda0, xi] = pesc(t, z, meas.mu, p);
u_cmd = slip_controller(x, meas, lambda0, p);
xdot  = abs_plant_lags(x, u_cmd, p);
dX = [xdot; zdot];

sig.lambda     = meas.lambda;
sig.mu         = meas.mu;
sig.u          = meas.u;
sig.u_cmd      = u_cmd;
sig.lambda0    = lambda0;
sig.lambda_hat = z(1);
sig.xi         = xi;
end

function [val, term, dir] = stop_event(~, X, v_stop)
val = X(1) - v_stop;  term = 1;  dir = -1;
end
