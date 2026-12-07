function [xdot, meas] = abs_plant_lags(x, u_cmd, p)
%ABS_PLANT_LAGS  Quarter-car braking plant with first-order brake actuator.
%   States x = [v; w; s; u]   (u = actual brake torque [N m])
%   Same as abs_plant_actuator_lag.m, plus: brake torque is dissipative, so
%   it can lock the wheel (w = 0) but never drive it backwards.
%   meas does not depend on u_cmd, so it can be evaluated with u_cmd = 0.

v = x(1);  w = x(2);  u = x(4);

N      = p.m * p.g;
lambda = (v - p.R*w) / v;
mu     = p.mu_fun(lambda);

vdot = -N*mu/p.m;
wdot = (-p.B*w + N*p.R*mu - u) / p.I;
if w <= 0 && wdot < 0      % locked wheel: brake holds it, cannot reverse it
    wdot = 0;
end
sdot = v;
udot = (u_cmd - u) / p.tau_a;

xdot = [vdot; wdot; sdot; udot];

meas.lambda = lambda;
meas.mu     = mu;
meas.ax     = vdot;
meas.u      = u;
end
