function [xdot, meas] = abs_plant(x, u, p)
% Quarter-car model, Zhang & Ordonez Eq. (6.1)-(6.3). x = [v; w; s], u = brake torque.

v = x(1);
w = x(2);

N      = p.m * p.g;
lambda = (v - p.R * w) / v;
mu     = p.mu_fun(lambda);

vdot = -N * mu / p.m;
wdot = (-p.B * w + N * p.R * mu - u) / p.I;
sdot = v;

xdot = [vdot; wdot; sdot];

meas.lambda = lambda;
meas.mu     = mu;
meas.ax     = vdot;
end
