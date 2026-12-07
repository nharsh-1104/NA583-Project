function [xdot, meas] = abs_plant_lags(t, x, u_cmd, p)
%ABS_PLANT_LAGS  Quarter-car braking plant with several lag sources and
%   imperfect (uncertain) measurements.
%
%   States x = [v; w; s; u; xd; mu_f; lam_f]
%       v, w, s : vehicle speed, wheel speed, distance
%       u       : actual brake torque (first-order actuator, tau_a)
%       xd      : 1st-order Pade state for transport delay Td on u_cmd
%       mu_f    : lagged friction measurement fed to PESC (tau_m)
%       lam_f   : lagged slip measurement fed to the slip controller (tau_s)
%
%   meas holds what the CONTROLLER sees (.lambda, .ax, .mu, .v, .w) and the
%   truth for metrics (.lambda_true, .mu_true, .u).
%   meas does not depend on u_cmd, so it can be evaluated with u_cmd = 0.

v = x(1);  w = x(2);  u = x(4);  xd = x(5);  mu_f = x(6);  lam_f = x(7);

%% Transport delay on the torque command (Pade(1,1))
if p.Td > 0
    xd_dot = (2/p.Td) * (u_cmd - xd);
    u_del  = min(max(2*xd - u_cmd, 0), p.Tmax);   % clip Pade undershoot
else
    xd_dot = 0;
    u_del  = u_cmd;
end

%% Actuator lag
if p.tau_a > 0
    u_act = u;
    udot  = (u_del - u) / p.tau_a;
else
    u_act = u_del;
    udot  = 0;
end

%% True dynamics
N      = p.m * p.g;
lambda = (v - p.R*w) / v;
mu     = p.mu_fun(lambda);
vdot = -N*mu/p.m;
wdot = (-p.B*w + N*p.R*mu - u_act) / p.I;
if w <= 0 && wdot < 0      % brake torque is dissipative: it can lock the
    wdot = 0;              % wheel (w = 0, lambda = 1) but never reverse it
end
sdot = v;

%% Measurements with uncertainty
v_m     = v * (1 + p.unc.v_scale);              % speed-estimate scale error
lam_raw = (v_m - p.R*w) / v_m;
if p.unc.slip_sigma > 0                          % held Gaussian noise
    k = min(floor(t/p.unc.slip_Ts) + 1, numel(p.unc.slip_noise));
    lam_raw = lam_raw + p.unc.slip_noise(k);
end
ax_m   = vdot + p.unc.ax_bias;                   % biased accelerometer
mu_raw = -ax_m / p.g;                            % friction estimated from ax

% Sensor lags
if p.tau_s > 0, lam_dot = (lam_raw - lam_f)/p.tau_s; lam_m = lam_f;
else,           lam_dot = 0;                         lam_m = lam_raw; end
if p.tau_m > 0, muf_dot = (mu_raw - mu_f)/p.tau_m;  mu_m  = mu_f;
else,           muf_dot = 0;                         mu_m  = mu_raw;  end

xdot = [vdot; wdot; sdot; udot; xd_dot; muf_dot; lam_dot];

meas.lambda      = lam_m;
meas.ax          = ax_m;
meas.mu          = mu_m;
meas.v           = v_m;
meas.w           = w;
meas.lambda_true = lambda;
meas.mu_true     = mu;
meas.u           = u_act;
end
