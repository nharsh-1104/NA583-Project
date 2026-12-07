function M = lag_metrics(t, sig, p)
%LAG_METRICS  Performance measures from the project report (Section 5).
%   All averages are time-weighted (trapz) because ode45 steps are nonuniform.
%
%   slip_rms      RMS of TRUE slip minus dithered reference lambda0
%   est_rms       RMS of lambda_hat - lambda* (optimal-slip estimation error)
%   est_final     |lambda_hat(end) - lambda*|
%   mu_util       time-averaged true mu / mu*   (friction utilization)
%   t_stop, s_stop  time / distance to v_stop (NaN-flagged via .reached)
%   torque_tv     torque total variation per second [N m / s]
%   sat_frac      fraction of time the torque command is clipped (0 or Tmax)
%   bound_frac    fraction of time lambda_hat sits on its bounds
%   lock_frac     fraction of time true slip > 0.5 (near wheel lock)

T  = t(end) - t(1);
tw = @(y) trapz(t, y) / T;     % time-weighted mean

M.reached    = sig.v(end) <= p.sim.v_stop + 1e-6;
M.t_stop     = t(end);
M.s_stop     = sig.s(end);
M.slip_rms   = sqrt(tw((sig.lambda_true - sig.lambda0).^2));
M.est_rms    = sqrt(tw((sig.lambda_hat - p.lambda_star).^2));
M.est_final  = abs(sig.lambda_hat(end) - p.lambda_star);
M.mu_util    = tw(sig.mu_true) / p.mu_star;
M.torque_tv  = sum(abs(diff(sig.u))) / T;
M.sat_frac   = tw(double(sig.u_cmd <= 0 | sig.u_cmd >= p.Tmax));
M.bound_frac = tw(double(sig.lambda_hat <= p.es.lam_min + 1e-6 | ...
                          sig.lambda_hat >= p.es.lam_max - 1e-6));
M.lock_frac  = tw(double(sig.lambda_true > 0.5));

% Speed at first near-lock (NaN if never). Lock tends to appear at low speed,
% where wheel dynamics (~1/v) outrun the lags and sensor errors grow.
k = find(sig.lambda_true > 0.5, 1);
if isempty(k), M.lock_v = NaN; else, M.lock_v = sig.v(k); end

% High-speed window (v >= 5 m/s): separates controller performance from the
% low-speed region where production ABS typically hands over / releases.
hs = sig.v >= 5;
if nnz(hs) > 2
    th = t(hs);  Th = th(end) - th(1);
    M.mu_util_hs  = trapz(th, sig.mu_true(hs)) / Th / p.mu_star;
    M.slip_rms_hs = sqrt(trapz(th, (sig.lambda_true(hs) - sig.lambda0(hs)).^2) / Th);
else
    M.mu_util_hs = NaN;  M.slip_rms_hs = NaN;
end
end
