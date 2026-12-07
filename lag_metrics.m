function M = lag_metrics(t, sig, p)
%LAG_METRICS  Performance measures from the project report (Section 5).
%   All averages are time-weighted (trapz) because ode45 steps are nonuniform.
%
%   reached       vehicle reached v_stop before t_end
%   t_stop, s_stop  time / distance to v_stop
%   mu_util       time-averaged mu / mu*            (friction utilization)
%   slip_rms      RMS of slip minus dithered reference lambda0
%   est_rms       RMS of lambda_hat - lambda*       (optimal-slip estimation error)
%   est_final     |lambda_hat(end) - lambda*|
%   torque_tv     torque total variation per second [N m / s]
%   sat_frac      fraction of time the torque command is clipped (0 or Tmax)
%   bound_frac    fraction of time lambda_hat sits on its bounds
%   lock_frac     fraction of time slip > 0.5 (near wheel lock)
%   lock_v        vehicle speed at first near-lock (NaN if never)
%   mu_util_hs, slip_rms_hs  same metrics restricted to v >= 5 m/s

T  = t(end) - t(1);
tw = @(y) trapz(t, y) / T;

M.reached    = sig.v(end) <= p.sim.v_stop + 1e-6;
M.t_stop     = t(end);
M.s_stop     = sig.s(end);
M.mu_util    = tw(sig.mu) / p.mu_star;
M.slip_rms   = sqrt(tw((sig.lambda - sig.lambda0).^2));
M.est_rms    = sqrt(tw((sig.lambda_hat - p.lambda_star).^2));
M.est_final  = abs(sig.lambda_hat(end) - p.lambda_star);
M.torque_tv  = sum(abs(diff(sig.u))) / T;
M.sat_frac   = tw(double(sig.u_cmd <= 0 | sig.u_cmd >= p.Tmax));
M.bound_frac = tw(double(sig.lambda_hat <= p.es.lam_min + 1e-6 | ...
                          sig.lambda_hat >= p.es.lam_max - 1e-6));
M.lock_frac  = tw(double(sig.lambda > 0.5));

k = find(sig.lambda > 0.5, 1);
if isempty(k), M.lock_v = NaN; else, M.lock_v = sig.v(k); end

hs = sig.v >= 5;
if nnz(hs) > 2
    th = t(hs);  Th = th(end) - th(1);
    M.mu_util_hs  = trapz(th, sig.mu(hs)) / Th / p.mu_star;
    M.slip_rms_hs = sqrt(trapz(th, (sig.lambda(hs) - sig.lambda0(hs)).^2) / Th);
else
    M.mu_util_hs = NaN;  M.slip_rms_hs = NaN;
end
end
