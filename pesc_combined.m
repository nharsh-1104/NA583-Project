function [zdot, lambda0] = pesc_combined(t, z, y, p, ctrl, hold, t_restart)
%PESC_COMBINED  PESC of pesc.m plus the optional single-case modifications.
%
%   [zdot, lambda0] = pesc_combined(t, z, y, p, ctrl, hold, t_restart)
%
%   ES states  z = [lambda_hat; y_lp; xi]   (same as pesc.m)
%   y          measured (possibly noisy) friction coefficient
%   ctrl       controller settings from combined_controllers.m
%   hold       true while adaptation is frozen after a road event
%   t_restart  time the decaying gain restarts from (after a hold)
%
%   With ctrl.phi = 0, ctrl.deadzone = 0, no gain schedule and no hold,
%   this is exactly pesc.m.

es = p.es;
lambda_hat = z(1);
y_lp       = z(2);
xi         = z(3);

% 1) High-pass filter
eta    = y - y_lp;
y_lp_d = es.wh * eta;

% 2) Demodulate with phase compensation, 3) low-pass filter (frozen during a hold)
if hold
    xi_d = 0;
else
    xi_d = es.wl * (eta * sin(es.w * t - ctrl.phi) - xi);
end

% 4) Adaptation gain: constant, or high at brake onset / after a hold and then decaying
k = es.k;
if ctrl.gain_schedule
    k = ctrl.k_final + (es.k - ctrl.k_final) * exp(-max(0, t - t_restart) / ctrl.gain_tau);
end

% 5) Dead zone on the gradient estimate, then integrate
lambda_hat_d = k * sign(xi) * max(abs(xi) - ctrl.deadzone, 0);
if hold || (lambda_hat <= p.lambda_min && lambda_hat_d < 0) ...
        || (lambda_hat >= p.lambda_max && lambda_hat_d > 0)
    lambda_hat_d = 0;
end

zdot    = [lambda_hat_d; y_lp_d; xi_d];
lambda0 = lambda_hat + es.a * sin(es.w * t);
end
