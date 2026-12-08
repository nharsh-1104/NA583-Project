function [zdot, lambda0, xi] = pesc_robust(t, z, y, p)
%PESC_ROBUST Filtered gradient with a dead-zone and optional gain decay.
% No knowledge of p.lambda_star or p.mu_star is used by this controller.
% Omit gain_tau to use the original constant gain with legacy settings.

es = p.es;
lambda_hat = z(1);
y_lp = z(2);
xi = z(3);

eta = y - y_lp;
y_lp_d = es.wh * (y - y_lp);
demod = eta * sin(es.w * t - es.phi);
if es.wl > 0
    xi_d = es.wl * (demod - xi);
else
    xi = demod;
    xi_d = 0;
end

% Continuous dead-zone: remove small updates, not the dither itself.
xi_used = sign(xi) * max(abs(xi) - p.robust.delta, 0);
% Search quickly at brake onset, then reduce sensitivity to gradient noise.
gain = es.k;
if isfield(p.robust,'gain_tau')
    gain = p.robust.final_gain + (es.k - p.robust.final_gain) * exp(-t/p.robust.gain_tau);
end
lambda_hat_d = gain * xi_used - p.robust.sigma * (lambda_hat - p.robust.lambda_safe);

% Same outward-update guard as the original controller.
if (lambda_hat <= 0.03 && lambda_hat_d < 0) || ...
        (lambda_hat >= 0.30 && lambda_hat_d > 0)
    lambda_hat_d = 0;
end

zdot = [lambda_hat_d; y_lp_d; xi_d];
lambda0 = lambda_hat + es.a * sin(es.w * t);
end
