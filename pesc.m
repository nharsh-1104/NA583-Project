function [zdot, lambda0, xi] = pesc(t, z, y, p)
% Perturbation-based extremum seeking. z = [lambda_hat; y_lp; xi].

es = p.es;
lambda_hat = z(1);
y_lp       = z(2);
xi         = z(3);

eta     = y - y_lp;
y_lp_d  = es.wh * (y - y_lp);

demod = eta * sin(es.w * t - es.phi);

if es.wl > 0
    xi_d = es.wl * (demod - xi);
else
    xi   = demod;
    xi_d = 0;
end

lambda_hat_d = es.k * xi;
if (lambda_hat <= 0.03 && lambda_hat_d < 0) || (lambda_hat >= 0.30 && lambda_hat_d > 0)
    lambda_hat_d = 0;
end

zdot = [lambda_hat_d; y_lp_d; xi_d];

lambda0 = lambda_hat + es.a * sin(es.w * t);
end
