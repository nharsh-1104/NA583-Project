function [zdot, lambda0] = pesc_combined(t, z, y, p, ctrl, hold, t_restart)

es = p.es;
lambda_hat = z(1);
y_lp       = z(2);
xi         = z(3);

eta    = y - y_lp;
y_lp_d = es.wh * eta;

if hold
    xi_d = 0;
else
    xi_d = es.wl * (eta * sin(es.w * t - ctrl.phi) - xi);
end

k = es.k;
if ctrl.gain_schedule
    k = ctrl.k_final + (es.k - ctrl.k_final) * exp(-max(0, t - t_restart) / ctrl.gain_tau);
end

lambda_hat_d = k * sign(xi) * max(abs(xi) - ctrl.deadzone, 0);
if hold || (lambda_hat <= p.lambda_min && lambda_hat_d < 0) ...
        || (lambda_hat >= p.lambda_max && lambda_hat_d > 0)
    lambda_hat_d = 0;
end

zdot    = [lambda_hat_d; y_lp_d; xi_d];
lambda0 = lambda_hat + es.a * sin(es.w * t);
end
