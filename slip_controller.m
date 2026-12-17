function u = slip_controller(x, meas, lambda0, p)
% Feedback-linearizing slip controller, Zhang & Ordonez Eq. (6.5).

v  = x(1);
w  = x(2);
ax = meas.ax;

u = -(p.c * p.I * v / p.R) * (meas.lambda - lambda0) ...
    - p.B * w ...
    - (p.I * w / v) * ax ...
    - p.m * p.R * ax;

u = min(max(u, 0), p.Tmax);
end
