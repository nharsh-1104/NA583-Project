function [xdot,meas] = abs_plant_roadchange(x,u,p)


v = x(1);
w = x(2);
s = x(3);


if isfield(p.road,'boundaries')


    segment = 1 + sum(s >= p.road.boundaries);

    mu_peak = p.road.mu_peaks(segment);

    lambda_peak = p.road.lambda_peaks(segment);

else


    if s < p.road.s_switch

        mu_peak = p.road.mu_before;

        lambda_peak = p.road.lambda_before;

    else

        mu_peak = p.road.mu_after;

        lambda_peak = p.road.lambda_after;

    end

end


v_safe = max(v,1e-3);

lambda = (v-p.R*w)/v_safe;


mu = (2*mu_peak*lambda_peak*lambda) / ...
     (lambda_peak^2+lambda^2);


N = p.m*p.g;


vdot = -N*mu/p.m;

wdot = (-p.B*w+N*p.R*mu-u)/p.I;

sdot = v;


xdot = [vdot;
        wdot;
        sdot];


meas.lambda = lambda;

meas.mu = mu;

meas.ax = vdot;


meas.mu_peak_true = mu_peak;

meas.lambda_peak_true = lambda_peak;

end
