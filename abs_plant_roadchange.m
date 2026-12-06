
function [xdot,meas] = abs_plant_roadchange(x,u,p)
% ABS_PLANT_ROADCHANGE
% Quarter-car braking model with multiple grip transitions.
% Original abs_plant.m remains unchanged.

%% Vehicle states

v = x(1);
w = x(2);
s = x(3);

%% Select current grip segment

if isfield(p.road,'boundaries')

    % Multiple-transition road model

    segment = 1 + sum(s >= p.road.boundaries);

    mu_peak = p.road.mu_peaks(segment);

    lambda_peak = p.road.lambda_peaks(segment);

else

    % Backward compatibility with older single-transition code

    if s < p.road.s_switch

        mu_peak = p.road.mu_before;

        lambda_peak = p.road.lambda_before;

    else

        mu_peak = p.road.mu_after;

        lambda_peak = p.road.lambda_after;

    end

end

%% Calculate wheel slip

v_safe = max(v,1e-3);

lambda = (v-p.R*w)/v_safe;

%% Calculate friction coefficient

mu = (2*mu_peak*lambda_peak*lambda) / ...
     (lambda_peak^2+lambda^2);

%% Normal load

N = p.m*p.g;

%% Quarter-car dynamics

vdot = -N*mu/p.m;

wdot = (-p.B*w+N*p.R*mu-u)/p.I;

sdot = v;

%% State derivatives

xdot = [vdot;
        wdot;
        sdot];

%% Measurements

meas.lambda = lambda;

meas.mu = mu;

meas.ax = vdot;

%% Actual grip parameters for validation and plotting only

meas.mu_peak_true = mu_peak;

meas.lambda_peak_true = lambda_peak;

end
