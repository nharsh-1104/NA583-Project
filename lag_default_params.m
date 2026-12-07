function p = lag_default_params()
%LAG_DEFAULT_PARAMS  Parameters for the actuator-lag uncertainty study.
%   Plant / ES values match run_pesc_phaselag.m so results are comparable.
%   tau_a     : TRUE actuator time constant (what the plant has)
%   tau_a_nom : ASSUMED actuator time constant (used to design phi)

%% Plant
p.m    = 400;   p.g = 9.81;   p.R = 0.3;
p.I    = 1.0;   p.B = 0.01;   p.Tmax = 5000;
p.c    = 10;                       % inner slip-loop bandwidth [rad/s]

%% Friction curve
p.lambda_star = 0.15;
p.mu_star     = 0.8;
p.mu_fun = @(lam) 2*p.mu_star*p.lambda_star*lam ./ (p.lambda_star^2 + lam.^2);

%% PESC
p.es.a  = 0.02;  p.es.w  = 15;  p.es.wh = 2;  p.es.wl = 3;  p.es.k = 5;
p.es.phi = 0;                      % demodulation phase [rad]
p.es.lam_min = 0.03;  p.es.lam_max = 0.30;   % estimate bounds (as in pesc.m)

%% Actuator lag: true vs. assumed
p.tau_a     = 0.08;                % true   [s]
p.tau_a_nom = 0.08;                % assumed [s]

%% Simulation
p.sim.v0 = 33.33;  p.sim.lambda_hat0 = 0.05;  p.sim.v_stop = 1.0;
p.sim.t_end = 10;  p.sim.RelTol = 1e-5;  p.sim.MaxStep = 1e-3;
end
