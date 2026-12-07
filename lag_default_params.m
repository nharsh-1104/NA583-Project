function p = lag_default_params()
%LAG_DEFAULT_PARAMS  Parameters for the lag + measurement-uncertainty study.
%   Plant / ES values match run_pesc_phaselag.m on the with-lag branch so
%   results are directly comparable. All lag / uncertainty knobs default to
%   "off" except the nominal actuator lag tau_a = 0.08 s.

%% Plant
p.m    = 400;   p.g = 9.81;   p.R = 0.3;
p.I    = 1.0;   p.B = 0.01;   p.Tmax = 5000;
p.c    = 10;                       % inner slip-loop bandwidth [rad/s]

%% Friction curve (true road)
p.lambda_star = 0.15;
p.mu_star     = 0.8;
p.mu_fun = @(lam) 2*p.mu_star*p.lambda_star*lam ./ (p.lambda_star^2 + lam.^2);

%% PESC
p.es.a  = 0.02;  p.es.w  = 15;  p.es.wh = 2;  p.es.wl = 3;  p.es.k = 5;
p.es.phi = 0;                      % demodulation phase [rad]
p.es.lam_min = 0.03;  p.es.lam_max = 0.30;   % estimate bounds (as in pesc.m)

%% TRUE lags in the loop (what the plant actually has)
p.tau_a = 0.08;   % brake actuator (hydraulic) time constant          [s]
p.tau_m = 0;      % friction-feedback measurement lag (mu estimator)   [s]
p.tau_s = 0;      % slip / wheel-speed sensor filter lag (inner loop)  [s]
p.Td    = 0;      % pure transport delay on torque command (CAN/ECU)   [s]

%% NOMINAL lags (what the designer ASSUMES when computing phi)
p.nom = struct('tau_a', 0.08, 'tau_m', 0, 'tau_s', 0, 'Td', 0, 'c', p.c);

%% Measurement uncertainty (inner-loop sensors)
p.unc.v_scale    = 0;      % vehicle-speed estimate scale error (0.02 = +2 %)
p.unc.ax_bias    = 0;      % accelerometer bias / road grade      [m/s^2]
p.unc.slip_sigma = 0;      % slip-measurement noise std (held samples)
p.unc.slip_Ts    = 0.005;  % noise hold interval                  [s]
p.unc.seed       = 1;      % RNG seed for noise realization

%% Simulation
p.sim.v0 = 33.33;  p.sim.lambda_hat0 = 0.05;  p.sim.v_stop = 1.0;
p.sim.t_end = 10;  p.sim.RelTol = 1e-5;  p.sim.MaxStep = 1e-3;

%% Controller mode: 'es' (PESC) or 'fixed' (constant slip target, no ES)
p.mode = 'es';
p.fixed_lambda = p.lambda_star;   % fixed-target controller uses the true peak (best case)
end
