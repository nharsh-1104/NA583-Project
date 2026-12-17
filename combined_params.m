function p = combined_params()

p.m    = 400;     % kg
p.g    = 9.81;
p.R    = 0.3;
p.I    = 1.0;     % kg m^2
p.B    = 0.01;
p.Tmax = 5000;    % N m

p.c  = 20;        % 1/s
p.es = struct('a', 0.02, ...
              'w', 10, ...
              'wh', 2, ...
              'wl', 3, ...
              'k', 8);
p.lambda_hat0 = 0.10;
p.lambda_min  = 0.03;
p.lambda_max  = 0.30;

p.dist.tau_a    = 0.08;    % actuator lag [s]
p.dist.noise_sd = 0.05;
p.dist.noise_Ts = 0.02;

% rows: [start distance (m), mu_star, lambda_star]
p.roads.decreasing = [  0  0.60  0.05
                       45  0.40  0.06
                      100  0.16  0.03 ];
p.roads.increasing = [  0  0.16  0.03
                       45  0.40  0.06
                      100  0.60  0.05 ];

p.sim.v0         = 33.33;   % m/s
p.sim.v_stop     = 1.0;
p.sim.t_end      = 40;
p.sim.dt         = 1e-3;
p.sim.no_reverse = true;
end
