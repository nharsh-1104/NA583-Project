%RUN_PESC_LAG_UNCERTAINTY  Case 1: actuator phase lag and lag uncertainty.
%
%   Part 1 - nominal case (true lag = assumed lag = 0.08 s): uncompensated vs.
%            phase-compensated PESC, six-panel figure.
%   Part 2 - lag uncertainty: the phase compensation phi is designed for an ASSUMED actuator time
%   constant tau_a_nom = 0.08 s. The TRUE time constant is swept from
%   0.25x to 3x the assumed value to see how sensitive the compensated
%   controller is to that modelling error.
%
%   Controllers compared
%     ES phi=0   original PESC, no phase compensation
%     ES comp    phi designed from the ASSUMED lag (tau_a_nom)
%     ES aware   phi designed from the TRUE lag (best case: lag known exactly)
%
%   Outputs (results/): nominal_phase_lag.png, lag_uncertainty_metrics.csv,
%                       sweep_lag_uncertainty.png, time_histories.png
%   Needs: pesc.m, slip_controller.m

clear; clc; close all;
outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end

%% ---------------- Parameters ----------------
p.m = 400;  p.g = 9.81;  p.R = 0.3;  p.I = 1.0;  p.B = 0.01;  p.Tmax = 5000;
p.c = 10;                                   % inner slip-loop bandwidth [rad/s]
p.lambda_star = 0.15;  p.mu_star = 0.8;
p.mu_fun = @(lam) 2*p.mu_star*p.lambda_star*lam ./ (p.lambda_star^2 + lam.^2);
p.es = struct('a',0.02, 'w',15, 'wh',2, 'wl',3, 'k',5, 'phi',0, ...
              'lam_min',0.03, 'lam_max',0.30);   % bounds as in pesc.m
p.tau_a_nom = 0.08;                         % ASSUMED actuator lag [s]
p.tau_a     = 0.08;                         % TRUE actuator lag    [s] (swept)
p.sim = struct('v0',33.33, 'lambda_hat0',0.05, 'v_stop',1.0, 't_end',10, ...
               'RelTol',1e-5, 'MaxStep',1e-3);

ratios = [0.25 0.5 0.75 1 1.25 1.5 2 2.5 3];  % true / assumed tau_a
ctrls  = {'ES phi=0', 'ES comp', 'ES aware'};

phi_nom = phase_comp(p.tau_a_nom, p.c, p.es);
fprintf('Assumed tau_a = %.3f s -> phi = %.1f deg\n', p.tau_a_nom, rad2deg(phi_nom));

%% ---------------- Part 1: nominal phase-lag case (true lag = assumed) ----------------
un = simulate(configure(p, 1, 'ES phi=0'));
co = simulate(configure(p, 1, 'ES comp'));

fprintf('\nNominal case (tau_a = %.2f s):\n', p.tau_a);
fprintf('  %-28s reached  t_stop  s_stop  mu_util  est_rms\n', '');
nom_runs = {'Uncompensated (phi = 0)', un
            sprintf('Compensated (phi = %.1f deg)', rad2deg(phi_nom)), co};
for i = 1:size(nom_runs,1)
    m = nom_runs{i,2}.metrics;
    fprintf('  %-28s %5d  %6.2f  %6.1f  %7.3f  %7.3f\n', nom_runs{i,1}, m.reached, ...
            m.t_stop, m.s_stop, m.mu_util, m.est_rms);
end

f = figure('Color','w', 'Position',[100 80 1100 800], 'Visible','off');
lbl_un = 'Uncomp (\phi=0^o)';
lbl_co = sprintf('Comp (\\phi=%.0f^o)', rad2deg(phi_nom));
c_un = hex('#f47230');  c_co = hex('#257de0');

subplot(3,2,1);   % friction
plot(un.t, un.sig.mu, '--', 'Color', c_un, 'LineWidth', 1.2); hold on;
plot(co.t, co.sig.mu, 'Color', c_co, 'LineWidth', 1.2);
yline(p.mu_star, '--k', '\mu^*');
xlabel('t [s]'); ylabel('\mu'); title('Friction coefficient'); grid on;
legend(lbl_un, lbl_co, 'Location','best');

subplot(3,2,2);   % slip and estimate
plot(un.t, un.sig.lambda, ':', 'Color', c_un, 'LineWidth', 0.8); hold on;
plot(un.t, un.sig.lambda_hat, '--', 'Color', c_un, 'LineWidth', 1.2);
plot(co.t, co.sig.lambda, ':', 'Color', c_co, 'LineWidth', 0.8);
plot(co.t, co.sig.lambda_hat, 'Color', c_co, 'LineWidth', 1.2);
yline(p.lambda_star, '--k', '\lambda^*');
xlabel('t [s]'); ylabel('slip'); title('Slip and optimal-slip estimate'); grid on;
legend('\lambda (uncomp)', '\lambda_{hat} (uncomp)', '\lambda (comp)', '\lambda_{hat} (comp)', 'Location','best');

subplot(3,2,3);   % speeds
plot(un.t, un.sig.v, '--', 'Color', c_un, 'LineWidth', 1.2); hold on;
plot(un.t, p.R*un.sig.w, ':', 'Color', c_un, 'LineWidth', 1.0);
plot(co.t, co.sig.v, 'Color', c_co, 'LineWidth', 1.2);
plot(co.t, p.R*co.sig.w, ':', 'Color', c_co, 'LineWidth', 1.0);
xlabel('t [s]'); ylabel('[m/s]'); title('Vehicle and wheel speed'); grid on;
legend('v (uncomp)', 'R\omega (uncomp)', 'v (comp)', 'R\omega (comp)', 'Location','best');

subplot(3,2,4);   % torque
plot(un.t, un.sig.u, '--', 'Color', c_un, 'LineWidth', 1.2); hold on;
plot(co.t, co.sig.u, 'Color', c_co, 'LineWidth', 1.2);
xlabel('t [s]'); ylabel('T_b [N m]'); title('Brake torque'); grid on;
legend(lbl_un, lbl_co, 'Location','best');

subplot(3,2,5);   % gradient estimate
plot(un.t, un.sig.xi, '--', 'Color', c_un, 'LineWidth', 1.2); hold on;
plot(co.t, co.sig.xi, 'Color', c_co, 'LineWidth', 1.2);
yline(0, 'k:');
xlabel('t [s]'); ylabel('\xi'); title('Gradient estimate'); grid on;
legend(lbl_un, lbl_co, 'Location','best');

subplot(3,2,6);   % operating points
lam_grid = linspace(0, 1, 500);
plot(lam_grid, p.mu_fun(lam_grid), 'k', 'LineWidth', 1.2); hold on;
plot(un.sig.lambda, un.sig.mu, '.', 'Color', c_un, 'MarkerSize', 3);
plot(co.sig.lambda, co.sig.mu, '.', 'Color', c_co, 'MarkerSize', 3);
xlabel('\lambda'); ylabel('\mu'); title('Operating points on \mu(\lambda)'); grid on;
legend('\mu(\lambda)', 'Uncomp traj', 'Comp traj', 'Location','best');

sgtitle(sprintf('Phase lag, nominal case (\\tau_a = %.2f s)', p.tau_a), 'FontWeight','bold');
exportgraphics(f, fullfile(outdir, 'nominal_phase_lag.png'), 'Resolution', 150);
close(f);

%% ---------------- Part 2: lag uncertainty sweep ----------------

%% ---------------- Sweep ----------------
rows = {};
for r = ratios
    for c = 1:numel(ctrls)
        pc = configure(p, r, ctrls{c});
        m  = simulate(pc).metrics;
        rows(end+1,:) = {r, pc.tau_a, ctrls{c}, rad2deg(pc.es.phi), m.reached, m.t_stop, ...
            m.s_stop, m.mu_util, m.mu_util_hs, m.slip_rms, m.slip_rms_hs, m.est_rms, ...
            m.est_final, m.torque_tv, m.sat_frac, m.bound_frac, m.lock_frac, m.lock_v}; %#ok<SAGROW>
        fprintf('  ratio %-5g %-9s phi %6.1f deg | mu_util(v>=5) %.3f  s_stop %6.1f m  est_rms %.3f  lock %.3f\n', ...
                r, ctrls{c}, rad2deg(pc.es.phi), m.mu_util_hs, m.s_stop, m.est_rms, m.lock_frac);
    end
end
T = cell2table(rows, 'VariableNames', {'tau_ratio','tau_a_true','controller','phi_deg', ...
    'reached','t_stop','s_stop','mu_util','mu_util_hs','slip_rms','slip_rms_hs', ...
    'est_rms','est_final','torque_tv','sat_frac','bound_frac','lock_frac','lock_v'});
writetable(T, fullfile(outdir, 'lag_uncertainty_metrics.csv'));
disp(T(:, {'tau_ratio','controller','phi_deg','reached','s_stop','mu_util_hs','est_rms','lock_frac','lock_v'}));

%% ---------------- Metric-vs-ratio figure ----------------
colors = {hex('#f47230'), hex('#257de0'), hex('#00b894')};
marks  = {'s', 'o', '^'};
mets = {'phi_deg',     'Demodulation phase \phi used [deg]'
        'mu_util_hs',  'Friction utilization (v \geq 5 m/s)'
        's_stop',      'Stopping distance [m]'
        'est_rms',     'RMS slip-estimate error'
        'slip_rms_hs', 'Slip-tracking RMS (v \geq 5 m/s)'
        'lock_frac',   'Time fraction near lock (\lambda > 0.5)'};

f = figure('Color','w', 'Position',[80 80 1250 640], 'Visible','off');
tl = tiledlayout(f, 2, 3, 'TileSpacing','compact');
title(tl, sprintf('Actuator-lag uncertainty (assumed \\tau_a = %.2f s)', p.tau_a_nom), 'FontWeight','bold');
for k = 1:size(mets,1)
    ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'off');
    ax.GridColor = [0.85 0.85 0.85]; ax.GridAlpha = 1;
    for c = 1:numel(ctrls)
        q = T(strcmp(T.controller, ctrls{c}), :);
        plot(ax, q.tau_ratio, q.(mets{k,1}), ['-' marks{c}], 'Color', colors{c}, ...
             'MarkerFaceColor', colors{c}, 'MarkerSize', 6, 'LineWidth', 2, 'DisplayName', ctrls{c});
    end
    xline(ax, 1, ':k', 'HandleVisibility','off');
    xlabel(ax, 'True / assumed \tau_a');  title(ax, mets{k,2}, 'FontWeight','normal');
    if k == 2, legend(ax, 'Location','best', 'Box','off'); end
end
exportgraphics(f, fullfile(outdir, 'sweep_lag_uncertainty.png'), 'Resolution', 150);
close(f);

%% ---------------- Representative time histories ----------------
show = [0.5 1 2];
f = figure('Color','w', 'Position',[80 80 1250 700], 'Visible','off');
tl = tiledlayout(f, numel(show), 3, 'TileSpacing','compact');
for i = 1:numel(show)
    for c = 1:numel(ctrls)
        res = simulate(configure(p, show(i), ctrls{c}));
        ax = nexttile(tl, 3*(i-1)+1); hold(ax,'on'); grid(ax,'on');
        plot(ax, res.t, res.sig.lambda_hat, 'Color', colors{c}, 'LineWidth', 2, 'DisplayName', ctrls{c});
        ax = nexttile(tl, 3*(i-1)+2); hold(ax,'on'); grid(ax,'on');
        plot(ax, res.t, res.sig.mu, 'Color', colors{c}, 'LineWidth', 1);
        ax = nexttile(tl, 3*(i-1)+3); hold(ax,'on'); grid(ax,'on');
        plot(ax, res.t, res.sig.v, 'Color', colors{c}, 'LineWidth', 2);
    end
    ax = nexttile(tl, 3*(i-1)+1);
    yline(ax, p.lambda_star, '--k', '\lambda^*', 'HandleVisibility','off');
    ylabel(ax, sprintf('True \\tau_a = %.2f s (%gx)', show(i)*p.tau_a_nom, show(i)));
    title(ax, 'Slip estimate (\lambda_{hat})', 'FontWeight','normal');
    if i == 1, legend(ax, 'Location','best', 'Box','off'); end
    ax = nexttile(tl, 3*(i-1)+2);
    yline(ax, p.mu_star, '--k', '\mu^*', 'HandleVisibility','off');
    title(ax, 'Friction \mu', 'FontWeight','normal');
    ax = nexttile(tl, 3*(i-1)+3);
    title(ax, 'Vehicle speed v [m/s]', 'FontWeight','normal');
end
xlabel(tl, 't [s]');
exportgraphics(f, fullfile(outdir, 'time_histories.png'), 'Resolution', 150);
close(f);
fprintf('\nResults written to %s\n', outdir);

%% ======================= Local functions =======================
function p = configure(p, ratio, name)
% Set the true lag and the demodulation phase for one controller.
p.tau_a = ratio * p.tau_a_nom;
switch name
    case 'ES phi=0', p.es.phi = 0;
    case 'ES comp',  p.es.phi = phase_comp(p.tau_a_nom, p.c, p.es);
    case 'ES aware', p.es.phi = phase_comp(p.tau_a,     p.c, p.es);
end
end

function phi = phase_comp(tau_a, c, es)
% Phase lag from dither to HPF output at s = j*w (see PHASE_COMPENSATION_EXPLAINED.md):
%   inner loop with actuator inside it: lambda/lambda0 = c/(tau_a s^2 + s + c)
%   high-pass filter:                    s/(s + wh)
s   = 1j*es.w;
phi = mod(-angle(c/(tau_a*s^2 + s + c) * s/(s + es.wh)), 2*pi);
end

function [xdot, meas] = plant(x, u_cmd, p)
% Quarter-car with first-order brake actuator, states x = [v; w; s; u].
% Brake torque is dissipative: it can lock the wheel but never reverse it.
v = x(1);  w = x(2);  u = x(4);
N      = p.m * p.g;
lambda = (v - p.R*w) / v;
mu     = p.mu_fun(lambda);
vdot = -N*mu/p.m;
wdot = (-p.B*w + N*p.R*mu - u) / p.I;
if w <= 0 && wdot < 0, wdot = 0; end
xdot = [vdot; wdot; v; (u_cmd - u)/p.tau_a];
meas = struct('lambda', lambda, 'mu', mu, 'ax', vdot, 'u', u);
end

function [dX, sig] = closed_loop(t, X, p)
x = X(1:4);  z = X(5:7);                    % plant [v;w;s;u], ES [lambda_hat;y_lp;xi]
[~, meas] = plant(x, 0, p);
[zdot, lambda0, xi] = pesc(t, z, meas.mu, p);
u_cmd = slip_controller(x, meas, lambda0, p);
dX = [plant(x, u_cmd, p); zdot];
sig = struct('lambda', meas.lambda, 'mu', meas.mu, 'u', meas.u, 'u_cmd', u_cmd, ...
             'lambda0', lambda0, 'lambda_hat', z(1), 'xi', xi);
end

function res = simulate(p)
% Run one closed-loop simulation, recompute signals, compute metrics.
v0 = p.sim.v0;
X0 = [v0; v0/p.R; 0; 0; p.sim.lambda_hat0; p.mu_fun(p.sim.lambda_hat0); 0];
opts = odeset('Events', @(t,X) stop_event(X, p.sim.v_stop), ...
              'RelTol', p.sim.RelTol, 'MaxStep', p.sim.MaxStep);
[t, X] = ode45(@(t,X) closed_loop(t, X, p), [0 p.sim.t_end], X0, opts);

f = {'lambda','mu','u','u_cmd','lambda0','lambda_hat','xi'};
for k = 1:numel(f), sig.(f{k}) = zeros(numel(t),1); end
for i = 1:numel(t)
    [~, s] = closed_loop(t(i), X(i,:)', p);
    for k = 1:numel(f), sig.(f{k})(i) = s.(f{k}); end
end
sig.v = X(:,1);  sig.w = X(:,2);  sig.s = X(:,3);
res = struct('t', t, 'sig', sig, 'metrics', metrics(t, sig, p));
end

function [val, term, dir] = stop_event(X, v_stop)
val = X(1) - v_stop;  term = 1;  dir = -1;     % stop when v drops to v_stop
end

function M = metrics(t, sig, p)
% Report metrics (Section 5), time-weighted because ode45 steps are nonuniform.
% *_hs = restricted to v >= 5 m/s; lock = slip > 0.5; lock_v = speed at first lock.
T  = t(end) - t(1);
tw = @(y) trapz(t, y) / T;
M.reached    = sig.v(end) <= p.sim.v_stop + 1e-6;
M.t_stop     = t(end);
M.s_stop     = sig.s(end);
M.mu_util    = tw(sig.mu) / p.mu_star;
M.slip_rms   = sqrt(tw((sig.lambda - sig.lambda0).^2));
M.est_rms    = sqrt(tw((sig.lambda_hat - p.lambda_star).^2));
M.est_final  = abs(sig.lambda_hat(end) - p.lambda_star);
M.torque_tv  = sum(abs(diff(sig.u))) / T;
M.sat_frac   = tw(double(sig.u_cmd <= 0 | sig.u_cmd >= p.Tmax));
M.bound_frac = tw(double(sig.lambda_hat <= p.es.lam_min + 1e-6 | ...
                          sig.lambda_hat >= p.es.lam_max - 1e-6));
M.lock_frac  = tw(double(sig.lambda > 0.5));
k = find(sig.lambda > 0.5, 1);
if isempty(k), M.lock_v = NaN; else, M.lock_v = sig.v(k); end
hs = sig.v >= 5;  th = t(hs);  Th = th(end) - th(1);
M.mu_util_hs  = trapz(th, sig.mu(hs)) / Th / p.mu_star;
M.slip_rms_hs = sqrt(trapz(th, (sig.lambda(hs) - sig.lambda0(hs)).^2) / Th);
end

function c = hex(h), c = sscanf(h(2:end), '%2x%2x%2x')'/255; end
