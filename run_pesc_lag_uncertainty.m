%RUN_PESC_LAG_UNCERTAINTY  Case 1 extension: uncertainty in the actuator lag.
%
%   The phase compensation phi is designed for an ASSUMED actuator time
%   constant tau_a_nom = 0.08 s. The TRUE time constant is swept from
%   0.25x to 3x the assumed value to see how sensitive the compensated
%   controller is to that modelling error.
%
%   Controllers compared
%     ES phi=0   original PESC, no phase compensation
%     ES comp    phi designed from the ASSUMED lag (tau_a_nom)
%     ES aware   phi designed from the TRUE lag (best case: lag known exactly)
%
%   Outputs (results/): lag_uncertainty_metrics.csv, sweep_lag_uncertainty.png,
%                       time_histories.png
%   Needs: lag_default_params, simulate_lag_case, abs_plant_lags,
%          lag_phase_compensation, lag_metrics, pesc, slip_controller

clear; clc; close all;
outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end

base   = lag_default_params();
ratios = [0.25 0.5 0.75 1 1.25 1.5 2 2.5 3];        % true / assumed tau_a
ctrls  = {'ES phi=0', 'ES comp', 'ES aware'};

[phi_nom, phi_simple] = lag_phase_compensation(base.tau_a_nom, base.c, base.es);
fprintf('Assumed tau_a = %.3f s -> phi = %.1f deg (sum-of-atan formula: %.1f deg)\n', ...
        base.tau_a_nom, rad2deg(phi_nom), rad2deg(phi_simple));

%% ---------------- Sweep ----------------
rows = {};
for r = ratios
    for c = 1:numel(ctrls)
        p = configure(base, r, ctrls{c});
        m = simulate_lag_case(p).metrics;
        rows(end+1,:) = {r, p.tau_a, ctrls{c}, rad2deg(p.es.phi), m.reached, m.t_stop, ...
            m.s_stop, m.mu_util, m.mu_util_hs, m.slip_rms, m.slip_rms_hs, m.est_rms, ...
            m.est_final, m.torque_tv, m.sat_frac, m.bound_frac, m.lock_frac, m.lock_v}; %#ok<SAGROW>
        fprintf('  ratio %-5g %-9s phi %6.1f deg | mu_util(v>=5) %.3f  s_stop %6.1f m  est_rms %.3f  lock %.3f\n', ...
                r, ctrls{c}, rad2deg(p.es.phi), m.mu_util_hs, m.s_stop, m.est_rms, m.lock_frac);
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
title(tl, sprintf('Actuator-lag uncertainty (assumed \\tau_a = %.2f s)', base.tau_a_nom), 'FontWeight','bold');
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
        res = simulate_lag_case(configure(base, show(i), ctrls{c}));
        ax = nexttile(tl, 3*(i-1)+1); hold(ax,'on'); grid(ax,'on');
        plot(ax, res.t, res.sig.lambda_hat, 'Color', colors{c}, 'LineWidth', 2, 'DisplayName', ctrls{c});
        ax = nexttile(tl, 3*(i-1)+2); hold(ax,'on'); grid(ax,'on');
        plot(ax, res.t, res.sig.mu, 'Color', colors{c}, 'LineWidth', 1);
        ax = nexttile(tl, 3*(i-1)+3); hold(ax,'on'); grid(ax,'on');
        plot(ax, res.t, res.sig.v, 'Color', colors{c}, 'LineWidth', 2);
    end
    ax = nexttile(tl, 3*(i-1)+1);
    yline(ax, base.lambda_star, '--k', '\lambda^*', 'HandleVisibility','off');
    ylabel(ax, sprintf('True \\tau_a = %.2f s (%gx)', show(i)*base.tau_a_nom, show(i)));
    title(ax, 'Slip estimate (\lambda_{hat})', 'FontWeight','normal');
    if i == 1, legend(ax, 'Location','best', 'Box','off'); end
    ax = nexttile(tl, 3*(i-1)+2);
    yline(ax, base.mu_star, '--k', '\mu^*', 'HandleVisibility','off');
    title(ax, 'Friction \mu', 'FontWeight','normal');
    ax = nexttile(tl, 3*(i-1)+3);
    title(ax, 'Vehicle speed v [m/s]', 'FontWeight','normal');
end
xlabel(tl, 't [s]');
exportgraphics(f, fullfile(outdir, 'time_histories.png'), 'Resolution', 150);
close(f);
fprintf('\nResults written to %s\n', outdir);

%% ================= Local functions =================
function p = configure(p, ratio, name)
p.tau_a = ratio * p.tau_a_nom;
switch name
    case 'ES phi=0', p.es.phi = 0;
    case 'ES comp',  p.es.phi = lag_phase_compensation(p.tau_a_nom, p.c, p.es);
    case 'ES aware', p.es.phi = lag_phase_compensation(p.tau_a,     p.c, p.es);
end
end

function c = hex(h), c = sscanf(h(2:end), '%2x%2x%2x')'/255; end
