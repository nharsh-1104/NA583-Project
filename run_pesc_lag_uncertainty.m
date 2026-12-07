%RUN_PESC_LAG_UNCERTAINTY  Case 1 extension: measurement uncertainty and
%   additional lag sources on top of the actuator phase-lag case.
%
%   Part A - measurement uncertainty (with nominal actuator lag tau_a = 0.08 s)
%     A1  vehicle-speed estimate scale error   (slip offset in the inner loop)
%     A2  accelerometer bias / road grade      (biases feedback linearisation & mu)
%     A3  slip-sensor noise (held samples, several seeds)
%     A4  uncertainty in the lag itself: true tau_a != assumed tau_a
%   Part B - additional lags (each added on top of tau_a)
%     B1  friction-feedback measurement lag tau_m   (report Test 1)
%     B2  wheel-speed / slip sensor filter lag tau_s
%     B3  pure transport delay Td (CAN bus / ECU cycle), Pade(1,1)
%
%   Controllers compared
%     Fixed      constant slip target = true lambda* (no ES, best-case tuning)
%     ES phi=0   original PESC, no phase compensation
%     ES comp    PESC with phi computed from the ASSUMED (nominal) lags
%     ES aware   PESC with phi computed from the TRUE lags (Part A4 / B only)
%
%   Outputs: results/lag_uncertainty_metrics.csv and PNG figures in results/
%   Needs: lag_default_params, simulate_lag_case, abs_plant_lags,
%          lag_phase_compensation, lag_metrics, pesc, slip_controller

clear; clc; close all;
outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end

base = lag_default_params();
[phi_nom, phi_simple] = lag_phase_compensation(base.nom, base.es);
fprintf('Nominal phi (closed-loop model) = %.1f deg | sum-of-atan formula = %.1f deg\n', ...
        rad2deg(phi_nom), rad2deg(phi_simple));

ctrl_ua = {'Fixed', 'ES phi=0', 'ES comp'};               % for uncertainty sweeps
ctrl_lag = {'ES phi=0', 'ES comp', 'ES aware'};           % for lag sweeps

%% Sweep definitions: {id, label, setter, values, controllers, nSeeds}
sweeps = {
 'A1', 'Vehicle-speed scale error [%]',   @(p,v) set_unc(p,'v_scale',v/100), [-5 -2 0 2 5],          ctrl_ua,  1
 'A2', 'Accelerometer bias [m/s^2]',      @(p,v) set_unc(p,'ax_bias',v),     [-0.3 -0.1 0 0.1 0.3],  ctrl_ua,  1
 'A3', 'Slip-noise std [-]',              @(p,v) set_unc(p,'slip_sigma',v),  [0 0.005 0.01 0.02],    ctrl_ua,  3
 'A4', 'True / assumed \tau_a',           @(p,v) setf(p,'tau_a',v*p.nom.tau_a), [0.25 0.5 1 1.5 2 3], ctrl_lag, 1
 'B1', 'Friction-meas. lag \tau_m [s]',   @(p,v) setf(p,'tau_m',v),          [0 0.01 0.02 0.05 0.1], ctrl_lag, 1
 'B2', 'Slip-sensor lag \tau_s [s]',      @(p,v) setf(p,'tau_s',v),          [0 0.005 0.01 0.02 0.05], ctrl_lag, 1
 'B3', 'Transport delay T_d [s]',         @(p,v) setf(p,'Td',v),             [0 0.005 0.01 0.02 0.04], ctrl_lag, 1
};

rows = {};
for s = 1:size(sweeps,1)
    [id, lbl, setter, vals, ctrls, nSeeds] = sweeps{s,:};
    fprintf('\n== %s: %s ==\n', id, lbl);
    for v = vals
        for c = 1:numel(ctrls)
            for seed = 1:nSeeds
                p = setter(base, v);
                p.unc.seed = seed;
                p = configure_controller(p, ctrls{c});
                r = simulate_lag_case(p);
                m = r.metrics;
                rows(end+1,:) = {id, lbl, v, ctrls{c}, seed, rad2deg(p.es.phi), ...
                    m.reached, m.t_stop, m.s_stop, m.mu_util, m.slip_rms, m.est_rms, ...
                    m.est_final, m.torque_tv, m.sat_frac, m.bound_frac, m.lock_frac, ...
                    m.lock_v, m.mu_util_hs, m.slip_rms_hs}; %#ok<SAGROW>
                fprintf('  %-6g %-9s seed %d | mu_util %.3f  s_stop %6.1f m  est_rms %.3f  slip_rms %.3f\n', ...
                        v, ctrls{c}, seed, m.mu_util, m.s_stop, m.est_rms, m.slip_rms);
            end
        end
    end
end

T = cell2table(rows, 'VariableNames', {'sweep','label','value','controller','seed','phi_deg', ...
    'reached','t_stop','s_stop','mu_util','slip_rms','est_rms','est_final', ...
    'torque_tv','sat_frac','bound_frac','lock_frac','lock_v','mu_util_hs','slip_rms_hs'});
writetable(T, fullfile(outdir, 'lag_uncertainty_metrics.csv'));

% Seed-averaged summary table
S = groupsummary(T, {'sweep','value','controller'}, {'mean','std'}, ...
    {'mu_util','s_stop','t_stop','slip_rms','est_rms','torque_tv','sat_frac','lock_frac','lock_v','mu_util_hs','slip_rms_hs'});
writetable(S, fullfile(outdir, 'lag_uncertainty_summary.csv'));
disp(S(:, {'sweep','value','controller','mean_mu_util','mean_mu_util_hs','mean_s_stop','mean_est_rms','mean_slip_rms_hs','mean_lock_frac'}));

%% ---------------- Sweep figures ----------------
colors = containers.Map({'Fixed','ES phi=0','ES comp','ES aware'}, ...
    {hex('#f2a600'), hex('#f47230'), hex('#257de0'), hex('#00b894')});
marks  = containers.Map({'Fixed','ES phi=0','ES comp','ES aware'}, {'d','s','o','^'});
mets   = {'mean_mu_util','Friction utilization (whole stop)'; 'mean_mu_util_hs','Friction utilization (v \geq 5 m/s)'; ...
          'mean_s_stop','Stopping distance [m]'; 'mean_lock_frac','Time fraction near lock (\lambda>0.5)'; ...
          'mean_est_rms','RMS slip-estimate error';     'mean_slip_rms_hs','Slip-tracking RMS (v \geq 5 m/s)'};

for s = 1:size(sweeps,1)
    [id, lbl, ~, ~, ctrls] = sweeps{s,:};
    f = figure('Color','w','Position',[80 80 1250 640], 'Visible','off');
    tl = tiledlayout(f, 2, 3, 'TileSpacing','compact');
    title(tl, sprintf('%s: %s', id, lbl), 'FontWeight','bold');
    for k = 1:size(mets,1)
        ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'off');
        ax.GridColor = [0.85 0.85 0.85]; ax.GridAlpha = 1;
        for c = 1:numel(ctrls)
            q = S(strcmp(S.sweep,id) & strcmp(S.controller,ctrls{c}), :);
            plot(ax, q.value, q.(mets{k,1}), ['-' marks(ctrls{c})], 'Color', colors(ctrls{c}), ...
                 'MarkerFaceColor', colors(ctrls{c}), 'MarkerSize', 6, 'LineWidth', 2, ...
                 'DisplayName', ctrls{c});
        end
        xlabel(ax, lbl); title(ax, mets{k,2}, 'FontWeight','normal');
        if k == 1, legend(ax, 'Location','best', 'Box','off'); end
    end
    exportgraphics(f, fullfile(outdir, sprintf('sweep_%s.png', id)), 'Resolution', 150);
    close(f);
end

%% ---------------- Representative time histories ----------------
cases = {'Nominal (\tau_a only)',              @(p) p
         'Accel bias 0.3 m/s^2',               @(p) set_unc(p,'ax_bias',0.3)
         'Speed error +5 %',                   @(p) set_unc(p,'v_scale',0.05)
         'Extra lags \tau_m=0.05, T_d=0.02 s', @(p) setf(setf(p,'tau_m',0.05),'Td',0.02)};
f = figure('Color','w','Position',[80 80 1250 800], 'Visible','off');
tl = tiledlayout(f, size(cases,1), 3, 'TileSpacing','compact');
for i = 1:size(cases,1)
    for c = {'Fixed','ES phi=0','ES comp'}
        p = configure_controller(cases{i,2}(base), c{1});
        r = simulate_lag_case(p);
        col = colors(c{1});
        ax = nexttile(tl, 3*(i-1)+1); hold(ax,'on'); grid(ax,'on');
        plot(ax, r.t, r.sig.lambda_hat, 'Color', col, 'LineWidth', 2, 'DisplayName', c{1});
        ax = nexttile(tl, 3*(i-1)+2); hold(ax,'on'); grid(ax,'on');
        plot(ax, r.t, r.sig.mu_true, 'Color', col, 'LineWidth', 1, 'DisplayName', c{1});
        ax = nexttile(tl, 3*(i-1)+3); hold(ax,'on'); grid(ax,'on');
        plot(ax, r.t, r.sig.v, 'Color', col, 'LineWidth', 2, 'DisplayName', c{1});
    end
    ax = nexttile(tl, 3*(i-1)+1); yline(ax, base.lambda_star, '--k', '\lambda^*', 'HandleVisibility','off');
    ylabel(ax, cases{i,1}); title(ax, 'Slip estimate (\lambda_{hat})', 'FontWeight','normal');
    if i == 1, legend(ax, 'Location','best', 'Box','off'); end
    ax = nexttile(tl, 3*(i-1)+2); yline(ax, base.mu_star, '--k', '\mu^*', 'HandleVisibility','off');
    title(ax, 'True friction \mu', 'FontWeight','normal');
    ax = nexttile(tl, 3*(i-1)+3); title(ax, 'Vehicle speed v [m/s]', 'FontWeight','normal');
end
xlabel(tl, 't [s]');
exportgraphics(f, fullfile(outdir, 'time_histories.png'), 'Resolution', 150);
close(f);
fprintf('\nResults written to %s\n', outdir);

%% ================= Local functions =================
function p = configure_controller(p, name)
switch name
    case 'Fixed',    p.mode = 'fixed'; p.es.phi = 0;
    case 'ES phi=0', p.mode = 'es';    p.es.phi = 0;
    case 'ES comp',  p.mode = 'es';    p.es.phi = lag_phase_compensation(p.nom, p.es);
    case 'ES aware'  % designer knows the true lags
        tru = struct('tau_a',p.tau_a,'tau_m',p.tau_m,'tau_s',p.tau_s,'Td',p.Td,'c',p.c);
        p.mode = 'es'; p.es.phi = lag_phase_compensation(tru, p.es);
end
end

function p = setf(p, f, v),    p.(f) = v;     end
function p = set_unc(p, f, v), p.unc.(f) = v; end
function c = hex(h), c = sscanf(h(2:end), '%2x%2x%2x')'/255; end
