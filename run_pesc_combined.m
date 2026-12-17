%RUN_PESC_COMBINED  Combined case: actuator lag + noisy friction + road changes.
%
%   Runs the four controllers of combined_controllers.m on both road
%   schedules for several noise seeds, prints a summary table, and saves
%   per-run results, the summary and example time histories to
%   results_combined/.
%
%   Needs (same folder): abs_plant.m, slip_controller.m, combined_params.m,
%   combined_controllers.m, pesc_combined.m, road_detector.m,
%   simulate_combined.m, combined_metrics.m
%
%   Runtime: roughly 1-3 s per run (80 runs with the defaults below).

clear; clc; close all;

p        = combined_params();
ctrl     = combined_controllers(p);
profiles = {'decreasing', 'increasing'};
seeds    = 0:9;        % noise seeds; every controller sees the same noise per seed
plot_seed = 7;         % seed shown in the time-history figures

outdir = fullfile(fileparts(mfilename('fullpath')), 'results_combined');
if ~exist(outdir, 'dir'), mkdir(outdir); end

fprintf('Combined case: lag %.0f ms, noise SD %.3f, phase correction %.1f deg (formula), %.1f deg (retuned)\n\n', ...
        1000 * p.dist.tau_a, p.dist.noise_sd, rad2deg(ctrl(2).phi), rad2deg(ctrl(4).phi));

%% ---------------- Run all cases ----------------
rows = {};
example = struct();
for ip = 1:numel(profiles)
    road = p.roads.(profiles{ip});
    for seed = seeds
        for ic = 1:numel(ctrl)
            out = simulate_combined(p, ctrl(ic), road, seed);
            m   = combined_metrics(out, p, road);
            rows(end + 1, :) = {profiles{ip}, ctrl(ic).name, seed, m.reached, m.time, ...
                m.dist, m.est_rmse_pp, m.util_pct, m.slip30_pct, m.max_slip, ...
                m.boundaries, m.matched, m.false_events}; %#ok<SAGROW>
            if seed == plot_seed
                example.(profiles{ip}){ic} = out;
            end
            fprintf('%-10s seed %d  %-8s  %5.2f s  %6.1f m  events %2d\n', ...
                    profiles{ip}, seed, ctrl(ic).name, m.time, m.dist, numel(out.events));
        end
    end
end

T = cell2table(rows, 'VariableNames', {'profile', 'controller', 'seed', 'reached', ...
    'time_s', 'distance_m', 'est_rmse_pp', 'util_pct', 'slip_over_030_pct', ...
    'max_slip', 'boundaries', 'matched', 'false_events'});
writetable(T, fullfile(outdir, 'combined_runs.csv'));

%% ---------------- Summary over seeds ----------------
S = {};
for ip = 1:numel(profiles)
    for ic = 1:numel(ctrl)
        q = T(strcmp(T.profile, profiles{ip}) & strcmp(T.controller, ctrl(ic).name), :);
        S(end + 1, :) = {profiles{ip}, ctrl(ic).name, sum(q.reached), height(q), ...
            mean(q.distance_m), std(q.distance_m), mean(q.time_s), mean(q.est_rmse_pp), ...
            mean(q.util_pct), mean(q.slip_over_030_pct), sum(q.matched), sum(q.boundaries), ...
            sum(q.false_events)}; %#ok<SAGROW>
    end
end
Sum = cell2table(S, 'VariableNames', {'profile', 'controller', 'reached', 'runs', ...
    'dist_mean_m', 'dist_sd_m', 'time_mean_s', 'est_rmse_pp', 'util_pct', ...
    'slip_over_030_pct', 'matched', 'boundaries', 'false_events'});
writetable(Sum, fullfile(outdir, 'combined_summary.csv'));

fprintf('\n%-11s %-9s %8s %18s %9s %9s %9s %8s %6s\n', 'Profile', 'Control', 'Reached', ...
        'Distance (m)', 'Time (s)', 'RMSE pp', 'Util %', 'Matched', 'False');
for r = 1:height(Sum)
    fprintf('%-11s %-9s %4d/%-3d %9.1f +/- %5.1f %9.2f %9.2f %9.1f %5d/%-2d %6d\n', ...
        Sum.profile{r}, Sum.controller{r}, Sum.reached(r), Sum.runs(r), Sum.dist_mean_m(r), ...
        Sum.dist_sd_m(r), Sum.time_mean_s(r), Sum.est_rmse_pp(r), Sum.util_pct(r), ...
        Sum.matched(r), Sum.boundaries(r), Sum.false_events(r));
end

%% ---------------- Example time histories ----------------
colors = {[0.45 0.45 0.45], [0.75 0.20 0.20], [0.85 0.55 0.10], [0.10 0.40 0.70]};   % grey, red, orange, blue
styles = {'--', '-', ':', '-'};
for ip = 1:numel(profiles)
    runs = example.(profiles{ip});
    fig = figure('Name', ['Combined - ' profiles{ip}], 'Position', [100 100 1000 620]);
    tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
    title(tl, sprintf('All disturbances combined, %s grip (seed %d)', profiles{ip}, plot_seed));
    ax = gobjects(4, 1);
    for k = 1:4, ax(k) = nexttile(tl); hold(ax(k), 'on'); grid(ax(k), 'on'); end
    for ic = 1:numel(runs)
        L = runs{ic}.log;
        opt = {'Color', colors{ic}, 'LineStyle', styles{ic}, 'LineWidth', 1.2};
        plot(ax(1), L(:, 1), L(:, 2), opt{:}, 'DisplayName', runs{ic}.name);
        plot(ax(2), L(:, 1), L(:, 4), opt{:});
        plot(ax(3), L(:, 1), 100 * L(:, 6) ./ L(:, 7), opt{:});
        plot(ax(4), L(:, 1), L(:, 5), opt{:});
    end
    L = runs{1}.log;
    plot(ax(2), L(:, 1), L(:, 8), 'k:', 'LineWidth', 1.0);
    ylabel(ax(1), 'Vehicle speed (m/s)');      legend(ax(1), 'Location', 'northeast');
    ylabel(ax(2), 'Estimated slip  (dotted: true optimum)');
    ylabel(ax(3), 'Friction use \mu/\mu^* (%)');
    ylabel(ax(4), 'Actual slip');
    for k = 1:4, xlabel(ax(k), 'Time (s)'); end
    exportgraphics(fig, fullfile(outdir, ['combined_' profiles{ip} '.png']), 'Resolution', 150);
end
fprintf('\nResults saved in %s\n', outdir);
