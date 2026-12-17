%RUN_PHASE_SWEEP  Combined case: vary only the demodulation phase phi.
%
%   Uses the Stacked controller of combined_controllers.m (all three
%   modifications, road-change detector thresholds from the road-change
%   case) and changes nothing except phi. Every phi sees the same ten
%   noise seeds on both road schedules. The original PESC is included as
%   the reference.
%
%   The formula value (53.9 deg) over-corrects in this case. phi = 10 deg
%   gives the shortest braking on decreasing grip and beats the original
%   PESC on both schedules; it is used as ctrl(4) 'Retuned'.
%
%   Writes to results_combined/:
%     phase_sweep_runs.csv      one row per run
%     phase_sweep_summary.csv   mean / SD over seeds for each phi
%     combined_phi_decreasing.png, combined_phi_increasing.png
%         speed and slip estimate for Original, phi = 53.9 deg and
%         phi = 10 deg (seed 8, close to the ten-seed means)
%
%   Runtime: roughly 5-10 minutes (180 runs).

clear; clc; close all;

p        = combined_params();
ctrl     = combined_controllers(p);
profiles = {'decreasing', 'increasing'};
seeds    = 0:9;
plot_seed = 8;
phi_formula = rad2deg(ctrl(2).phi);
phis     = [0 5 10 15 20 28.5 40 phi_formula];    % deg; 28.5 = second-order lag model

outdir = fullfile(fileparts(mfilename('fullpath')), 'results_combined');
if ~exist(outdir, 'dir'), mkdir(outdir); end

%% ---------------- Run all cases ----------------
rows = {};
for ip = 1:numel(profiles)
    road = p.roads.(profiles{ip});
    for seed = seeds
        out = simulate_combined(p, ctrl(1), road, seed);
        m   = combined_metrics(out, p, road);
        rows(end + 1, :) = {profiles{ip}, 'Original', NaN, seed, m.reached, m.time, m.dist, ...
                            m.matched, m.false_events}; %#ok<SAGROW>
        for ph = phis
            c = ctrl(2);
            c.phi = deg2rad(ph);
            out = simulate_combined(p, c, road, seed);
            m   = combined_metrics(out, p, road);
            rows(end + 1, :) = {profiles{ip}, 'Stacked', ph, seed, m.reached, m.time, m.dist, ...
                                m.matched, m.false_events}; %#ok<SAGROW>
        end
        fprintf('%-10s seed %d done\n', profiles{ip}, seed);
    end
end
T = cell2table(rows, 'VariableNames', {'profile', 'controller', 'phi_deg', 'seed', ...
    'reached', 'time_s', 'distance_m', 'matched', 'false_events'});
writetable(T, fullfile(outdir, 'phase_sweep_runs.csv'));

%% ---------------- Summary ----------------
S = {};
fprintf('\n%-11s %-9s %7s %18s %8s %8s\n', 'Profile', 'Control', 'phi', 'Distance (m)', 'Matched', 'False');
for ip = 1:numel(profiles)
    q = T(strcmp(T.profile, profiles{ip}) & strcmp(T.controller, 'Original'), :);
    S(end + 1, :) = {profiles{ip}, 'Original', NaN, sum(q.reached), mean(q.distance_m), ...
                     std(q.distance_m), sum(q.matched), sum(q.false_events)}; %#ok<SAGROW>
    fprintf('%-11s %-9s %7s %9.1f +/- %5.1f %8s %8s\n', profiles{ip}, 'Original', '--', ...
            mean(q.distance_m), std(q.distance_m), '--', '--');
    for ph = phis
        q = T(strcmp(T.profile, profiles{ip}) & abs(T.phi_deg - ph) < 1e-9, :);
        S(end + 1, :) = {profiles{ip}, 'Stacked', ph, sum(q.reached), mean(q.distance_m), ...
                         std(q.distance_m), sum(q.matched), sum(q.false_events)}; %#ok<SAGROW>
        fprintf('%-11s %-9s %7.1f %9.1f +/- %5.1f %5d/%-2d %8d\n', profiles{ip}, 'Stacked', ph, ...
                mean(q.distance_m), std(q.distance_m), sum(q.matched), 2 * numel(seeds), ...
                sum(q.false_events));
    end
end
Sum = cell2table(S, 'VariableNames', {'profile', 'controller', 'phi_deg', 'reached', ...
    'dist_mean_m', 'dist_sd_m', 'matched', 'false_events'});
writetable(Sum, fullfile(outdir, 'phase_sweep_summary.csv'));

%% ---------------- Example time histories ----------------
names  = {'Original PESC', ...
          sprintf('Stacked, \\phi = %.1f^\\circ (formula)', phi_formula), ...
          'Stacked, \phi = 10^\circ (retuned)'};
cases  = {ctrl(1), ctrl(2), ctrl(4)};
colors = {[0.45 0.45 0.45], [0.75 0.20 0.20], [0.10 0.40 0.70]};   % grey, red, blue
styles = {'--', '-', '-'};
titles = {'Decreasing grip (dry \rightarrow wet \rightarrow ice)', ...
          'Increasing grip (ice \rightarrow wet \rightarrow dry)'};
for ip = 1:numel(profiles)
    road = p.roads.(profiles{ip});
    runs = cellfun(@(c) simulate_combined(p, c, road, plot_seed), cases, 'UniformOutput', false);
    fig = figure('Units', 'inches', 'Position', [1 1 3.5 3.6], 'Color', 'w');
    tl  = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, titles{ip}, 'FontSize', 8.5);
    a1 = nexttile(tl); hold(a1, 'on'); grid(a1, 'on'); box(a1, 'on');
    a2 = nexttile(tl); hold(a2, 'on'); grid(a2, 'on'); box(a2, 'on');
    for ic = 1:numel(runs)
        L = runs{ic}.log;
        opt = {'Color', colors{ic}, 'LineStyle', styles{ic}, 'LineWidth', 1.1};
        plot(a1, L(:, 1), L(:, 2), opt{:}, 'DisplayName', names{ic});
        plot(a2, L(:, 1), L(:, 4), opt{:}, 'HandleVisibility', 'off');
    end
    L = runs{1}.log;
    plot(a2, L(:, 1), L(:, 8), 'k:', 'LineWidth', 1.2, 'DisplayName', 'true \lambda^*');
    tmax = max(cellfun(@(r) r.log(end, 1), runs));
    xlim(a1, [0 tmax]); xlim(a2, [0 tmax]); ylim(a2, [0 0.31]);
    ylabel(a1, 'Speed v (m/s)'); ylabel(a2, 'Slip estimate'); xlabel(a2, 'Time (s)');
    set([a1 a2], 'FontSize', 7.5);
    legend(a1, 'Location', 'northeast', 'FontSize', 6.5);
    legend(a2, 'Location', 'northeast', 'FontSize', 6.5);
    exportgraphics(fig, fullfile(outdir, ['combined_phi_' profiles{ip} '.png']), 'Resolution', 300);
end
fprintf('\nResults saved in %s\n', outdir);
