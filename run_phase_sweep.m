clear; clc; close all;

p        = combined_params();
ctrl     = combined_controllers(p);
profiles = {'decreasing', 'increasing'};
seeds    = 0:9;
plot_seed = 8;    % distances close to the ten-seed means
phi_formula = rad2deg(ctrl(2).phi);
phis     = [0 5 10 15 20 28.5 40 phi_formula];    % 28.5 = second-order lag model

outdir = fullfile(fileparts(mfilename('fullpath')), 'results_combined');
if ~exist(outdir, 'dir'), mkdir(outdir); end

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

names  = {'Original PESC', ...
          sprintf('Stacked, \\phi = %.1f^\\circ (formula)', phi_formula), ...
          'Stacked, \phi = 10^\circ (retuned)'};
cases  = {ctrl(1), ctrl(2), ctrl(4)};
colors = {[0.45 0.45 0.45], [0.75 0.20 0.20], [0.10 0.40 0.70]};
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
