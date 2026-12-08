%RUN_PESC_NOISE_COMPARISON Four-case ABS/PESC measurement-noise experiment.
% No initialization script needs to run first.
% Required in this folder: abs_plant.m, slip_controller.m, pesc.m,
%                         pesc_robust.m, simulate_pesc_noise_case.m.
% A = original/clean; B = original/noisy;
% C = modified/clean; D = modified/same noise as B.
% Noise enters ONLY the performance measurement supplied to PESC.


clear; clc; close all;
script_folder = fileparts(mfilename('fullpath'));
addpath(script_folder);
required = {'abs_plant.m', 'slip_controller.m', 'pesc.m', 'pesc_robust.m', ...
    'simulate_pesc_noise_case.m'};
for j = 1:numel(required)
    assert(isfile(fullfile(script_folder, required{j})), ...
        'Missing dependency: %s. Keep all files in the same folder.', required{j});
end

noise_seed = 7;
simulate_pesc_noise_case

%% 6. Plots: identical colors identify cases in every figure
colors = [0 0.35 0.8; 0.85 0.2 0.1; 0.1 0.6 0.3; 0.55 0.15 0.75];
figure('Name','Four-case PESC comparison','Color','w','Position',[60 60 1250 800]);
subplot(3,2,1); plot_cases(results,'mu_true',colors);
yline(p.mu_star,'k--','Peak = 0.60','HandleVisibility','off');
ylabel('\mu_{true}'); title('True friction: performance achieved');
legend(case_names,'Location','best');
subplot(3,2,2); plot_cases(results,'lambda_hat',colors);
yline(p.lambda_star,'k--','Optimum = 0.05','HandleVisibility','off');
ylabel('\hat{\lambda}'); title('Estimated optimal slip');
subplot(3,2,3); plot_cases(results,'lambda',colors);
yline(p.lambda_star,'k--','Optimum = 0.05','HandleVisibility','off');
ylabel('\lambda'); title('Actual wheel slip, including dither response');
subplot(3,2,4); plot_cases(results,'torque',colors);
ylabel('Brake torque [N m]'); title('Brake torque');
subplot(3,2,5); plot_cases(results,'xi',colors);
yline(p.robust.delta,'k--','+dead-zone','HandleVisibility','off');
yline(-p.robust.delta,'k--','-dead-zone','HandleVisibility','off');
ylabel('\xi'); title('Filtered gradient before dead-zone');
subplot(3,2,6); hold on; grid on;
for j = 1:4
    plot(results(j).t,results(j).X(:,1),'Color',colors(j,:),'LineWidth',1.8);
end
xlabel('Time [s]'); ylabel('Vehicle speed [m/s]'); title('Vehicle deceleration');

figure('Name','Noise input and measured friction','Color','w','Position',[100 100 1100 700]);
subplot(3,1,1);
plot(noise_time,noise_samples,'Color',[0.35 0.35 0.35],'LineWidth',1.0);
xlim([0 max(arrayfun(@(r) r.t(end),results))]); grid on;
ylabel('n_\mu'); title('One pre-generated noise waveform shared by B and D');
for k = 1:2
    j = 2*k; r = results(j);
    subplot(3,1,k+1);
    plot(r.t,r.mu_measured,'Color',[0.75 0.75 0.75]); hold on;
    plot(r.t,r.mu_true,'Color',colors(j,:),'LineWidth',1.8);
    yline(p.mu_star,'k--','HandleVisibility','off');
    grid on; ylabel('\mu'); title(r.name);
    legend('Measured \mu supplied to PESC','True \mu','Location','best');
end
xlabel('Time [s]');

figure('Name','Comparison metrics','Color','w','Position',[140 140 1100 600]);
columns = [2 4 5 7];
labels = {'Distance to 1 m/s [m]','Mean friction utilization [%]', ...
          'Optimal-slip estimate RMSE','Torque variation per second [N m/s]'};
for k = 1:4
    subplot(2,2,k);
    b = bar(metric_values(:,columns(k)),'FaceColor','flat'); b.CData = colors;
    set(gca,'XTick',1:4,'XTickLabel',{'A','B','C','D'});
    ylabel(labels{k}); grid on;
    if k == 2, title('Higher is better'); else, title('Lower is better'); end
end

% Results remain in the MATLAB workspace. Optional file export:
% writetable(summary_table, fullfile(script_folder,'noise_comparison_metrics.csv'));
% save(fullfile(script_folder,'noise_comparison_results.mat'), ...
%     'results','summary_table','p','noise_time','noise_samples','noise_seed');

function plot_cases(results,field,colors)
    hold on; grid on;
    for j = 1:4
        plot(results(j).t,results(j).(field),'Color',colors(j,:),'LineWidth',1.8);
    end
    xlabel('Time [s]');
end
