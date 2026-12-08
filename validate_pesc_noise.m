function study = validate_pesc_noise()
% Reproduce the slide example and evaluate fresh matched noise sequences.
seeds = [7 101:120];
trials = cell(numel(seeds),1);
folder = fullfile(fileparts(mfilename('fullpath')),'presentation');
if ~isfolder(folder)
    mkdir(folder);
end
for trial = 1:numel(seeds)
    noise_seed = seeds(trial);
    simulate_pesc_noise_case
    assert(all(summary_table.Reached1mps));
    summary_table.Seed = repmat(noise_seed,4,1);
    summary_table.WindowEnd_s = repmat(common_end,4,1);
    trials{trial} = summary_table;
    if noise_seed == 7
        example = results;
    end
end
study = vertcat(trials{:});
writetable(study,fullfile(folder,'revised_trials.csv'));
original = study(6:4:end,:);
modified = study(8:4:end,:);
fig = figure('Color','w','Position',[50 50 1200 700],'Visible','off');
layout = tiledlayout(fig,2,2,'TileSpacing','loose','Padding','compact');
title(layout,'Slip estimation under noisy friction feedback','FontSize',22);
ax = nexttile(layout,[1 2]);
plot(ax,example(2).t,100*example(2).lambda_hat,'LineWidth',2);
hold(ax,'on');
plot(ax,example(4).t,100*example(4).lambda_hat,'LineWidth',2);
yline(ax,5,'k--');
legend(ax,{'Original','Revised','Road optimum'},'Orientation','horizontal');
xlabel(ax,'Time (s)');
ylabel(ax,'Estimated slip (%)');
title(ax,'Same noise sequence as the original slide (seed 7)');
fields = {'EstimateRMSE','DistanceTo1mps_m'};
labels = {'Estimate RMSE (slip percentage points)','Distance to 1 m/s (m)'};
scale = [100 1];
for panel = 1:2
    ax = nexttile(layout);
    values = scale(panel)*[original.(fields{panel}),modified.(fields{panel})];
    plot(ax,[1 2],values','Color',[0.65 0.72 0.8]);
    hold(ax,'on');
    plot(ax,[1 2],mean(values),'o-','Color',[0.02 0.28 0.46],'LineWidth',3);
    xlim(ax,[0.8 2.2]);
    xticks(ax,[1 2]);
    xticklabels(ax,{'Original','Revised'});
    ylabel(ax,labels{panel});
    title(ax,sprintf('Lower in %d of 20 paired trials',sum(values(:,2)<values(:,1))));
    subtitle(ax,sprintf('Mean (dark line)   %.2f to %.2f',mean(values)));
end
set(findall(fig,'Type','axes'),'FontSize',13,'Box','off','YGrid','on');
exportgraphics(fig,fullfile(folder,'revised_noise_results.png'),'Resolution',180);
close(fig);
end
