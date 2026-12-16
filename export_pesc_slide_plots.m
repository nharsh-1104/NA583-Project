function export_pesc_slide_plots()
% Recreate the single-run plots and table used in the presentation.
noise_seed = 7;
simulate_pesc_noise_case
folder = fullfile(fileparts(mfilename('fullpath')),'presentation');
if ~isfolder(folder)
    mkdir(folder);
end
summary_table.WindowEnd_s = repmat(common_end,4,1);
writetable(summary_table,fullfile(folder,'slide_results.csv'));
fields = {'lambda_hat','mu_true','torque'};
names = {'slip','mu_true','torque'};
labels = {'Estimated slip (%)','True friction, \mu','Torque (N m)'};
colors = [0 90 146;186 73 15]/255;
for k = 1:3
    dims = [1136 416];
    bounds = [.135 .22 .84 .715];
    if k == 1
        dims = [1492 374];
        bounds = [.092 .245 .895 .69];
    end
    f = figure('Visible','off','Color','w','Position',[20 20 dims]);
    ax = axes(f,'Position',bounds,'FontName','Arial','FontSize',22, ...
        'Box','off','YGrid','on','GridAlpha',.18);
    hold(ax,'on');
    for j = [2 4]
        values = results(j).(fields{k});
        if k == 1
            values = 100*values;
            writematrix([results(j).t values],fullfile(folder,sprintf('slide_trace%d.csv',j)));
        end
        plot(ax,results(j).t,values,'LineWidth',2.8,'Color',colors(j/2,:));
    end
    xlim(ax,[0 6]);
    xlabel(ax,'Braking time (s)');
    ylabel(ax,labels{k});
    switch k
        case 1
            ylim(ax,[2 11]);
            yticks(ax,[2 5 8 11]);
            yline(ax,5,'--','5% optimum','LabelHorizontalAlignment','left', ...
                'LabelVerticalAlignment','bottom','FontSize',19,'LineWidth',1.6);
        case 2
            ylim(ax,[0 .64]);
            yticks(ax,0:.2:.6);
            yline(ax,.6,'--','LineWidth',1.4);
        case 3
            ylim(ax,[0 1000]);
            yticks(ax,0:250:1000);
    end
    print(f,fullfile(folder,['slide_' names{k} '.png']),'-dpng','-r180');
    close(f);
end
end
