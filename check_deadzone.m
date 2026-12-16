function scores = check_deadzone()
% Use the comparison script's plant, solver, initial states and gain schedule.
noise_seed = 7;
simulate_pesc_noise_case
thresholds = [0 .001 .002 .003 .005];
sequences = 101:110;
times = (2:output_dt:5.7)';
average = @(x) trapz(times,x)/(times(end)-times(1));
rows = zeros(numel(sequences)*numel(thresholds),6);
index = 0;
options = odeset(opts,'Events',[]);
for sequence = sequences
    rng(sequence,'twister');
    noise = griddedInterpolant(noise_time,noise_sigma*randn(size(noise_time)),'linear','nearest');
    for threshold = thresholds
        params = p;
        params.robust.delta = threshold;
        sol = ode45(@(t,x) dynamics(t,x,params,noise),[0 times(end)],X0,options);
        states = deval(sol,times).';
        assert(all(states(:,1)>v_stop));
        slip = 1-p.R*states(:,2)./states(:,1);
        error_pp = 100*(states(:,4)-p.lambda_star);
        bias = average(error_pp);
        index = index+1;
        rows(index,:) = [sequence threshold sqrt(average((error_pp-bias).^2)) ...
            bias sqrt(average(error_pp.^2)) 100*average(p.mu_fun(slip))/p.mu_star];
    end
end
scores = array2table(rows,'VariableNames',{'Sequence','Threshold','SlipSD_pp',...
    'MeanError_pp','EstimateRMSE_pp','FrictionUse_pct'});
writetable(scores,fullfile(fileparts(mfilename('fullpath')),'presentation','deadzone_study.csv'));
for threshold = thresholds
    disp(mean(rows(rows(:,2)==threshold,2:end),1));
end
end

function dx = dynamics(t,x,p,noise)
[~,meas] = abs_plant(x(1:3),0,p);
[dz,reference] = pesc_robust(t,x(4:6),meas.mu+noise(t),p);
torque = slip_controller(x(1:3),meas,reference,p);
dx = [abs_plant(x(1:3),torque,p);dz];
end
