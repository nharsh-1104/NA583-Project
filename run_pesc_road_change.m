clear;
clc;
close all;


p_base.m = 400;
p_base.g = 9.81;
p_base.R = 0.3;
p_base.I = 1.0;
p_base.B = 0.01;
p_base.Tmax = 5000;
p_base.c = 20;


p_base.lambda_star = 0.05;
p_base.mu_star = 0.60;

p_base.mu_fun = @(lam) ...
    2*0.60*0.05*lam ./ (0.05^2 + lam.^2);


p_base.es.a = 0.02;
p_base.es.w = 10;
p_base.es.wh = 2;
p_base.es.wl = 3;
p_base.es.k = 8;
p_base.es.phi = 0;


p_base.sim.v0 = 33.33;
p_base.sim.lambda_hat0 = 0.10;
p_base.sim.v_stop = 1.0;
p_base.sim.t_end = 40;
p_base.sim.dt = 0.001;



p_base.roadctrl.abs_mu_threshold = 0.025;
p_base.roadctrl.rel_mu_threshold = 0.15;
p_base.roadctrl.max_lambda_step = 0.015;


p_base.roadctrl.arm_time = 0.50;
p_base.roadctrl.refractory_time = 0.70;


p_base.roadctrl.freeze_on_drop = 0.30;
p_base.roadctrl.freeze_on_rise = 0.10;


p_base.roadctrl.downscale = 0.70;
p_base.roadctrl.lambda_min = 0.03;
p_base.roadctrl.lambda_max = 0.30;


scenarios = {'decreasing_grip', 'increasing_grip'};

scenario_names = {'Decreasing Grip', 'Increasing Grip'};

all_results = struct();


for case_idx = 1:numel(scenarios)


    p = p_base;

    scenario = scenarios{case_idx};
    scenario_name = scenario_names{case_idx};

    switch scenario

        case 'decreasing_grip'

            p.road.boundaries = [45 100];

            p.road.mu_peaks = ...
                [0.60 0.40 0.16];

            p.road.lambda_peaks = ...
                [0.05 0.06 0.03];

        case 'increasing_grip'

            p.road.boundaries = [45 100];

            p.road.mu_peaks = ...
                [0.16 0.40 0.60];

            p.road.lambda_peaks = ...
                [0.03 0.06 0.05];

        otherwise

            error('Unknown scenario: %s', scenario);

    end

    validate_road(p.road);


    p_fixed = p;

    p_fixed.road.boundaries = [];

    p_fixed.road.mu_peaks = ...
        p.road.mu_peaks(1);

    p_fixed.road.lambda_peaks = ...
        p.road.lambda_peaks(1);



    original_fixed = simulate_case(p_fixed, false);


    original_change = simulate_case(p, false);


    modified_change = simulate_case(p, true);


    t_ode = [];
    X_ode = [];

    if abs(p.road.mu_peaks(1) - p.mu_star) < 1e-12 && ...
       abs(p.road.lambda_peaks(1) - p.lambda_star) < 1e-12

        x0 = [p.sim.v0;
              p.sim.v0/p.R;
              0];

        z0 = [p.sim.lambda_hat0;
              p.mu_fun(p.sim.lambda_hat0);
              0];

        opts = odeset( ...
            'Events', ...
            @(t,X) stop_at_speed(t,X,p.sim.v_stop), ...
            'RelTol',1e-6, ...
            'AbsTol',1e-8, ...
            'MaxStep',1e-3);

        [t_ode,X_ode] = ode45( ...
            @(t,X) original_rhs(t,X,p), ...
            [0 p.sim.t_end], ...
            [x0;z0],opts);

        fprintf('\nOriginal baseline verification\n');

        fprintf('ODE45 distance: %.3f m\n', ...
            X_ode(end,3));

        fprintf('RK4 distance:   %.3f m\n', ...
            original_fixed.s(end));

        fprintf('Distance difference: %.4f m\n', ...
            original_fixed.s(end)-X_ode(end,3));

    end


    fprintf('\n');
    fprintf('========================================\n');
    fprintf('          %s\n', upper(scenario_name));
    fprintf('========================================\n');

    fprintf('\nPeak friction values:\n');

    for j = 1:numel(p.road.mu_peaks)

        fprintf('Segment %d: mu* = %.2f, lambda* = %.3f\n', ...
            j, ...
            p.road.mu_peaks(j), ...
            p.road.lambda_peaks(j));

    end

    fprintf('\nTransition distances: ');

    fprintf('%.1f m  ',p.road.boundaries);

    fprintf('\n');


    print_case( ...
        'Original PESC - Constant Grip', ...
        original_fixed);

    print_case( ...
        'Original PESC - Changing Grip', ...
        original_change);

    print_case( ...
        'Enhanced PESC - Changing Grip', ...
        modified_change);


    fprintf('\nEnhanced Controller Detections:\n');

    if isempty(modified_change.detected_times)

        fprintf('No grip changes detected.\n');

    else

        for j = 1:numel(modified_change.detected_times)

            if modified_change.detected_signs(j) < 0

                direction = 'Grip decrease';

            else

                direction = 'Grip increase';

            end

            fprintf(['Detection %d: %.3f s, %s, ' ...
                     'Delta mu = %+.4f\n'], ...
                j, ...
                modified_change.detected_times(j), ...
                direction, ...
                modified_change.detected_dmu(j));

        end

    end


    if original_change.stopped && modified_change.stopped

        distance_original = original_change.s(end);
        distance_modified = modified_change.s(end);

        time_original = original_change.t(end);
        time_modified = modified_change.t(end);

        distance_improvement = ...
            100*(distance_original-distance_modified) ...
            /distance_original;

        time_improvement = ...
            100*(time_original-time_modified) ...
            /time_original;

        fprintf('\nPerformance Comparison:\n');

        fprintf('Original distance: %.3f m\n', ...
            distance_original);

        fprintf('Enhanced distance: %.3f m\n', ...
            distance_modified);

        fprintf('Distance reduction: %.2f %%\n', ...
            distance_improvement);

        fprintf('Original braking time: %.3f s\n', ...
            time_original);

        fprintf('Enhanced braking time: %.3f s\n', ...
            time_modified);

        fprintf('Braking time reduction: %.2f %%\n', ...
            time_improvement);

    else

        distance_improvement = NaN;
        time_improvement = NaN;

        fprintf('\nBraking comparison incomplete.\n');

        fprintf(['At least one controller did not reach ' ...
                 'the stopping speed.\n']);

    end


    fig = figure( ...
        'Name',scenario_name, ...
        'Color','w', ...
        'Position',[80+40*case_idx 60 1250 850]);

    sgtitle(['PESC Comparison - ' scenario_name], ...
        'FontSize',16, ...
        'FontWeight','bold');


    color_fixed = [0.50 0.50 0.50];
    color_original = [0.85 0.15 0.15];
    color_modified = [0.00 0.35 0.80];


    subplot(3,2,1);

    plot(original_fixed.t, ...
        original_fixed.mu, ...
        'Color',color_fixed, ...
        'LineWidth',1.0);

    hold on;

    plot(original_change.t, ...
        original_change.mu, ...
        'Color',color_original, ...
        'LineWidth',1.3);

    plot(modified_change.t, ...
        modified_change.mu, ...
        'Color',color_modified, ...
        'LineWidth',1.3);

    stairs(original_change.t, ...
        original_change.mu_peak_true, ...
        '--','Color',color_original, ...
        'LineWidth',1.0);

    stairs(modified_change.t, ...
        modified_change.mu_peak_true, ...
        '--','Color',color_modified, ...
        'LineWidth',1.0);

    mark_boundaries(original_change.switch_times, ...
        color_original);

    mark_boundaries(modified_change.switch_times, ...
        color_modified);

    xlabel('Time (s)');
    ylabel('\mu');

    title('Friction Coefficient');

    legend('Constant Grip', ...
        'Original PESC', ...
        'Enhanced PESC', ...
        'Peak - Original', ...
        'Peak - Enhanced', ...
        'Location','best');

    grid on;


    subplot(3,2,2);

    plot(original_fixed.t, ...
        original_fixed.lambda, ...
        'Color',color_fixed, ...
        'LineWidth',1.0);

    hold on;

    plot(original_change.t, ...
        original_change.lambda, ...
        'Color',color_original, ...
        'LineWidth',1.3);

    plot(modified_change.t, ...
        modified_change.lambda, ...
        'Color',color_modified, ...
        'LineWidth',1.3);

    stairs(original_change.t, ...
        original_change.lambda_peak_true, ...
        '--','Color',color_original);

    stairs(modified_change.t, ...
        modified_change.lambda_peak_true, ...
        '--','Color',color_modified);

    mark_boundaries(original_change.switch_times, ...
        color_original);

    mark_boundaries(modified_change.switch_times, ...
        color_modified);

    xlabel('Time (s)');
    ylabel('\lambda');

    title('Actual Wheel Slip');

    legend('Constant Grip', ...
        'Original PESC', ...
        'Enhanced PESC', ...
        'Optimum - Original', ...
        'Optimum - Enhanced', ...
        'Location','best');

    grid on;


    subplot(3,2,3);

    plot(original_fixed.t, ...
        original_fixed.lambda_hat, ...
        'Color',color_fixed, ...
        'LineWidth',1.0);

    hold on;

    plot(original_change.t, ...
        original_change.lambda_hat, ...
        'Color',color_original, ...
        'LineWidth',1.3);

    plot(modified_change.t, ...
        modified_change.lambda_hat, ...
        'Color',color_modified, ...
        'LineWidth',1.3);

    stairs(original_change.t, ...
        original_change.lambda_peak_true, ...
        '--','Color',color_original);

    stairs(modified_change.t, ...
        modified_change.lambda_peak_true, ...
        '--','Color',color_modified);

    mark_boundaries(original_change.switch_times, ...
        color_original);

    mark_boundaries(modified_change.switch_times, ...
        color_modified);


    for j = 1:numel(modified_change.detected_times)

        td = modified_change.detected_times(j);

        [~,idx] = min(abs(modified_change.t-td));

        plot(td,modified_change.lambda_hat(idx), ...
            'o', ...
            'Color',color_modified, ...
            'MarkerFaceColor',color_modified, ...
            'MarkerSize',5, ...
            'HandleVisibility','off');

    end

    xlabel('Time (s)');
    ylabel('Estimated Optimal Slip');

    title('PESC Slip Estimate');

    legend('Constant Grip', ...
        'Original PESC', ...
        'Enhanced PESC', ...
        'Optimum - Original', ...
        'Optimum - Enhanced', ...
        'Location','best');

    grid on;


    subplot(3,2,4);

    plot(original_fixed.t, ...
        original_fixed.v, ...
        'Color',color_fixed, ...
        'LineWidth',1.0);

    hold on;

    plot(original_change.t, ...
        original_change.v, ...
        'Color',color_original, ...
        'LineWidth',1.3);

    plot(modified_change.t, ...
        modified_change.v, ...
        'Color',color_modified, ...
        'LineWidth',1.3);

    mark_boundaries(original_change.switch_times, ...
        color_original);

    mark_boundaries(modified_change.switch_times, ...
        color_modified);

    xlabel('Time (s)');
    ylabel('Vehicle Speed (m/s)');

    title('Vehicle Speed');

    legend('Constant Grip', ...
        'Original PESC', ...
        'Enhanced PESC', ...
        'Location','best');

    grid on;


    subplot(3,2,5);

    plot(original_fixed.t, ...
        original_fixed.u, ...
        'Color',color_fixed, ...
        'LineWidth',1.0);

    hold on;

    plot(original_change.t, ...
        original_change.u, ...
        'Color',color_original, ...
        'LineWidth',1.3);

    plot(modified_change.t, ...
        modified_change.u, ...
        'Color',color_modified, ...
        'LineWidth',1.3);

    mark_boundaries(original_change.switch_times, ...
        color_original);

    mark_boundaries(modified_change.switch_times, ...
        color_modified);

    xlabel('Time (s)');
    ylabel('Brake Torque (N m)');

    title('Applied Brake Torque');

    legend('Constant Grip', ...
        'Original PESC', ...
        'Enhanced PESC', ...
        'Location','best');

    grid on;


    subplot(3,2,6);

    plot(original_fixed.t, ...
        original_fixed.s, ...
        'Color',color_fixed, ...
        'LineWidth',1.0);

    hold on;

    plot(original_change.t, ...
        original_change.s, ...
        'Color',color_original, ...
        'LineWidth',1.3);

    plot(modified_change.t, ...
        modified_change.s, ...
        'Color',color_modified, ...
        'LineWidth',1.3);

    for j = 1:numel(p.road.boundaries)

        yline(p.road.boundaries(j), ...
            'k--', ...
            'HandleVisibility','off');

    end

    xlabel('Time (s)');
    ylabel('Distance Traveled (m)');

    title('Braking Distance');

    legend('Constant Grip', ...
        'Original PESC', ...
        'Enhanced PESC', ...
        'Location','best');

    grid on;

   

    all_results.(scenario).parameters = p;

    all_results.(scenario).original_fixed = ...
        original_fixed;

    all_results.(scenario).original_change = ...
        original_change;

    all_results.(scenario).modified_change = ...
        modified_change;

    all_results.(scenario).distance_improvement = ...
        distance_improvement;

    all_results.(scenario).time_improvement = ...
        time_improvement;

end






function validate_road(road)

    if numel(road.mu_peaks) ~= ...
            numel(road.boundaries)+1 || ...
       numel(road.lambda_peaks) ~= ...
            numel(road.mu_peaks) || ...
       any(diff(road.boundaries)<=0) || ...
       any(road.boundaries<=0) || ...
       any(road.mu_peaks<=0) || ...
       any(road.lambda_peaks<=0)

        error('Invalid road schedule.');

    end

end



function out = simulate_case(p,enhanced)

    h = p.sim.dt;

    sample_count = floor(p.sim.t_end/h)+1;


    initial_mu = ...
        2*p.road.mu_peaks(1)* ...
        p.road.lambda_peaks(1)* ...
        p.sim.lambda_hat0 / ...
        (p.road.lambda_peaks(1)^2 + ...
        p.sim.lambda_hat0^2);


    X = [p.sim.v0;
         p.sim.v0/p.R;
         0;
         p.sim.lambda_hat0;
         initial_mu;
         0];


    state.previous_mu = NaN;
    state.previous_lambda = NaN;

    state.freeze_until = -Inf;
    state.rearm_at = 0;

    state.detected_times = [];
    state.detected_signs = [];
    state.detected_dmu = [];


    fields = {'t','v','w','s','lambda','mu', ...
              'lambda0','lambda_hat','xi','u', ...
              'mu_peak_true','lambda_peak_true'};

    for j = 1:numel(fields)

        out.(fields{j}) = zeros(sample_count,1);

    end

    n = sample_count;


    for i = 1:sample_count

        t = (i-1)*h;

        [~,meas] = ...
            abs_plant_roadchange(X(1:3),0,p);


        if enhanced

            [z_new,state] = pesc_roadchange( ...
                'monitor', ...
                t,X(4:6),meas,p,state);

            X(4:6) = z_new;

        end


        [~,signal] = ...
            closed_loop(t,X,p,enhanced,state);


        out.t(i) = t;

        out.v(i) = X(1);
        out.w(i) = X(2);
        out.s(i) = X(3);

        out.lambda(i) = meas.lambda;
        out.mu(i) = meas.mu;

        out.lambda0(i) = signal.lambda0;
        out.lambda_hat(i) = X(4);

        out.xi(i) = signal.xi;
        out.u(i) = signal.u;

        out.mu_peak_true(i) = ...
            meas.mu_peak_true;

        out.lambda_peak_true(i) = ...
            meas.lambda_peak_true;


        if X(1) <= p.sim.v_stop || i == sample_count

            n = i;
            break;

        end


        k1 = closed_loop( ...
            t,X,p,enhanced,state);

        k2 = closed_loop( ...
            t+h/2,X+h*k1/2,p,enhanced,state);

        k3 = closed_loop( ...
            t+h/2,X+h*k2/2,p,enhanced,state);

        k4 = closed_loop( ...
            t+h,X+h*k3,p,enhanced,state);

        X = X + ...
            (h/6)*(k1+2*k2+2*k3+k4);

    end


    for j = 1:numel(fields)

        temp = out.(fields{j});

        out.(fields{j}) = temp(1:n);

    end


    out.switch_times = ...
        NaN(size(p.road.boundaries));

    for j = 1:numel(p.road.boundaries)

        idx = find( ...
            out.s >= p.road.boundaries(j), ...
            1,'first');

        if ~isempty(idx)

            out.switch_times(j) = out.t(idx);

        end

    end


    out.detected_times = state.detected_times;

    out.detected_signs = state.detected_signs;

    out.detected_dmu = state.detected_dmu;

    out.stopped = out.v(end) <= p.sim.v_stop;

end



function [dX,signal] = ...
    closed_loop(t,X,p,enhanced,state)

    x = X(1:3);

    z = X(4:6);

    [~,meas] = abs_plant_roadchange(x,0,p);

    if enhanced

        [zdot,lambda0,xi] = pesc_roadchange( ...
            'dynamics', ...
            t,z,meas.mu,p,state);

    else


        [zdot,lambda0,xi] = ...
            pesc(t,z,meas.mu,p);

    end


    u = slip_controller(x,meas,lambda0,p);


    xdot = abs_plant_roadchange(x,u,p);


    dX = [xdot;zdot];

    signal.lambda0 = lambda0;
    signal.xi = xi;
    signal.u = u;

end



function dX = original_rhs(t,X,p)

    x = X(1:3);

    z = X(4:6);

    [~,meas] = abs_plant(x,0,p);

    [zdot,lambda0] = ...
        pesc(t,z,meas.mu,p);

    u = slip_controller(x,meas,lambda0,p);

    xdot = abs_plant(x,u,p);

    dX = [xdot;zdot];

end



function [value,isterminal,direction] = ...
    stop_at_speed(~,X,v_stop)

    value = X(1)-v_stop;

    isterminal = 1;

    direction = -1;

end



function mark_boundaries(times,line_color)

    for j = 1:numel(times)

        if isfinite(times(j))

            xline(times(j),':', ...
                'Color',line_color, ...
                'LineWidth',0.8, ...
                'HandleVisibility','off');

        end

    end

end



function print_case(label,d)

    fprintf('\n%s\n',label);

    if d.stopped

        fprintf('  Time to 1 m/s: %.3f s\n', ...
            d.t(end));

        fprintf('  Distance to 1 m/s: %.3f m\n', ...
            d.s(end));

    else

        fprintf('  Stopping speed not reached.\n');

        fprintf('  Final simulated distance: %.3f m\n', ...
            d.s(end));

    end

    fprintf('  Final slip estimate: %.4f\n', ...
        d.lambda_hat(end));

    fprintf('  Number of detections: %d\n', ...
        numel(d.detected_times));

    for j = 1:numel(d.switch_times)

        if isfinite(d.switch_times(j))

            fprintf('  Transition %d: %.3f s\n', ...
                j,d.switch_times(j));

        else

            fprintf('  Transition %d: Not reached\n',j);

        end

    end

end
