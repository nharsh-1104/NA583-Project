
function [out1,out2,out3] = ...
    pesc_roadchange(mode,t,z,measurement,p,state)

% PESC_ROADCHANGE
%
% Enhanced PESC controller for:
%   1. Decreasing grip
%   2. Increasing grip
%
% Original PESC equations and gains remain unchanged.

switch lower(mode)

    %% Road-change detection

    case 'monitor'

        meas = measurement;

        detected = false;

        delta_mu = NaN;

        if isfinite(state.previous_mu)

            % Change in measured friction

            delta_mu = ...
                meas.mu-state.previous_mu;

            % Change in measured slip

            delta_lambda = ...
                meas.lambda-state.previous_lambda;

            % Adaptive detection threshold

            threshold = max( ...
                p.roadctrl.abs_mu_threshold, ...
                p.roadctrl.rel_mu_threshold * ...
                abs(state.previous_mu));

            % Detect both increasing and decreasing grip

            detected = ...
                t >= p.roadctrl.arm_time && ...
                t >= state.rearm_at && ...
                abs(delta_mu) >= threshold && ...
                abs(delta_lambda) <= ...
                p.roadctrl.max_lambda_step;

        end

        %% Road change detected

        if detected

            if delta_mu < 0

                % Decreasing grip:
                % Reduce previous slip estimate conservatively

                z(1) = max( ...
                    p.roadctrl.lambda_min, ...
                    min(p.roadctrl.lambda_max, ...
                    p.roadctrl.downscale*z(1)));

                hold_time = ...
                    p.roadctrl.freeze_on_drop;

            else

                % Increasing grip:
                % Retain the existing slip estimate

                hold_time = ...
                    p.roadctrl.freeze_on_rise;

            end

            %% Reset PESC filter states

            z(2) = meas.mu;

            z(3) = 0;

            %% Temporarily freeze adaptation

            state.freeze_until = ...
                t+hold_time;

            %% Prevent repeated detection

            state.rearm_at = ...
                t+p.roadctrl.refractory_time;

            %% Record detection information

            state.detected_times(end+1) = t;

            state.detected_signs(end+1) = ...
                sign(delta_mu);

            state.detected_dmu(end+1) = ...
                delta_mu;

        end

        %% Update previous measurements

        state.previous_mu = meas.mu;

        state.previous_lambda = meas.lambda;

        %% Monitor outputs

        out1 = z;

        out2 = state;

        out3 = detected;

    %% PESC controller dynamics

    case 'dynamics'

        % Run the original PESC without modifying its equations

        [zdot,lambda0,xi] = ...
            pesc(t,z,measurement,p);

        %% Freeze adaptation after detecting a road change

        if t < state.freeze_until

            % Freeze optimal-slip estimate

            zdot(1) = 0;

            % Freeze gradient-filter state

            zdot(3) = 0;

        end

        %% Controller outputs

        out1 = zdot;

        out2 = lambda0;

        out3 = xi;

    otherwise

        error('Unknown controller mode: %s',mode);

end

end
