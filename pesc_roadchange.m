function [out1,out2,out3] = ...
    pesc_roadchange(mode,t,z,measurement,p,state)


switch lower(mode)


    case 'monitor'

        meas = measurement;

        detected = false;

        delta_mu = NaN;

        if isfinite(state.previous_mu)


            delta_mu = ...
                meas.mu-state.previous_mu;


            delta_lambda = ...
                meas.lambda-state.previous_lambda;


            threshold = max( ...
                p.roadctrl.abs_mu_threshold, ...
                p.roadctrl.rel_mu_threshold * ...
                abs(state.previous_mu));


            detected = ...
                t >= p.roadctrl.arm_time && ...
                t >= state.rearm_at && ...
                abs(delta_mu) >= threshold && ...
                abs(delta_lambda) <= ...
                p.roadctrl.max_lambda_step;

        end


        if detected

            if delta_mu < 0


                z(1) = max( ...
                    p.roadctrl.lambda_min, ...
                    min(p.roadctrl.lambda_max, ...
                    p.roadctrl.downscale*z(1)));

                hold_time = ...
                    p.roadctrl.freeze_on_drop;

            else


                hold_time = ...
                    p.roadctrl.freeze_on_rise;

            end


            z(2) = meas.mu;

            z(3) = 0;


            state.freeze_until = ...
                t+hold_time;


            state.rearm_at = ...
                t+p.roadctrl.refractory_time;


            state.detected_times(end+1) = t;

            state.detected_signs(end+1) = ...
                sign(delta_mu);

            state.detected_dmu(end+1) = ...
                delta_mu;

        end


        state.previous_mu = meas.mu;

        state.previous_lambda = meas.lambda;


        out1 = z;

        out2 = state;

        out3 = detected;


    case 'dynamics'


        [zdot,lambda0,xi] = ...
            pesc(t,z,measurement,p);


        if t < state.freeze_until


            zdot(1) = 0;


            zdot(3) = 0;

        end


        out1 = zdot;

        out2 = lambda0;

        out3 = xi;

    otherwise

        error('Unknown controller mode: %s',mode);

end

end
