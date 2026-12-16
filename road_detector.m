function [X, st, detected] = road_detector(t, X, y, lambda, st, ctrl)
%ROAD_DETECTOR  Per-sample road-change detection with filter reset and hold.
%
%   [X, st, detected] = road_detector(t, X, y, lambda, st, ctrl)
%
%   Called once per time step, before integration.
%   X       full state [v; w; s; Tb; lambda_hat; y_lp; xi]
%   y       measured friction this sample,  lambda  measured slip this sample
%   st      detector memory (previous sample, hold / re-arm times)
%
%   An event is declared when friction jumps but slip does not:
%       |y - y_prev| >= max(abs_jump, rel_jump*|y_prev|)  and  |lambda - lambda_prev| <= slip_guard
%   On an event:
%       y_lp <- y            (remove the step from the high-pass output)
%       xi   <- 0            (discard the stale gradient)
%       lambda_hat <- drop_scale*lambda_hat   (grip drop only)
%       hold adaptation for hold_drop / hold_rise seconds

d = ctrl.detector;
detected = false;

if ~strcmp(d.type, 'none') && ~isnan(st.y_prev) ...
        && X(1) >= d.v_min && t >= d.arm_time && t >= st.rearm
    dy = y - st.y_prev;
    detected = abs(dy) >= max(d.abs_jump, d.rel_jump * abs(st.y_prev)) ...
               && abs(lambda - st.lambda_prev) <= d.slip_guard;
    if detected
        if dy < 0
            X(5) = ctrl.drop_scale * X(5);
            hold_time = ctrl.hold_drop;
        else
            hold_time = ctrl.hold_rise;
        end
        X(5) = min(max(X(5), 0.03), 0.30);
        X(6) = y;
        X(7) = 0;
        st.hold_until = t + hold_time;
        st.rearm      = t + d.refractory;
        if ctrl.gain_schedule
            st.t_restart = st.hold_until;   % fast adaptation again after the hold
        end
    end
end

st.y_prev      = y;
st.lambda_prev = lambda;
end
