function [X, st, detected] = road_detector(t, X, y, lambda, st, ctrl)
% X = [v; w; s; Tb; lambda_hat; y_lp; xi]. A road change is a friction jump without a slip jump.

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
            st.t_restart = st.hold_until;
        end
    end
end

st.y_prev      = y;
st.lambda_prev = lambda;
end
