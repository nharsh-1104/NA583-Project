function m = combined_metrics(out, p, road)
%COMBINED_METRICS  Braking and detection metrics for one combined run.
%
%   m = combined_metrics(out, p, road)
%
%   reached      true if the car slowed to p.sim.v_stop
%   time, dist   time and distance to v_stop (interpolated), or at cutoff
%   est_rmse_pp  RMS(lambda_hat - lambda_star) after 2 s, slip percentage points
%   util_pct     mean(mu / mu_star) after 2 s, percent
%   slip30_pct   percent of time with actual slip above 0.30
%   max_slip     largest actual slip (1 = locked wheel)
%   matched      true road boundaries detected within [-2 ms, +0.4 s]
%   false_events detections not near any true boundary

L = out.log;
t = L(:, 1);  v = L(:, 2);  s = L(:, 3);  lam_hat = L(:, 4);
lam = L(:, 5);  mu = L(:, 6);  mu_s = L(:, 7);  lam_s = L(:, 8);

m.reached = v(end) <= p.sim.v_stop;
m.time = t(end);
m.dist = s(end);
if m.reached && numel(t) > 1
    f = (v(end - 1) - p.sim.v_stop) / (v(end - 1) - v(end));
    m.time = t(end - 1) + f * (t(end) - t(end - 1));
    m.dist = s(end - 1) + f * (s(end) - s(end - 1));
end

ix = t >= 2;
if ~any(ix), ix = true(size(t)); end
m.est_rmse_pp = 100 * sqrt(mean((lam_hat(ix) - lam_s(ix)).^2));
m.util_pct    = 100 * mean(mu(ix) ./ mu_s(ix));
m.slip30_pct  = 100 * mean(lam > 0.30);
m.max_slip    = max(lam);

% Times at which the car crossed each true road boundary
tb = [];
for b = road(2:end, 1)'
    k = find(s >= b, 1);
    if ~isempty(k), tb(end + 1) = t(k); end %#ok<AGROW>
end
ev = out.events;
near = @(e) any(e >= tb - 0.002 & e <= tb + 0.4);
m.boundaries   = numel(tb);
m.matched      = sum(arrayfun(@(b) any(ev >= b - 0.002 & ev <= b + 0.4), tb));
m.false_events = sum(arrayfun(@(e) ~near(e), ev));
end
