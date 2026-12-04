function S = t1_approach_comparison(runDir, levels)
%T1_APPROACH_COMPARISON  Tier 1 approach to a stationary beacon: open loop vs pole placement vs scheduled LQR.
%
%   S = t1_approach_comparison()                      latest Runs/*/*_t1_approach_sim, levels 'none' and 's1 measured'
%   S = t1_approach_comparison(runDir, 'none')        one run folder, one multipath level
%
%   Data: python Tools/t1_approach_sim.py (nonlinear bicycle plant, acoustic pairs, delay-aware EKF,
%   supervisor; 48 seeds, start 1.75 +- 0.1 m, beta0 in +-15 deg, stand-off 1.0 m). The open-loop case is a
%   true open loop: no sensing, a timed straight drive planned from the nominal start (v_cmd for
%   (1.75 - 1.0)/v_cmd s, omega_cmd = 0) with the plant errors measured on hardware (speed scale 0.88-0.96,
%   right yaw drift 1-4 deg/s). It is the same at every multipath level.
%
%   Approach model (LTV, stationary beacon, small beta):  rho' = -v,  beta' = a(t) beta - g(t) omega,
%   a = v/rho, g = 1 + l/rho. With omega = k_beta beta the bearing channel is beta' = p(t) beta, p = a - g k_beta:
%       open loop        k_beta = 0                         p = a(t) > 0  (unstable, beta grows as rho0/rho)
%       pole placement   k_beta = (a + lambda_b)/g          p = -lambda_b
%       scheduled LQR    k_beta = (a + sqrt(a^2 + g^2 lambda_b^2))/g    p = -sqrt(a^2 + g^2 lambda_b^2)
%   The dashed lines in panel (b) integrate this model along each simulated run (true v and rho, no delay,
%   no estimator) from the first TRACK sample; the gap to the solid lines is the cost of the 0.49 s
%   information delay, the actuator lags and the estimation error.
%
%   Figures: <runDir>/t1_comparison_<level>.png. Metrics: <runDir>/t1_metrics_<level>.csv and S.

root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(runDir)
    d = dir(fullfile(root, 'Runs', '*', '*_t1_approach_sim'));
    assert(~isempty(d), 'No t1_approach_sim run found: python Tools/t1_approach_sim.py');
    [~, i] = sort({d.name});  i = i(end);  runDir = fullfile(d(i).folder, d(i).name);
end
if nargin < 2, levels = {'none', 's1 measured'}; end
if ischar(levels) || isstring(levels), levels = cellstr(levels); end

meta = jsondecode(fileread(fullfile(runDir, 'meta.json')));
opts = detectImportOptions(fullfile(runDir, 'traces.csv'));
opts = setvartype(opts, {'law', 'level', 'mode', 'reason'}, 'string');
T = readtable(fullfile(runDir, 'traces.csv'), opts);
fprintf('%s: %d rows\n', runDir, height(T));

P.lam = meta.approach_design.bearing_rate;  P.lamr = meta.approach_design.range_rate;
P.ell = meta.horn_offset_m;  P.rs = meta.standoff_m;  P.tol = meta.tolerance_m;  P.clr = meta.clearance_m;
for k = 1:numel(levels)
    S.(matlab.lang.makeValidName(levels{k})) = one_level(T(T.level == levels{k}, :), levels{k}, P, runDir);
end
end

%% ======================================================================================================
function M = one_level(L, lev, P, runDir)
laws  = {'open_loop', 'place', 'lqi'};
names = {'open loop (timed drive)', 'pole placement', 'scheduled LQR'};
co = lines(2);  col = {[0 0 0], co(2,:), co(1,:)};           % MATLAB default order: LQR blue, PP orange
seeds = unique(L.seed);  nS = numel(seeds);

% ---- reshape to [time x seed] per law; all runs share the same 60 s grid -------------------------------
for k = 1:3
    X = sortrows(L(L.law == laws{k}, :), {'seed', 't'});
    nT = height(X)/nS;
    f = @(v) reshape(X.(v), nT, nS);
    D(k) = struct('t', f('t'), 'rho', f('rho'), 'beta', f('beta'), 'v', f('v'), 'omega', f('omega'), ...
                  'fx', f('fx'), 'fy', f('fy'), 'tx', f('tx'), 'ty', f('ty'), 'mode', f('mode'), 'reason', f('reason')); %#ok<AGROW>
end
t = D(3).t(:, 1);  dt = t(2) - t(1);

% stop index and first driving index per seed: closed loop = stand-off latch / first TRACK sample,
% open loop = end of the timed drive / first OPEN sample
stopReason = ["timed_drive_end", "stationary_target_standoff", "stationary_target_standoff"];
startMode  = ["OPEN", "TRACK", "TRACK"];
for k = 1:3
    for s = 1:nS
        i = find(D(k).reason(:, s) == stopReason(k), 1);  if isempty(i), i = numel(t); end
        D(k).istop(s) = i;
        D(k).latched(s) = D(k).reason(end, s) == stopReason(k);
        j = find(D(k).mode(:, s) == startMode(k), 1);  if isempty(j), j = 1; end
        D(k).i0(s) = j;
    end
end

% LTV-model prediction of beta along every run: beta' = (a - g k_beta) beta, v and rho from the run
for k = 1:3
    D(k).bmod = nan(size(D(k).beta));
    for s = 1:nS
        i0 = D(k).i0(s);  i1 = D(k).istop(s);  b = D(k).beta(i0, s);  D(k).bmod(i0, s) = b;
        for i = i0:i1-1
            a = D(k).v(i, s)/D(k).rho(i, s);  g = 1 + P.ell/D(k).rho(i, s);
            switch laws{k}
                case 'open_loop', p = a;
                case 'place',     p = -P.lam;
                case 'lqi',       p = -sqrt(a^2 + g^2*P.lam^2);
            end
            b = b*exp(p*dt);  D(k).bmod(i+1, s) = b;
        end
        D(k).bmod(i1+1:end, s) = b;                                   % after the stop v = 0: nothing moves
    end
end

% ---- metrics ------------------------------------------------------------------------------------------
M = table('Size', [3 10], 'VariableTypes', [{'string'}, repmat({'double'}, 1, 9)], ...
    'VariableNames', {'law', 'success_pct', 'stop_time_s', 'stop_time_sd', 'final_range_err_m', 'final_range_err_sd', ...
                      'final_abs_bearing_deg', 'bearing_settle_5deg_s', 'effort_int_omega2', 'min_range_m'});
for k = 1:3
    is = D(k).istop;  idx = sub2ind(size(D(k).rho), is, 1:nS);
    rf = D(k).rho(idx);  bf = abs(rad2deg(D(k).beta(idx)));
    ok = D(k).latched & abs(rf - P.rs) <= P.tol & min(D(k).rho) >= P.clr;
    ts = nan(1, nS);  eff = nan(1, nS);
    for s = 1:nS
        r = D(k).i0(s):is(s);  bad = find(abs(rad2deg(D(k).beta(r, s))) > 5, 1, 'last');
        if isempty(bad), ts(s) = t(r(1)); elseif bad < numel(r), ts(s) = t(r(bad+1)); end
        eff(s) = sum(D(k).omega(1:is(s), s).^2)*dt;
    end
    succ = 100*mean(ok);  if k == 1, ts(:) = NaN; end                           % open loop: no bearing regulation, no settling
    M(k, :) = {names{k}, succ, mean(t(is)), std(t(is)), mean(rf - P.rs), std(rf - P.rs), mean(bf), ...
               mean(ts, 'omitnan'), mean(eff), min(D(k).rho(:))};
    D(k).rf = rf;  D(k).bf = rad2deg(D(k).beta(idx));  D(k).ok = ok;
end
fprintf('\nTier 1, multipath level "%s", %d seeds (open loop = timed drive, no sensing, measured plant errors):\n', lev, nS);
disp(M);
writetable(M, fullfile(runDir, sprintf('t1_metrics_%s.csv', strrep(lev, ' ', '_'))));

% ---- figure -------------------------------------------------------------------------------------------
tstop = sort(t(D(3).istop));  tmax = min(60, ceil(tstop(ceil(.9*nS)) + 3));     % 90th percentile of LQR stop time
fig = figure('Color', 'w', 'Position', [60 60 1500 860]);
tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Tier 1 approach to a stationary beacon: start 1.75 \\pm 0.1 m, \\beta_0 \\in \\pm15\\circ, stand-off %.1f m  |  %d seeds, multipath: %s', ...
      P.rs, nS, lev), 'FontWeight', 'bold');

% (a) top view of one representative seed
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  axis(ax, 'equal');
b0 = abs(rad2deg(D(3).beta(1, :)));  [~, s] = min(abs(b0 - 12));             % the seed whose |beta0| is closest to 12 deg
bx = D(3).tx(1, s);  by = D(3).ty(1, s);  th = linspace(0, 2*pi, 200);
fill(ax, bx + P.tol*0 + (P.rs+P.tol)*cos(th), by + (P.rs+P.tol)*sin(th), [.93 .93 .93], 'EdgeColor', 'none', 'HandleVisibility', 'off');
fill(ax, bx + (P.rs-P.tol)*cos(th), by + (P.rs-P.tol)*sin(th), 'w', 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax, bx + P.rs*cos(th), by + P.rs*sin(th), ':', 'Color', [.5 .5 .5], 'DisplayName', 'stand-off \pm tolerance');
plot(ax, bx + P.clr*cos(th), by + P.clr*sin(th), '--', 'Color', [.6 0 0], 'DisplayName', 'clearance');
h = gobjects(3, 1);
for k = 1:3
    i1 = D(k).istop(s);
    h(k) = plot(ax, D(k).fx(1:i1, s), D(k).fy(1:i1, s), '-', 'Color', col{k}, 'LineWidth', 1.6, 'DisplayName', names{k});
    plot(ax, D(k).fx(i1, s), D(k).fy(i1, s), 'o', 'Color', col{k}, 'MarkerFaceColor', col{k}, 'HandleVisibility', 'off');
    j = max(1, i1-5);  hd = atan2(D(k).fy(i1, s)-D(k).fy(j, s), D(k).fx(i1, s)-D(k).fx(j, s));   % heading at the stop
    quiver(ax, D(k).fx(i1, s), D(k).fy(i1, s), 1.1*cos(hd), 1.1*sin(hd), 0, 'Color', col{k}, 'LineWidth', 1.2, ...
           'MaxHeadSize', .15, 'HandleVisibility', 'off');
end
plot(ax, bx, by, 'p', 'MarkerSize', 13, 'MarkerFaceColor', [.85 .33 .1], 'Color', 'k', 'DisplayName', 'beacon');
plot(ax, 0, 0, 's', 'MarkerSize', 7, 'Color', 'k', 'MarkerFaceColor', 'k', 'HandleVisibility', 'off');
xlabel(ax, 'x [m]');  ylabel(ax, 'y [m]');
title(ax, sprintf('(a) paths, seed %d (\\beta_0 = %+.0f\\circ); \\bullet = stop', seeds(s), rad2deg(D(3).beta(1, s))));
legend(ax, 'Location', 'southoutside', 'NumColumns', 3, 'FontSize', 8);
xlim(ax, [-0.1, bx + 0.3]);  ylim(ax, by + [-1 1]*0.9);
text(ax, 0.02, 0.04, 'arrows: heading at the stop', 'Units', 'normalized', 'FontSize', 8, 'Color', [.3 .3 .3]);

% (b) bearing magnitude: simulation (mean +- sd) and LTV model prediction (dashed)
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = 1:3
    B = abs(rad2deg(D(k).beta));  band(ax, t, B, col{k}, .15 - .08*(k == 1));
    h(k) = plot(ax, t, mean(B, 2), '-', 'Color', col{k}, 'LineWidth', 1.6, 'DisplayName', names{k});
    plot(ax, t, mean(abs(rad2deg(D(k).bmod)), 2, 'omitnan'), '--', 'Color', col{k}, 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
plot(ax, nan, nan, 'k--', 'DisplayName', 'LTV model, no delay');
xlim(ax, [0 tmax]);  ylim(ax, [0 inf]);  xlabel(ax, 'time [s]');  ylabel(ax, '|\beta| [deg]  (mean \pm sd)');
title(ax, '(b) bearing: \beta'' = (a - g k_\beta)\beta');
legend(ax, 'Location', 'northwest', 'FontSize', 8);

% (c) range
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
patch(ax, [0 tmax tmax 0], P.rs + P.tol*[-1 -1 1 1], [.93 .93 .93], 'EdgeColor', 'none', 'HandleVisibility', 'off');
yline(ax, P.rs, ':', 'stand-off', 'Color', [.4 .4 .4], 'HandleVisibility', 'off', 'LabelHorizontalAlignment', 'left');
yline(ax, P.clr, '--', 'clearance', 'Color', [.6 0 0], 'HandleVisibility', 'off', 'LabelHorizontalAlignment', 'left');
for k = 1:3
    band(ax, t, D(k).rho, col{k});
    plot(ax, t, mean(D(k).rho, 2), '-', 'Color', col{k}, 'LineWidth', 1.6, 'DisplayName', names{k});
end
xlim(ax, [0 tmax]);  ylim(ax, [0 2]);  xlabel(ax, 'time [s]');  ylabel(ax, 'true range \rho [m]');
title(ax, '(c) range, mean \pm sd (open loop: timed drive, no sensing)');  legend(ax, 'Location', 'northeast', 'FontSize', 8);

% (d) control effort: yaw rate
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = 2:3
    W = rad2deg(D(k).omega);  if k == 3, band(ax, t, W, col{k}); end
    plot(ax, t, mean(W, 2), '-', 'Color', col{k}, 'LineWidth', 1.6, 'DisplayName', ...
         sprintf('%s, \\int\\omega^2dt = %.3f', names{k}, M.effort_int_omega2(k)));
end
yline(ax, 0, 'k-', 'DisplayName', names{1});
xlim(ax, [0 tmax]);  xlabel(ax, 'time [s]');  ylabel(ax, '\omega_f [deg/s]');
title(ax, '(d) control input: yaw rate (mean; band: LQR \pm sd)');  legend(ax, 'Location', 'northeast', 'FontSize', 8);

% (e) gain schedule along the runs: k_beta(rho) for both laws and the open-loop pole a(rho)
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
edges = 0.95:0.05:1.9;  rc = edges(1:end-1) + 0.025;
for k = 1:3
    r = [];  a = [];
    for s = 1:nS
        i = D(k).i0(s):D(k).istop(s);  r = [r; D(k).rho(i, s)];  a = [a; D(k).v(i, s)./D(k).rho(i, s)]; %#ok<AGROW>
    end
    g = 1 + P.ell./r;
    switch laws{k}
        case 'open_loop', y = a;                                      lab = 'open-loop pole a = v/\rho';
        case 'place',     y = (a + P.lam)./g;                         lab = 'k_\beta pole placement';
        case 'lqi',       y = (a + sqrt(a.^2 + g.^2*P.lam^2))./g;     lab = 'k_\beta scheduled LQR';
    end
    [~, ~, bin] = histcounts(r, edges);  m = accumarray(bin(bin > 0), y(bin > 0), [numel(rc) 1], @mean, NaN);
    ls = '-';  if k == 1, ls = '--'; end
    plot(ax, rc, m, ls, 'Color', col{k}, 'LineWidth', 1.6, 'Marker', '.', 'MarkerSize', 10, 'DisplayName', lab);
end
set(ax, 'XDir', 'reverse');  xlim(ax, [0.95 1.9]);  xlabel(ax, '\rho [m]  (approach runs right to left)');
ylabel(ax, '[s^{-1}]');  title(ax, sprintf('(e) gain schedule along the runs, \\lambda_\\beta = %.2f s^{-1}', P.lam));
legend(ax, 'Location', 'west', 'FontSize', 8);

% (f) terminal state at the stop: range error vs bearing, every seed
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
patch(ax, 100*P.tol*[-1 1 1 -1], [-90 -90 90 90], [.93 .93 .93], 'EdgeColor', 'none', 'HandleVisibility', 'off');
mk = {'^', 's', 'o'};
for k = 1:3
    lab = sprintf('%s: %d/%d within \\pm%.0f cm', names{k}, sum(D(k).ok), nS, 100*P.tol);
    scatter(ax, 100*(D(k).rf - P.rs), D(k).bf, 28, col{k}, mk{k}, 'filled', 'MarkerFaceAlpha', .6, 'DisplayName', lab);
end
xline(ax, 0, ':', 'HandleVisibility', 'off');  yline(ax, 0, ':', 'HandleVisibility', 'off');
xlabel(ax, '\rho_{stop} - 1.0 m [cm]');  ylabel(ax, '\beta_{stop} [deg]');
title(ax, '(f) state at the stop (grey: range tolerance)');  legend(ax, 'Location', 'southoutside', 'FontSize', 8);
yl = max(15, ceil(max(abs([D.bf]))/5)*5 + 5);  ylim(ax, [-yl yl]);
xm = max(30, ceil(100*max(abs([D.rf] - P.rs))/10)*10 + 5);  xlim(ax, [-xm xm]);

out = fullfile(runDir, sprintf('t1_comparison_%s.png', strrep(lev, ' ', '_')));
exportgraphics(fig, out, 'Resolution', 200);
fprintf('wrote %s\n', out);
end

%% ======================================================================================================
function band(ax, t, Y, c, alpha)
% mean +- 1 sd across seeds (columns), light fill
if nargin < 5, alpha = .15; end
m = mean(Y, 2, 'omitnan');  s = std(Y, 0, 2, 'omitnan');
fill(ax, [t; flipud(t)], [m - s; flipud(m + s)], c, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
