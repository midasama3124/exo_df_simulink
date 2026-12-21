function T = exo_test_check_stops(opts)
%EXO_TEST_CHECK_STOPS Offline check of exo_check_stops and the walk-flag timing (MATLAB only).
%   T = exo_test_check_stops()
%   T = exo_test_check_stops(opts)
%   No Simulink model is built or opened, and nothing touches hardware. The
%   speed chain of exo_df is emulated at 1 kHz: the walk schedule of
%   opts.regions times treadmillSpeed, then the Rate Limiter (+-speed_ramp: the
%   command moves at most speed_ramp*dt per sample, and takes the input value
%   when it is closer than that, as the block does at a fixed 1 ms step), then
%   the walk flag enable_manual = double(v_cmd > walk_speed_eps) (README
%   section 3 of gait_phase_variable). The real blocks are checked in the model
%   with the model integration (change 10). Checks:
%     * one enable_manual = 1 period per window: it turns 1 within 20 ms of the
%       window start, and 0 at (treadmillSpeed - walk_speed_eps)/speed_ramp
%       after the window end (+-2 ms);
%     * v_cmd is exactly 0, and enable_manual 0, from the end of each ramp down
%       to the next window;
%     * the standing times of exo_check_stops equal the emulated time with
%       v_cmd = 0 (+-2 ms);
%     * exo_check_stops: error init:stops for a stop shorter than the ramp and
%       for a bad table, windows sorted and merged, warning init:lastStop when
%       the run ends before the belt stops (printed, expected).
%   opts.regions ([5 25; 40 60] s): walking windows. The first starts at 5 s, as
%     in exo_df, where the command is 0 until the StartSystem switch.
%   opts.speed (0.8 m/s), opts.ramp (0.1 m/s^2), opts.eps (1e-3 m/s), opts.T (75 s)
%   T.pass: all of the above.
if nargin < 1, opts = struct(); end
dflt = struct('regions', [5 25; 40 60], 'speed', 0.8, 'ramp', 0.1, 'eps', 1e-3, 'T', 75);
fn = fieldnames(dflt);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}), opts.(fn{i}) = dflt.(fn{i}); end
end
dt = 0.001;
t = (0:round(opts.T/dt))'*dt;
n = numel(t);

% ------------------------------------------------------------ emulated speed chain and flag
u = zeros(n, 1);
for i = 1:size(opts.regions, 1)
    u(t >= opts.regions(i, 1) & t < opts.regions(i, 2)) = opts.speed;
end
v = zeros(n, 1);
v(1) = u(1);
du = opts.ramp*dt;
for k = 2:n
    d = u(k) - v(k - 1);
    if d > du
        v(k) = v(k - 1) + du;
    elseif d < -du
        v(k) = v(k - 1) - du;
    else
        v(k) = u(k);
    end
end
en = double(v > opts.eps);

% ------------------------------------------------------------ the flag against exo_check_stops
S = exo_check_stops(opts.regions, opts.speed, opts.ramp, opts.T, false);
w = S.windows;
nw = size(w, 1);
r = local_runs(en > 0);
T = struct('n', n, 'n_on', size(r, 1), 'rise', [], 'fall', []);
T.rise_ok = false;  T.fall_ok = false;
t_fall = (opts.speed - opts.eps)/opts.ramp;
if T.n_on == nw
    T.rise = t(r(:, 1)) - w(:, 1);
    T.fall = t(min(r(:, 2) + 1, n)) - w(:, 2);
    T.rise_ok = all(T.rise > 0 & T.rise <= 0.02);
    T.fall_ok = all(abs(T.fall - t_fall) <= 0.002);
end
T.stop_zero = true;
T.stand_sim = zeros(nw, 1);
for i = 1:nw
    if i < nw, t_next = w(i + 1, 1); else, t_next = t(end) + dt; end
    k = t >= w(i, 2) + S.t_ramp + 0.002 & t < t_next;
    T.stop_zero = T.stop_zero && any(k) && all(v(k) == 0) && all(en(k) == 0);
    T.stand_sim(i) = nnz(v(t >= w(i, 2) & t < t_next) == 0)*dt;
end
T.stand = S.t_stand;
T.stand_ok = all(abs(T.stand_sim - S.t_stand) <= 0.002);

% ------------------------------------------------------------ exo_check_stops cases
try
    exo_check_stops([0 20; 25 45], 0.8, 0.1, 60, false);
    T.err_short = false;
catch e
    T.err_short = strcmp(e.identifier, 'init:stops');
end
try
    exo_check_stops([0 20; 35 30], 0.8, 0.1, 60, false);
    T.err_table = false;
catch e
    T.err_table = strcmp(e.identifier, 'init:stops');
end
S2 = exo_check_stops([50 70; 0 20; 10 30], 0.8, 0.1, 90, false);
T.merge_ok = isequal(S2.windows, [0 30; 50 70]) && max(abs(S2.t_stand - [12; 12])) < 1e-9;
fprintf('exo_test_check_stops: expected warning init:lastStop next\n');
lastwarn('');
exo_check_stops([0 20; 35 55], 0.8, 0.1, 60, false);
[~, wid] = lastwarn;
T.warn_last = strcmp(wid, 'init:lastStop');

T.pass = T.n_on == nw && T.rise_ok && T.fall_ok && T.stop_zero && T.stand_ok && T.err_short && ...
         T.err_table && T.merge_ok && T.warn_last;
fprintf(['exo_test_check_stops: %d samples (%.0f s), windows %s s, %.2f m/s, ramp %.2f m/s^2, eps %g m/s ' ...
         '(Rate Limiter emulated)\n' ...
         '  periods %d (windows %d); on after %s s; off after %s s (expected %.3f)\n' ...
         '  v_cmd = 0 and enable_manual = 0 to the next window %d; standing %s s (emulated %s)\n' ...
         '  exo_check_stops: short stop -> init:stops %d, bad table -> init:stops %d, merged windows %d, ' ...
         'init:lastStop %d\n  %s\n'], ...
         n, t(end), mat2str(opts.regions), opts.speed, opts.ramp, opts.eps, ...
         T.n_on, nw, mat2str(T.rise', 4), mat2str(T.fall', 6), t_fall, ...
         T.stop_zero, mat2str(S.t_stand', 4), mat2str(T.stand_sim', 4), T.err_short, T.err_table, ...
         T.merge_ok, T.warn_last, local_if(T.pass, 'PASS', 'FAIL'));
end

function r = local_runs(m)
d = diff([0; m(:); 0]);
r = [find(d == 1), find(d == -1) - 1];
end

function s = local_if(c, a, b)
if c, s = a; else, s = b; end
end
