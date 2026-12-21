function S = exo_check_stops(regions, speed, ramp, t_end, verbose)
%EXO_CHECK_STOPS Standing time in each stop of the walk schedule (belt speed command at 0).
%   S = exo_check_stops(regions, treadmillSpeed, speed_ramp, simulation_time)
%   S = exo_check_stops(..., verbose)          verbose (true): print the times
%   The Walk Schedule of exo_df walks in each window [start end) of regions (s,
%   rows may overlap, any order), and the Rate Limiter ramps the belt command at
%   speed_ramp (m/s^2), so the command reaches 0 t_ramp = treadmillSpeed/
%   speed_ramp after a window ends. The walk flag enable_manual = (command >
%   walk_speed_eps) (README section 3 of gait_phase_variable) is 0 only while
%   the command is (about) 0, and the load changes go there (math 2026-12-02).
%   Called by init.m, which is also the model's InitFcn, so it runs at every
%   model update and build.
%   S.windows: the windows sorted and merged (touching or overlapping rows)
%   S.t_ramp:  treadmillSpeed/speed_ramp (s)
%   S.t_stand: per stop, the time with the belt command at 0 (s): the next
%              window's start minus (end + t_ramp); the last entry is
%              simulation_time minus (last end + t_ramp)
%   Error init:stops if a stop between two windows has none: the belt never
%   stops there, enable_manual stays 1, and no load change can happen.
%   Warning init:lastStop if the run ends before the belt command reaches 0.
if nargin < 5, verbose = true; end
if isempty(regions) || size(regions, 2) ~= 2 || any(regions(:, 2) <= regions(:, 1))
    error('init:stops', 'regions must be an N x 2 table of walking windows [start end] (s), end > start.');
end
if ~(isscalar(speed) && speed > 0 && isscalar(ramp) && ramp > 0)
    error('init:stops', 'treadmillSpeed and speed_ramp must be positive scalars.');
end
r = sortrows(regions);
w = r(1, :);
for i = 2:size(r, 1)
    if r(i, 1) <= w(end, 2)
        w(end, 2) = max(w(end, 2), r(i, 2));
    else
        w(end + 1, :) = r(i, :); %#ok<AGROW>
    end
end
t_ramp = speed/ramp;
t_stand = [w(2:end, 1) - w(1:end-1, 2); t_end - w(end, 2)] - t_ramp;
S = struct('windows', w, 't_ramp', t_ramp, 't_stand', t_stand);
nw = size(w, 1);
if verbose
    fprintf('exo_check_stops: %d walking window(s); the belt command ramps down in %.2f s\n', nw, t_ramp);
    for i = 1:nw
        if i < nw
            fprintf('  stop %d (%.1f-%.1f s): belt command 0 for %.2f s\n', i, w(i, 2), w(i + 1, 1), ...
                    max(t_stand(i), 0));
        else
            fprintf('  after the last window (%.1f-%.1f s): belt command 0 for %.2f s\n', w(i, 2), t_end, ...
                    max(t_stand(i), 0));
        end
    end
end
bad = find(t_stand(1:end-1) <= 0, 1);
if ~isempty(bad)
    error('init:stops', ['Stop %d (%.1f-%.1f s) is shorter than the %.2f s ramp: the belt command never ' ...
        'reaches 0, so enable_manual stays 1 and no load change can happen there. Lengthen the stop or ' ...
        'raise speed_ramp.'], bad, w(bad, 2), w(bad + 1, 1), t_ramp);
end
if t_stand(end) <= 0
    warning('init:lastStop', ['The run ends %.2f s after the last window, before the belt command ' ...
        'reaches 0 (%.2f s ramp).'], t_end - w(end, 2), t_ramp);
end
end
