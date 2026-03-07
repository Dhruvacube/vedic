function [red_pos, red_vel] = slk_target_trajectory(t)
% SLK_TARGET_TRAJECTORY  Wrapper for MATLAB Function block.
%   Runs interpreted (called via coder.extrinsic). Handles all workspace
%   access and calls target_update.m.

    persistent params pat dt_val
    if isempty(params)
        slk_setup_paths();
        cfg = evalin('base', 'cfg');
        params.center   = cfg.red_start(1:2);
        params.start_pos = cfg.red_start;
        params.speed    = cfg.red_speed;
        params.radius   = cfg.pattern_radius;
        params.altitude = cfg.tactical_altitude;
        params.rng_direction = rand * 2 * pi;

        pat_id = evalin('base', 'pattern_id');
        patterns = {'figure8','circle','straight','evasive','random'};
        pat = patterns{pat_id};
        dt_val = evalin('base', 'dt');
    end

    [red_pos, red_vel] = target_update(t, dt_val, pat, params);
end
