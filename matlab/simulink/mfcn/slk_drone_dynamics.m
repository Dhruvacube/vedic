function [pos_out, vel_out, yaw_out, altitude_out, speed_out] = slk_drone_dynamics(cmd_vn, cmd_ve, cmd_vd, yaw_rate_cmd, fsm_mode)
% SLK_DRONE_DYNAMICS  Wrapper for MATLAB Function block.
%   Runs interpreted (called via coder.extrinsic). Wraps simple_dynamics.m.

    persistent blue cfg_d dt_val
    if isempty(blue)
        slk_setup_paths();
        cfg_d = evalin('base', 'cfg');
        dt_val = evalin('base', 'dt');
        blue.pos = cfg_d.blue_start;
        blue.vel = zeros(3,1);
        blue.yaw = 0;
        blue.yaw_rate = 0;
        blue.altitude = 0;
        blue.speed = 0;
    end

    % Handle search yaw
    if fsm_mode == 3  % SEARCH
        blue.yaw = blue.yaw + cfg_d.search_yaw_rate * dt_val;
        blue.yaw = mod(blue.yaw + pi, 2*pi) - pi;
    end

    blue = simple_dynamics(blue, cmd_vn, cmd_ve, cmd_vd, dt_val, cfg_d);

    pos_out      = blue.pos;
    vel_out      = blue.vel;
    yaw_out      = blue.yaw;
    altitude_out = -blue.pos(3);
    speed_out    = blue.speed;
end
