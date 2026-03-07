function [cmd, state] = vedic_compute(blue_pos, blue_vel, blue_yaw, ...
    target_pos, target_vel, dt, fsm_mode, cfg, state)
% VEDIC_COMPUTE  VEDIC intercept controller — central guidance law.
%
% Velocity-driven Exponential Domain Intercept Controller.
% Outputs inertial-frame [vN, vE, vD] velocity commands.
%
% Inputs:
%   blue_pos    - [3x1] Blue drone position (NED)
%   blue_vel    - [3x1] Blue drone velocity (NED)
%   blue_yaw    - Blue heading (rad)
%   target_pos  - [3x1] Target position (NED)
%   target_vel  - [3x1] Target velocity (NED)
%   dt          - Time step (s)
%   fsm_mode    - FSM state string: 'takeoff','search','track','engage',...
%   cfg         - Config from vedic_config()
%   state       - Internal state struct (pass [] on first call)
%
% Outputs:
%   cmd         - struct with .vn, .ve, .vd, .yaw_rate, .mode, .tti
%   state       - Updated internal state (pass back next call)

    EPS = 1e-6;
    g = 9.81;

    % Initialize state on first call
    if isempty(state)
        state.prev_target_vel = [];
        state.accel_est = zeros(3,1);
        state.turn_rate_est = 0;
        state.intercept_point = [];
        state.tti = inf;
        state.energy_ratio = 1;
    end

    cmd.vn = 0; cmd.ve = 0; cmd.vd = 0;
    cmd.yaw_rate = 0; cmd.mode = fsm_mode;
    cmd.tti = inf; cmd.energy_ratio = 1;
    cmd.intercept_point = [];

    % ── Non-engagement states ──
    switch fsm_mode
        case {'idle', 'complete'}
            return;

        case 'takeoff'
            cmd.vd = -3.0;  % Climb (NED: neg = up)
            return;

        case 'search'
            cmd.vn = cfg.pursuit_speed * 0.5 * cos(blue_yaw);
            cmd.ve = cfg.pursuit_speed * 0.5 * sin(blue_yaw);
            % Maintain tactical altitude
            alt_err = -cfg.tactical_altitude - blue_pos(3);
            cmd.vd = max(-cfg.max_climb_rate, min(cfg.max_climb_rate, ...
                         alt_err * cfg.altitude_gain));
            cmd.yaw_rate = cfg.search_yaw_rate;
            return;

        case 'rtl'
            return;
    end

    % ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    %  VEDIC CORE: TRACK / ENGAGE
    % ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    % 1. Target motion model — acceleration estimator
    if ~isempty(state.prev_target_vel) && dt > EPS
        raw_accel = (target_vel - state.prev_target_vel) / dt;
        a = min(1.0, dt / cfg.accel_smooth_tau);
        state.accel_est = state.accel_est * (1-a) + raw_accel * a;

        ph = atan2(state.prev_target_vel(2), state.prev_target_vel(1) + EPS);
        ch = atan2(target_vel(2), target_vel(1) + EPS);
        hr = wrap_angle(ch - ph) / dt;
        at = min(1.0, dt / cfg.turn_smooth_tau);
        state.turn_rate_est = state.turn_rate_est * (1-at) + hr * at;
    end
    state.prev_target_vel = target_vel;

    % 2. Geometry
    rel = target_pos - blue_pos;
    rng = norm(rel);
    if rng < EPS, return; end

    % 3. Energy-state ratio
    blue_speed = norm(blue_vel);
    target_speed = norm(target_vel);
    E_blue = blue_speed^2 + 2 * g * max(-blue_pos(3), 0);
    E_target = target_speed^2 + 2 * g * max(-target_pos(3), 0);
    state.energy_ratio = E_blue / max(E_target, EPS);
    cmd.energy_ratio = state.energy_ratio;

    % 4. Predicted intercept point (iterative refinement)
    tti = rng / max(cfg.max_speed, 1);

    for iter = 1:cfg.tti_iterations
        pred = target_pos ...
             + target_vel * tti * cfg.lead_fraction ...
             + 0.5 * state.accel_est * tti^2;
        new_rng = norm(pred - blue_pos);
        tti = 0.5 * tti + 0.5 * (new_rng / max(cfg.max_speed, 1));
    end

    % 5. Corridor denial
    if abs(state.turn_rate_est) > 0.1 && target_speed > 0.5
        th = atan2(target_vel(2), target_vel(1) + EPS);
        td = sign(state.turn_rate_est);
        escape = [-sin(th)*td; cos(th)*td; 0];
        pred(1:2) = pred(1:2) + escape(1:2) * ...
                    cfg.corridor_bias * target_speed * tti;
    end

    state.intercept_point = pred;
    state.tti = tti;
    cmd.intercept_point = pred;
    cmd.tti = tti;

    % 6. Velocity command — pure pursuit at max speed
    to_intercept = pred - blue_pos;
    dist = norm(to_intercept);
    if dist < EPS, return; end

    direction = to_intercept / dist;
    vel_cmd = direction * cfg.max_speed;

    % ── ALTITUDE CONTROL WITH SAFETY FLOOR ──
    desired_d = pred(3);
    min_alt_d = -cfg.min_altitude;
    if desired_d > min_alt_d
        desired_d = min_alt_d;
    end

    if -blue_pos(3) < cfg.min_altitude
        cmd.vd = -cfg.max_climb_rate;  % Emergency climb
    else
        alt_err = desired_d - blue_pos(3);
        cmd.vd = max(-cfg.max_climb_rate, ...
                 min(cfg.max_climb_rate, alt_err * cfg.altitude_gain));
    end

    % Horizontal speed clamp
    h_speed = norm(vel_cmd(1:2));
    if h_speed > cfg.max_speed
        vel_cmd(1:2) = vel_cmd(1:2) * cfg.max_speed / h_speed;
    end

    cmd.vn = vel_cmd(1);
    cmd.ve = vel_cmd(2);
    cmd.yaw_rate = 0;  % Zero yaw during engagement
end
