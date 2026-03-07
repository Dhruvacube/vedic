function blue = simple_dynamics(blue, cmd_vn, cmd_ve, cmd_vd, dt, cfg)
% SIMPLE_DYNAMICS  Simplified 3DOF drone dynamics (matches Python DroneDynamics).
%
% Models a quadrotor as a point mass with velocity control.
% Includes first-order lag, drag, speed limits, altitude floor.
%
% Inputs:
%   blue    - struct: .pos, .vel, .yaw, .yaw_rate
%   cmd_vn  - North velocity command (m/s, inertial)
%   cmd_ve  - East velocity command (m/s, inertial)
%   cmd_vd  - Down velocity command (m/s, inertial, neg=climb)
%   dt      - Time step (s)
%   cfg     - Config from vedic_config()
%
% Outputs:
%   blue    - Updated state

    % Clamp commands
    cmd_vn = max(-cfg.max_speed, min(cfg.max_speed, cmd_vn));
    cmd_ve = max(-cfg.max_speed, min(cfg.max_speed, cmd_ve));
    cmd_vd = max(-cfg.max_climb_rate, min(cfg.max_climb_rate, cmd_vd));

    % VEDIC outputs inertial commands directly
    cmd_inertial = [cmd_vn; cmd_ve; cmd_vd];

    % First-order lag (models flight controller response)
    alpha = dt / (cfg.response_time + dt);
    blue.vel = blue.vel * (1 - alpha) + cmd_inertial * alpha;

    % Drag
    blue.vel = blue.vel * (1 - cfg.drag * dt);

    % Speed limits
    h_speed = norm(blue.vel(1:2));
    if h_speed > cfg.max_speed
        blue.vel(1:2) = blue.vel(1:2) * cfg.max_speed / h_speed;
    end
    blue.vel(3) = max(-cfg.max_climb_rate, min(cfg.max_climb_rate, blue.vel(3)));

    % Position update
    blue.pos = blue.pos + blue.vel * dt;

    % Altitude floor (5m AGL)
    current_alt = -blue.pos(3);
    if current_alt < cfg.min_altitude && blue.pos(3) < 0
        urgency = max(0, (cfg.min_altitude - current_alt) / cfg.min_altitude);
        blue.vel(3) = min(blue.vel(3), -cfg.max_climb_rate * urgency);
    end

    % Ground constraint
    if blue.pos(3) > 0
        blue.pos(3) = 0;
        blue.vel(3) = min(0, blue.vel(3));
    end

    % Update telemetry
    blue.altitude = -blue.pos(3);
    blue.speed = norm(blue.vel);
end
