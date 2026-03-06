function vel_cmd = proportional_navigation(pursuer_pos, pursuer_vel, target_pos, target_vel, dt, N, pursuit_speed, max_accel)
% PROPORTIONAL_NAVIGATION  PN guidance law for drone intercept
%   a_cmd = N * V_c * lambda_dot
%
% Inputs:
%   pursuer_pos  - [3x1] pursuer position (NED)
%   pursuer_vel  - [3x1] pursuer velocity (NED)
%   target_pos   - [3x1] target position (NED)
%   target_vel   - [3x1] target velocity (NED)
%   dt           - time step (s)
%   N            - navigation constant (3-5 typical)
%   pursuit_speed - base forward speed (m/s)
%   max_accel    - maximum lateral acceleration (m/s^2)
%
% Output:
%   vel_cmd - [3x1] velocity command in NED frame
%
% Reference: Section 4.1.2 of the research document.

    if nargin < 6, N = 4.0; end
    if nargin < 7, pursuit_speed = 12.0; end
    if nargin < 8, max_accel = 8.0; end
    
    pursuer_pos = pursuer_pos(:);
    pursuer_vel = pursuer_vel(:);
    target_pos = target_pos(:);
    target_vel = target_vel(:);
    
    rel_pos = target_pos - pursuer_pos;
    rel_vel = target_vel - pursuer_vel;
    
    % LOS angle (azimuth)
    los_az = atan2(rel_pos(2), rel_pos(1));
    
    % LOS elevation  
    r_horiz = sqrt(rel_pos(1)^2 + rel_pos(2)^2);
    
    % LOS rate (azimuth): d/dt(atan2(ry, rx))
    rx = rel_pos(1); ry = rel_pos(2);
    vx = rel_vel(1); vy = rel_vel(2);
    r_horiz_sq = rx^2 + ry^2;
    
    if r_horiz_sq < 1e-6
        vel_cmd = zeros(3,1);
        return;
    end
    
    los_rate_az = (rx * vy - ry * vx) / r_horiz_sq;
    
    % LOS rate (elevation)
    rz = -rel_pos(3);  % Convert NED to up
    vz_rel = -rel_vel(3);
    r_sq = r_horiz_sq + rz^2;
    
    if r_sq < 1e-6
        los_rate_el = 0;
    else
        r_horiz_dot = (rx*vx + ry*vy) / max(r_horiz, 1e-6);
        los_rate_el = (r_horiz * vz_rel - rz * r_horiz_dot) / r_sq;
    end
    
    % Closing velocity
    rng = sqrt(r_sq);
    range_rate = dot(rel_pos, rel_vel) / max(rng, 1e-6);
    v_c = max(-range_rate, 1.0);
    
    % PN acceleration commands
    a_lateral = N * v_c * los_rate_az;
    a_vertical = N * v_c * los_rate_el;
    
    a_lateral = max(-max_accel, min(max_accel, a_lateral));
    a_vertical = max(-max_accel, min(max_accel, a_vertical));
    
    % Convert to velocity
    vx_cmd = pursuit_speed * cos(los_az) - a_lateral * sin(los_az) * dt;
    vy_cmd = pursuit_speed * sin(los_az) + a_lateral * cos(los_az) * dt;
    vz_cmd = -a_vertical * dt;  % NED
    
    % Range-based speed adjustment
    rng_3d = norm(rel_pos);
    if rng_3d < 10
        speed_factor = max(0.5, rng_3d / 10);
        vx_cmd = vx_cmd * speed_factor;
        vy_cmd = vy_cmd * speed_factor;
    end
    
    % Speed limiting
    speed = sqrt(vx_cmd^2 + vy_cmd^2 + vz_cmd^2);
    max_speed = pursuit_speed * 1.5;
    if speed > max_speed
        scale = max_speed / speed;
        vx_cmd = vx_cmd * scale;
        vy_cmd = vy_cmd * scale;
        vz_cmd = vz_cmd * scale;
    end
    
    vel_cmd = [vx_cmd; vy_cmd; vz_cmd];
end
