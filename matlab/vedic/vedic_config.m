function cfg = vedic_config()
% VEDIC_CONFIG  Return default VEDIC algorithm configuration struct.
%
% Matches Python VEDICConfig in src/vedic/config.py exactly.
% All tunable parameters for the VEDIC intercept algorithm.
%
% Usage:
%   cfg = vedic_config();
%   cfg.max_speed = 25;  % override

    % ── Airframe limits ──
    cfg.max_speed = 20.0;             % m/s
    cfg.max_climb_rate = 8.0;         % m/s
    cfg.pursuit_speed = 15.0;         % m/s
    cfg.search_yaw_rate = deg2rad(60);% rad/s

    % ── VEDIC Algorithm Parameters ──
    cfg.lead_fraction = 0.8;          % Lead prediction fraction (0-1)
    cfg.corridor_bias = 0.15;         % Escape route bias
    cfg.accel_smooth_tau = 0.3;       % Target accel estimator tau (s)
    cfg.turn_smooth_tau = 0.4;        % Target turn rate estimator tau (s)
    cfg.tti_iterations = 2;           % Iterative TTI refinement steps
    cfg.altitude_gain = 2.5;          % Altitude error -> climb rate gain

    % ── Altitude Safety ──
    cfg.min_altitude = 5.0;           % Minimum safe altitude AGL (m)
    cfg.tactical_altitude = 20.0;     % Tactical cruise altitude (m)

    % ── Sensor Parameters ──
    cfg.sensor_range = 200.0;         % Max detection range (m)
    cfg.sensor_noise_pos = 2.0;       % Position noise std (m)
    cfg.sensor_noise_vel = 1.0;       % Velocity noise std (m/s)
    cfg.p_close = 0.99;              % Detection probability at 0m
    cfg.p_far = 0.70;                % Detection probability at max range

    % ── Engagement ──
    cfg.kill_radius = 10.0;           % Intercept trigger distance (m)

    % ── Simulation ──
    cfg.dt = 0.05;                    % Time step (s)
    cfg.max_time = 90;                % Max sim duration (s)
    cfg.response_time = 0.10;         % First-order lag tau (s)
    cfg.drag = 0.02;                  % Aerodynamic drag
    cfg.geofence_radius = 500;        % Geofence (m)
    cfg.target_lost_timeout = 1.0;    % Seconds before search revert
    cfg.persistence_frames = 2;       % Detections for confirmed track

    % ── Initial conditions ──
    cfg.blue_start = [0; 0; 0];       % Blue start position (NED)
    cfg.red_start = [80; 30; -20];    % Red start position (NED)
    cfg.red_speed = 6;                % Target speed (m/s)
    cfg.pattern_radius = 40;          % Target pattern radius (m)
end
