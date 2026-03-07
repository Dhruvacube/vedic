%% VEDIC_SIMULINK_INIT  Workspace initialization for VEDIC Simulink models.
%
% Run this script BEFORE opening/simulating either:
%   - vedic_dogfight_mfcn.slx  (Version A: MATLAB Function blocks)
%   - vedic_dogfight.slx       (Version B: pure Simulink blocks)
%
% Sets all VEDIC config parameters, initial conditions, and simulation
% parameters in the base workspace.
%
% Usage:
%   vedic_simulink_init          % default (figure8)
%   pattern = 'evasive'; vedic_simulink_init  % set pattern first

    %% ── Add paths ──
    script_dir = fileparts(mfilename('fullpath'));
    matlab_dir = fullfile(script_dir, '..');   % matlab/ root
    addpath(fullfile(matlab_dir, 'vedic'));
    addpath(fullfile(matlab_dir, 'dynamics'));
    addpath(script_dir);  % Ensure simulink/ is on path

    %% ── Load VEDIC configuration ──
    cfg = vedic_config();

    %% ── Target pattern selection ──
    % Set 'pattern' variable before running this script to override.
    if ~exist('pattern', 'var')
        pattern = 'figure8';
    end
    fprintf('VEDIC Simulink Init: pattern = %s\n', pattern);

    %% ── Simulation parameters ──
    T_sim   = cfg.max_time;       % Total simulation time (s)
    dt      = cfg.dt;             % Fixed-step size (s)

    %% ── VEDIC Algorithm Parameters ──
    max_speed         = cfg.max_speed;
    max_climb_rate    = cfg.max_climb_rate;
    pursuit_speed     = cfg.pursuit_speed;
    search_yaw_rate   = cfg.search_yaw_rate;
    lead_fraction     = cfg.lead_fraction;
    corridor_bias     = cfg.corridor_bias;
    accel_smooth_tau  = cfg.accel_smooth_tau;
    turn_smooth_tau   = cfg.turn_smooth_tau;
    tti_iterations    = cfg.tti_iterations;
    altitude_gain     = cfg.altitude_gain;
    min_altitude      = cfg.min_altitude;
    tactical_altitude = cfg.tactical_altitude;

    %% ── Sensor Parameters ──
    sensor_range     = cfg.sensor_range;
    sensor_noise_pos = cfg.sensor_noise_pos;
    sensor_noise_vel = cfg.sensor_noise_vel;
    p_close          = cfg.p_close;
    p_far            = cfg.p_far;

    %% ── Engagement ──
    kill_radius      = cfg.kill_radius;

    %% ── Dynamics Parameters ──
    response_time    = cfg.response_time;
    drag             = cfg.drag;
    geofence_radius  = cfg.geofence_radius;

    %% ── FSM Parameters ──
    target_lost_timeout  = cfg.target_lost_timeout;
    persistence_frames   = cfg.persistence_frames;

    %% ── Initial Conditions ──
    blue_start  = cfg.blue_start(:)';   % [N, E, D] row vector
    red_start   = cfg.red_start(:)';
    red_speed   = cfg.red_speed;
    pattern_radius = cfg.pattern_radius;

    % Blue drone initial state
    blue_pos_0  = cfg.blue_start;       % [3x1] column
    blue_vel_0  = zeros(3,1);
    blue_yaw_0  = 0;

    % Red drone pattern center (NE only)
    red_center  = cfg.red_start(1:2);

    %% ── Pattern selection as integer for Simulink Multiport Switch ──
    % 1=figure8, 2=circle, 3=straight, 4=evasive, 5=random
    switch pattern
        case 'figure8',  pattern_id = 1;
        case 'circle',   pattern_id = 2;
        case 'straight', pattern_id = 3;
        case 'evasive',  pattern_id = 4;
        case 'random',   pattern_id = 5;
        otherwise,       pattern_id = 1;
    end
    rng_direction = rand * 2 * pi;  % For random pattern

    %% ── Gravity ──
    g = 9.81;

    fprintf('VEDIC Simulink Init: complete. T_sim=%.0fs, dt=%.3fs\n', T_sim, dt);
    fprintf('  Blue start: [%.0f, %.0f, %.0f] m\n', blue_start);
    fprintf('  Red  start: [%.0f, %.0f, %.0f] m, speed=%.1f m/s\n', red_start, red_speed);
