function [results, log] = sim_core(pattern, cfg)
% SIM_CORE  Core simulation engine shared by all modes (terminal, 2D, 3D).
%
% Runs the OODA loop with VEDIC algorithm, omnidirectional sensor,
% FSM, and simple dynamics. Returns results and telemetry log.
%
% Inputs:
%   pattern - Target flight pattern string
%   cfg     - Config from vedic_config()
%
% Outputs:
%   results - struct: .intercept, .intercept_time, .min_range, .transitions, .pattern
%   log     - struct with telemetry arrays

    % Add subdirectories to path
    script_dir = fileparts(mfilename('fullpath'));
    addpath(fullfile(script_dir, 'vedic'));
    addpath(fullfile(script_dir, 'dynamics'));

    N_steps = ceil(cfg.max_time / cfg.dt);

    % ── Initialize Blue drone ──
    blue.pos = cfg.blue_start;
    blue.vel = zeros(3,1);
    blue.yaw = 0;
    blue.yaw_rate = 0;
    blue.home = cfg.blue_start;
    blue.altitude = 0;
    blue.speed = 0;

    % ── Initialize Red drone ──
    red_params.center = cfg.red_start(1:2);
    red_params.start_pos = cfg.red_start;
    red_params.speed = cfg.red_speed;
    red_params.radius = cfg.pattern_radius;
    red_params.altitude = cfg.tactical_altitude;
    red_params.rng_direction = rand * 2 * pi;

    % ── Subsystem states ──
    vedic_state = [];
    sensor_state = [];
    fsm = [];

    % ── Logging ──
    log.time = zeros(N_steps, 1);
    log.blue_pos = zeros(N_steps, 3);
    log.red_pos = zeros(N_steps, 3);
    log.blue_vel = zeros(N_steps, 3);
    log.state = zeros(N_steps, 1);
    log.range = zeros(N_steps, 1);
    log.detection = false(N_steps, 1);
    log.cmd_vx = zeros(N_steps, 1);
    log.cmd_vz = zeros(N_steps, 1);

    % Results
    intercept_achieved = false;
    intercept_time = NaN;
    min_range = inf;
    min_range_time = 0;

    %% ════════════════════════════════════
    %  MAIN SIMULATION LOOP (OODA)
    %  ════════════════════════════════════
    step = 0;
    for t = 0:cfg.dt:cfg.max_time
        step = step + 1;
        if step > N_steps, break; end

        % ── Update Red drone ──
        [red_pos, red_vel] = target_update(t, cfg.dt, pattern, red_params);

        % ── OBSERVE: Omnidirectional Sensor ──
        [det, sensor_state] = omni_sensor(blue.pos, red_pos, red_vel, ...
            cfg.dt, cfg, sensor_state);

        % ── DECIDE: FSM ──
        true_range = norm(blue.pos - red_pos);
        fsm_data.altitude = -blue.pos(3);
        fsm_data.target_visible = det.detected;
        fsm_data.target_range = true_range;
        fsm_data.distance_from_home = norm(blue.pos(1:2) - blue.home(1:2));
        fsm_data.arm_command = true;

        [fsm, action] = fsm_update(fsm, cfg.dt, fsm_data, cfg);

        % ── ACT: VEDIC Algorithm ──
        if det.detected
            tgt_pos = det.target_pos;
            tgt_vel = det.target_vel;
        else
            tgt_pos = red_pos;
            tgt_vel = red_vel;
        end

        [cmd, vedic_state] = vedic_compute(blue.pos, blue.vel, blue.yaw, ...
            tgt_pos, tgt_vel, cfg.dt, action.mode, cfg, vedic_state);

        % Handle search yaw
        if strcmp(action.mode, 'search')
            blue.yaw = blue.yaw + cfg.search_yaw_rate * cfg.dt;
            blue.yaw = wrap_angle(blue.yaw);
        end

        % ── Apply Dynamics ──
        blue = simple_dynamics(blue, cmd.vn, cmd.ve, cmd.vd, cfg.dt, cfg);

        % ── Intercept Check ──
        if true_range < min_range
            min_range = true_range;
            min_range_time = t;
        end
        if true_range < cfg.kill_radius && ~intercept_achieved
            intercept_achieved = true;
            intercept_time = t;
        end

        % ── Log ──
        log.time(step) = t;
        log.blue_pos(step,:) = blue.pos';
        log.red_pos(step,:) = red_pos';
        log.blue_vel(step,:) = blue.vel';
        log.state(step) = fsm.state;
        log.range(step) = true_range;
        log.detection(step) = det.detected;
        log.cmd_vx(step) = cmd.vn;
        log.cmd_vz(step) = cmd.vd;

        if fsm.state == 7, break; end  % COMPLETE
    end

    % Trim
    step = min(step, N_steps);
    log.time = log.time(1:step);
    log.blue_pos = log.blue_pos(1:step,:);
    log.red_pos = log.red_pos(1:step,:);
    log.blue_vel = log.blue_vel(1:step,:);
    log.state = log.state(1:step);
    log.range = log.range(1:step);
    log.detection = log.detection(1:step);
    log.cmd_vx = log.cmd_vx(1:step);
    log.cmd_vz = log.cmd_vz(1:step);

    % Results
    results.intercept = intercept_achieved;
    results.intercept_time = intercept_time;
    results.min_range = min_range;
    results.min_range_time = min_range_time;
    results.transitions = fsm.transitions;
    results.pattern = pattern;
    results.log = log;
end
