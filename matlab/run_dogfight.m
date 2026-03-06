%% AUTONOMOUS DRONE DOGFIGHT SIMULATION
% MATLAB implementation of the autonomous aerial engagement system.
% Based on: "Autonomous Aerial Engagement Systems: Technical PoC"
%
% Implements: Proportional Navigation guidance, Kalman filtering,
% Image-Based Visual Servoing, Finite State Machine, PID control.
%
% Usage: run_dogfight('figure8')  or  run_dogfight('circle')
%        run_dogfight('all')  for batch test

function results = run_dogfight(pattern)
    if nargin < 1, pattern = 'figure8'; end
    
    % Batch mode
    if strcmp(pattern, 'all')
        patterns = {'figure8', 'circle', 'random', 'straight', 'evasive'};
        fprintf('\n%s\n', repmat('=', 1, 55));
        fprintf('  BATCH AUTONOMOUS DRONE DOGFIGHT SIMULATION\n');
        fprintf('%s\n', repmat('=', 1, 55));
        hits = 0;
        for i = 1:length(patterns)
            r = run_single(patterns{i}, false);
            if r.intercept
                hits = hits + 1;
                fprintf('  %-12s HIT   t=%5.1fs  min_range=%.2fm\n', ...
                    patterns{i}, r.intercept_time, r.min_range);
            else
                fprintf('  %-12s MISS  min_range=%.2fm\n', ...
                    patterns{i}, r.min_range);
            end
        end
        fprintf('%s\n', repmat('=', 1, 55));
        fprintf('  Success Rate: %d/%d (%.0f%%)\n', hits, length(patterns), ...
            hits/length(patterns)*100);
        fprintf('%s\n', repmat('=', 1, 55));
        return;
    end
    
    results = run_single(pattern, true);
end


function results = run_single(pattern, do_plot)
    %% ====================================================================
    % CONFIGURATION
    % =====================================================================
    cfg.dt = 0.05;              % 20 Hz loop rate (Sec 2.1)
    cfg.max_time = 90;          % Max simulation time (s)
    cfg.blue_start = [0; 0; 0]; % Blue start position (NED, ground)
    cfg.red_start = [80; 30; -20]; % Red start position (NED)
    cfg.blue_max_speed = 20;    % m/s
    cfg.blue_max_climb = 8;     % m/s
    cfg.blue_max_yaw_rate = deg2rad(180); % rad/s
    cfg.response_time = 0.10;   % First-order lag time constant
    cfg.drag = 0.02;            % Aerodynamic drag
    cfg.tactical_alt = 20;      % Takeoff target altitude (m)
    cfg.red_speed = 6;          % Target speed (m/s)
    cfg.pattern_radius = 40;    % Target pattern radius (m)
    cfg.nav_constant = 5.0;     % PN navigation constant N
    cfg.pursuit_speed = 15;     % PN pursuit speed (m/s)
    cfg.max_accel = 15;         % Max lateral acceleration
    cfg.kill_radius = 5;        % Intercept trigger distance (m)
    cfg.search_yaw_rate = deg2rad(60); % Search scan rate
    cfg.target_lost_timeout = 1.0; % Seconds before reverting to search
    cfg.geofence_radius = 500;  % Geofence (m)
    cfg.persistence_frames = 2; % Consecutive detections to confirm
    
    %% ====================================================================
    % INITIALIZATION
    % =====================================================================
    N_steps = ceil(cfg.max_time / cfg.dt);
    
    % Blue drone state
    blue.pos = cfg.blue_start;
    blue.vel = zeros(3,1);
    blue.yaw = 0;
    blue.yaw_rate = 0;
    blue.home = cfg.blue_start;
    
    % Red drone (target) parameters
    red_params.center = cfg.red_start(1:2);
    red_params.start_pos = cfg.red_start;
    red_params.speed = cfg.red_speed;
    red_params.radius = cfg.pattern_radius;
    red_params.altitude = cfg.tactical_alt;
    red_params.rng_direction = rand * 2 * pi;
    
    % Subsystems
    kf = KalmanFilter3D(cfg.dt);
    pid_yaw = PIDController(2.5, 0.05, 0.4, -deg2rad(90), deg2rad(90), 10, 0.2);
    
    % FSM state: 1=IDLE, 2=TAKEOFF, 3=SEARCH, 4=TRACK, 5=ENGAGE, 6=RTL, 7=COMPLETE
    STATE_IDLE=1; STATE_TAKEOFF=2; STATE_SEARCH=3; STATE_TRACK=4;
    STATE_ENGAGE=5; STATE_RTL=6; STATE_COMPLETE=7;
    state_names = {'IDLE','TAKEOFF','SEARCH','TRACK','ENGAGE','RTL','COMPLETE'};
    
    fsm_state = STATE_TAKEOFF; % Force-start
    target_lost_timer = 0;
    detection_count = 0;
    engage_timer = 0;
    
    % Data logging
    log.time = zeros(N_steps, 1);
    log.blue_pos = zeros(N_steps, 3);
    log.red_pos = zeros(N_steps, 3);
    log.blue_vel = zeros(N_steps, 3);
    log.state = zeros(N_steps, 1);
    log.range = zeros(N_steps, 1);
    log.detection = false(N_steps, 1);
    log.cmd_vx = zeros(N_steps, 1);
    log.cmd_vz = zeros(N_steps, 1);
    log.cmd_yaw = zeros(N_steps, 1);
    
    % Results
    intercept_achieved = false;
    intercept_time = NaN;
    min_range = inf;
    min_range_time = 0;
    transitions = {};
    
    %% ====================================================================
    % MAIN SIMULATION LOOP (OODA)
    % =====================================================================
    step = 0;
    for t = 0:cfg.dt:cfg.max_time
        step = step + 1;
        if step > N_steps, break; end
        
        % --- Update Red Drone ---
        [red_pos, red_vel] = target_update(t, cfg.dt, pattern, red_params);
        
        % --- PHASE 1: OBSERVE (Camera Detection) ---
        % Get target in body frame
        rel_inertial = red_pos - blue.pos;
        c_yaw = cos(blue.yaw); s_yaw = sin(blue.yaw);
        rel_body = [c_yaw*rel_inertial(1) + s_yaw*rel_inertial(2);
                   -s_yaw*rel_inertial(1) + c_yaw*rel_inertial(2);
                    rel_inertial(3)];
        
        detection = camera_detect(rel_body);
        
        % --- PHASE 2: ORIENT (Kalman Filter) ---
        if detection.visible
            % Estimate position from range + LOS direction
            los_dir = rel_body / norm(rel_body);
            est_body = los_dir * detection.range_est;
            est_inertial = blue.pos + body_to_inertial(est_body, blue.yaw);
            
            if ~kf.initialized
                kf.initialize(est_inertial);
            else
                kf.predict(cfg.dt);
                kf.update(est_inertial);
            end
        else
            if kf.initialized
                kf.predict(cfg.dt);
            end
        end
        
        % --- PHASE 3: DECIDE (FSM) ---
        true_range = norm(blue.pos - red_pos);
        altitude = -blue.pos(3);  % NED to AGL
        dist_home = norm(blue.pos(1:2) - blue.home(1:2));
        prev_state = fsm_state;
        
        % Safety checks
        if fsm_state > STATE_IDLE && fsm_state < STATE_RTL
            if dist_home > cfg.geofence_radius || altitude > 50
                fsm_state = STATE_RTL;
            end
        end
        
        switch fsm_state
            case STATE_TAKEOFF
                if abs(altitude - cfg.tactical_alt) < 0.5
                    fsm_state = STATE_SEARCH;
                end
                
            case STATE_SEARCH
                if detection.visible
                    detection_count = detection_count + 1;
                    if detection_count >= cfg.persistence_frames
                        fsm_state = STATE_TRACK;
                        detection_count = 0;
                    end
                else
                    detection_count = 0;
                end
                
            case STATE_TRACK
                if detection.visible
                    target_lost_timer = 0;
                    if detection.range_est < cfg.kill_radius
                        fsm_state = STATE_ENGAGE;
                        engage_timer = 0;
                    end
                else
                    target_lost_timer = target_lost_timer + cfg.dt;
                    if target_lost_timer > cfg.target_lost_timeout
                        fsm_state = STATE_SEARCH;
                        target_lost_timer = 0;
                    end
                end
                
            case STATE_ENGAGE
                engage_timer = engage_timer + cfg.dt;
                if engage_timer > 5.0
                    % Smart re-tracking: go to TRACK if target visible
                    if detection.visible
                        fsm_state = STATE_TRACK;
                    else
                        fsm_state = STATE_SEARCH;
                    end
                    engage_timer = 0;
                end
                
            case STATE_RTL
                if dist_home < 3 && altitude < 2
                    fsm_state = STATE_COMPLETE;
                end
        end
        
        if fsm_state ~= prev_state
            transitions{end+1} = sprintf('%s -> %s', state_names{prev_state}, state_names{fsm_state}); %#ok<AGROW>
        end
        
        % --- PHASE 4: ACT (Generate Commands) ---
        cmd_vx = 0; cmd_vy = 0; cmd_vz = 0; cmd_yaw_rate = 0;
        
        switch fsm_state
            case STATE_TAKEOFF
                alt_error = cfg.tactical_alt - altitude;
                cmd_vz = max(-3, min(3, -alt_error * 0.8));
                
            case STATE_SEARCH
                cmd_yaw_rate = cfg.search_yaw_rate;
                
            case STATE_TRACK
                if kf.initialized && ~kf.is_track_lost()
                    % PN guidance for lead-angle intercept
                    target_kf_pos = kf.get_position();
                    target_kf_vel = kf.get_velocity();
                    
                    vel_cmd = proportional_navigation(blue.pos, blue.vel, ...
                        target_kf_pos, target_kf_vel, cfg.dt, ...
                        cfg.nav_constant, cfg.pursuit_speed, cfg.max_accel);
                    
                    vel_body = inertial_to_body(vel_cmd, blue.yaw);
                    cmd_vx = vel_body(1);
                    cmd_vy = vel_body(2);
                    cmd_vz = vel_body(3);
                    
                    % IBVS yaw control
                    if detection.visible
                        cmd_yaw_rate = pid_yaw.compute(detection.err_x, cfg.dt);
                    else
                        target_dir = target_kf_pos - blue.pos;
                        desired_yaw = atan2(target_dir(2), target_dir(1));
                        yaw_err = wrap_angle(desired_yaw - blue.yaw);
                        cmd_yaw_rate = max(-deg2rad(60), min(deg2rad(60), yaw_err * 2));
                    end
                else
                    cmd_yaw_rate = cfg.search_yaw_rate;
                end
                
            case STATE_ENGAGE
                if kf.initialized
                    target_kf_pos = kf.get_position();
                    dir = target_kf_pos - blue.pos;
                    d = norm(dir);
                    if d > 0.1
                        vel_cmd = (dir / d) * cfg.blue_max_speed;
                        vel_body = inertial_to_body(vel_cmd, blue.yaw);
                        cmd_vx = vel_body(1);
                        cmd_vy = vel_body(2);
                        cmd_vz = vel_body(3);
                    end
                end
                
            case STATE_RTL
                dir = blue.home - blue.pos;
                d = norm(dir);
                if d > 1
                    vel_cmd = (dir / d) * 5;
                    vel_body = inertial_to_body(vel_cmd, blue.yaw);
                    cmd_vx = vel_body(1);
                    cmd_vy = vel_body(2);
                    cmd_vz = vel_body(3);
                end
        end
        
        % --- Apply Dynamics (First-order lag) ---
        cmd_vx = max(-cfg.blue_max_speed, min(cfg.blue_max_speed, cmd_vx));
        cmd_vy = max(-cfg.blue_max_speed, min(cfg.blue_max_speed, cmd_vy));
        cmd_vz = max(-cfg.blue_max_climb, min(cfg.blue_max_climb, cmd_vz));
        cmd_yaw_rate = max(-cfg.blue_max_yaw_rate, min(cfg.blue_max_yaw_rate, cmd_yaw_rate));
        
        cmd_body = [cmd_vx; cmd_vy; cmd_vz];
        cmd_inertial = body_to_inertial(cmd_body, blue.yaw);
        
        alpha = cfg.dt / (cfg.response_time + cfg.dt);
        blue.vel = blue.vel * (1 - alpha) + cmd_inertial * alpha;
        blue.vel = blue.vel * (1 - cfg.drag * cfg.dt);
        
        % Speed limits
        h_speed = norm(blue.vel(1:2));
        if h_speed > cfg.blue_max_speed
            blue.vel(1:2) = blue.vel(1:2) * cfg.blue_max_speed / h_speed;
        end
        blue.vel(3) = max(-cfg.blue_max_climb, min(cfg.blue_max_climb, blue.vel(3)));
        
        blue.pos = blue.pos + blue.vel * cfg.dt;
        if blue.pos(3) > 0, blue.pos(3) = 0; blue.vel(3) = min(0, blue.vel(3)); end
        
        blue.yaw_rate = blue.yaw_rate * (1-alpha) + cmd_yaw_rate * alpha;
        blue.yaw = wrap_angle(blue.yaw + blue.yaw_rate * cfg.dt);
        
        % --- Check intercept ---
        if true_range < min_range
            min_range = true_range;
            min_range_time = t;
        end
        if true_range < cfg.kill_radius && ~intercept_achieved
            intercept_achieved = true;
            intercept_time = t;
        end
        
        % --- Log ---
        log.time(step) = t;
        log.blue_pos(step,:) = blue.pos';
        log.red_pos(step,:) = red_pos';
        log.blue_vel(step,:) = blue.vel';
        log.state(step) = fsm_state;
        log.range(step) = true_range;
        log.detection(step) = detection.visible;
        log.cmd_vx(step) = cmd_vx;
        log.cmd_vz(step) = cmd_vz;
        log.cmd_yaw(step) = cmd_yaw_rate;
        
        if fsm_state == STATE_COMPLETE, break; end
    end
    
    % Trim logs
    log.time = log.time(1:step);
    log.blue_pos = log.blue_pos(1:step,:);
    log.red_pos = log.red_pos(1:step,:);
    log.blue_vel = log.blue_vel(1:step,:);
    log.state = log.state(1:step);
    log.range = log.range(1:step);
    log.detection = log.detection(1:step);
    log.cmd_vx = log.cmd_vx(1:step);
    log.cmd_vz = log.cmd_vz(1:step);
    log.cmd_yaw = log.cmd_yaw(1:step);
    
    %% ====================================================================
    % RESULTS
    % =====================================================================
    results.intercept = intercept_achieved;
    results.intercept_time = intercept_time;
    results.min_range = min_range;
    results.min_range_time = min_range_time;
    results.transitions = transitions;
    results.log = log;
    results.pattern = pattern;
    
    if do_plot
        fprintf('\n%s\n', repmat('=', 1, 55));
        fprintf('  AUTONOMOUS DRONE DOGFIGHT - %s\n', upper(pattern));
        fprintf('%s\n', repmat('=', 1, 55));
        fprintf('  Intercept: %s\n', string(intercept_achieved));
        if intercept_achieved
            fprintf('  Intercept time: %.1f s\n', intercept_time);
        end
        fprintf('  Min range: %.2f m at t=%.1f s\n', min_range, min_range_time);
        fprintf('  Transitions:\n');
        for i = 1:length(transitions)
            fprintf('    %s\n', transitions{i});
        end
        fprintf('%s\n', repmat('=', 1, 55));
        
        plot_results(log, results, pattern);
    end
end


%% ========================================================================
% PLOTTING
% =========================================================================
function plot_results(log, results, pattern)
    state_colors = [0.5 0.5 0.5;   % IDLE
                    1.0 0.84 0.0;   % TAKEOFF
                    1.0 0.55 0.0;   % SEARCH
                    0.0 0.75 1.0;   % TRACK
                    1.0 0.0 0.0;    % ENGAGE
                    0.58 0.44 0.86; % RTL
                    0.2 0.8 0.2];   % COMPLETE
    
    figure('Name', sprintf('Dogfight Sim - %s', pattern), ...
           'Position', [50 50 1400 900], 'Color', 'w');
    
    % --- 3D Trajectory ---
    subplot(2,3,1);
    plot3(log.blue_pos(:,1), log.blue_pos(:,2), -log.blue_pos(:,3), ...
          'b-', 'LineWidth', 1.5); hold on;
    plot3(log.red_pos(:,1), log.red_pos(:,2), -log.red_pos(:,3), ...
          'r-', 'LineWidth', 1.5);
    plot3(log.blue_pos(1,1), log.blue_pos(1,2), -log.blue_pos(1,3), ...
          'b^', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
    plot3(log.red_pos(1,1), log.red_pos(1,2), -log.red_pos(1,3), ...
          'rv', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    if results.intercept
        [~, idx] = min(log.range);
        plot3(log.blue_pos(idx,1), log.blue_pos(idx,2), -log.blue_pos(idx,3), ...
              'p', 'MarkerSize', 15, 'MarkerFaceColor', [0 1 0], 'MarkerEdgeColor', 'k');
    end
    xlabel('North (m)'); ylabel('East (m)'); zlabel('Altitude (m)');
    title('3D Engagement Trajectory');
    legend('Blue (Hunter)', 'Red (Target)', 'Blue Start', 'Red Start', 'Location', 'best');
    grid on; view([-37.5 30]);
    
    % --- Top-down View ---
    subplot(2,3,2);
    for i = 2:length(log.time)
        st = log.state(i);
        if st >= 1 && st <= 7
            col = state_colors(st,:);
        else
            col = [0.5 0.5 0.5];
        end
        plot(log.blue_pos(i-1:i,2), log.blue_pos(i-1:i,1), ...
             '-', 'Color', col, 'LineWidth', 1.5); hold on;
    end
    plot(log.red_pos(:,2), log.red_pos(:,1), 'r-', 'LineWidth', 1.5);
    plot(log.blue_pos(1,2), log.blue_pos(1,1), 'b^', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
    plot(log.red_pos(1,2), log.red_pos(1,1), 'rv', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    if results.intercept
        [~, idx] = min(log.range);
        plot(log.blue_pos(idx,2), log.blue_pos(idx,1), 'p', ...
             'MarkerSize', 15, 'MarkerFaceColor', [0 1 0]);
    end
    xlabel('East (m)'); ylabel('North (m)');
    title('Top-Down View (colored by state)');
    axis equal; grid on;
    
    % --- Range vs Time ---
    subplot(2,3,3);
    plot(log.time, log.range, 'k-', 'LineWidth', 1.5); hold on;
    yline(5, 'r--', 'Kill Radius', 'LineWidth', 1);
    if results.intercept
        xline(results.intercept_time, 'g:', ...
              sprintf('Intercept t=%.1fs', results.intercept_time), 'LineWidth', 1.5);
    end
    xlabel('Time (s)'); ylabel('Range (m)');
    title('Range to Target'); grid on;
    ylim([0 max(log.range)*1.1]);
    
    % --- FSM State Timeline ---
    subplot(2,3,4);
    state_labels = {'IDLE','TAKEOFF','SEARCH','TRACK','ENGAGE','RTL','DONE'};
    for i = 2:length(log.time)
        st = log.state(i);
        if st >= 1 && st <= 7
            col = state_colors(st,:);
        else
            col = [0.5 0.5 0.5];
        end
        patch([log.time(i-1) log.time(i) log.time(i) log.time(i-1)], ...
              [st-0.4 st-0.4 st+0.4 st+0.4], col, 'EdgeColor', 'none');
        hold on;
    end
    yticks(1:7); yticklabels(state_labels);
    xlabel('Time (s)'); title('FSM State Timeline');
    ylim([0.5 7.5]); grid on;
    
    % --- Control Commands ---
    subplot(2,3,5);
    plot(log.time, log.cmd_vx, 'LineWidth', 1); hold on;
    plot(log.time, log.cmd_vz, 'LineWidth', 1);
    plot(log.time, rad2deg(log.cmd_yaw), 'LineWidth', 1);
    xlabel('Time (s)'); ylabel('Command');
    title('Control Commands');
    legend('Vx (fwd)', 'Vz (vert)', 'Yaw Rate (deg/s)', 'Location', 'best');
    grid on;
    
    % --- Altitude Profile ---
    subplot(2,3,6);
    plot(log.time, -log.blue_pos(:,3), 'b-', 'LineWidth', 1.5); hold on;
    plot(log.time, -log.red_pos(:,3), 'r-', 'LineWidth', 1.5);
    yline(20, 'k--', 'Tactical Alt', 'LineWidth', 1);
    xlabel('Time (s)'); ylabel('Altitude AGL (m)');
    title('Altitude Profile');
    legend('Blue', 'Red', 'Location', 'best');
    grid on; ylim([0 max(-log.blue_pos(:,3))*1.3+1]);
    
    sgtitle(sprintf('Autonomous Drone Dogfight - %s Pattern', upper(pattern)), ...
            'FontSize', 14, 'FontWeight', 'bold');
end
