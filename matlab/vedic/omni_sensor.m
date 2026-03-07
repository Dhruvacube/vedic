function [det, sensor_state] = omni_sensor(blue_pos, target_pos, target_vel, ...
    dt, cfg, sensor_state)
% OMNI_SENSOR  360-degree omnidirectional sensor for GPS-denied engagement.
%
% Provides noisy position and velocity estimates without heading dependency.
%
% Inputs:
%   blue_pos     - [3x1] Blue drone position (NED)
%   target_pos   - [3x1] True target position (NED)
%   target_vel   - [3x1] True target velocity (NED)
%   dt           - Time step (s)
%   cfg          - Config from vedic_config()
%   sensor_state - Internal state struct (pass [] on first call)
%
% Outputs:
%   det          - struct: .detected, .target_pos, .target_vel, .range, .confidence
%   sensor_state - Updated state

    if isempty(sensor_state)
        sensor_state.prev_pos_est = [];
        sensor_state.vel_estimate = zeros(3,1);
    end

    rel = target_pos - blue_pos;
    rng = norm(rel);

    det.detected = false;
    det.target_pos = zeros(3,1);
    det.target_vel = zeros(3,1);
    det.range = rng;
    det.confidence = 0;

    if rng > cfg.sensor_range || rng < 0.1
        sensor_state.prev_pos_est = [];
        return;
    end

    frac = rng / cfg.sensor_range;
    p_det = cfg.p_close * (1 - frac) + cfg.p_far * frac;
    if rand > p_det
        return;
    end

    det.detected = true;

    % Noisy position
    noise_pos = randn(3,1) * cfg.sensor_noise_pos * (0.5 + 0.5*frac);
    est_pos = target_pos + noise_pos;

    % Velocity via finite difference + noise
    if ~isempty(sensor_state.prev_pos_est) && dt > 1e-6
        diff_vel = (est_pos - sensor_state.prev_pos_est) / dt;
        noise_vel = randn(3,1) * cfg.sensor_noise_vel * (0.5 + 0.5*frac);
        est_vel = 0.5 * diff_vel + 0.5 * (target_vel + noise_vel);
        alp = min(1.0, dt / 0.3);
        sensor_state.vel_estimate = sensor_state.vel_estimate * (1-alp) + est_vel * alp;
    else
        sensor_state.vel_estimate = target_vel + randn(3,1) * cfg.sensor_noise_vel;
    end

    sensor_state.prev_pos_est = est_pos;
    det.target_pos = est_pos;
    det.target_vel = sensor_state.vel_estimate;
    det.confidence = 1.0 - 0.5 * frac;
end
