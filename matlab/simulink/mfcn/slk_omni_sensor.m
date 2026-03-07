function [detected, est_pos, est_vel, rng_val, confidence] = slk_omni_sensor(blue_pos, red_pos, red_vel)
% SLK_OMNI_SENSOR  Wrapper for MATLAB Function block.
%   Runs interpreted (called via coder.extrinsic). Wraps omni_sensor.m.

    persistent sensor_state cfg_s dt_val
    if isempty(sensor_state)
        slk_setup_paths();
        sensor_state = [];
        cfg_s = evalin('base', 'cfg');
        dt_val = evalin('base', 'dt');
    end

    [det, sensor_state] = omni_sensor(blue_pos, red_pos, red_vel, ...
        dt_val, cfg_s, sensor_state);

    detected   = det.detected;
    est_pos    = det.target_pos;
    est_vel    = det.target_vel;
    rng_val    = det.range;
    confidence = det.confidence;
end
