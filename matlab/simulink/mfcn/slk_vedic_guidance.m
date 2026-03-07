function [cmd_vn, cmd_ve, cmd_vd, tti, energy_ratio] = slk_vedic_guidance(blue_pos, blue_vel, blue_yaw, tgt_pos, tgt_vel, fsm_mode)
% SLK_VEDIC_GUIDANCE  Wrapper for MATLAB Function block.
%   Runs interpreted (called via coder.extrinsic). Wraps vedic_compute.m.

    persistent vedic_state cfg_v dt_val
    if isempty(vedic_state)
        slk_setup_paths();
        vedic_state = [];
        cfg_v = evalin('base', 'cfg');
        dt_val = evalin('base', 'dt');
    end

    modes = {'idle','takeoff','search','track','engage','rtl','complete'};
    mode_idx = max(1, min(7, round(fsm_mode)));
    mode_str = modes{mode_idx};

    [cmd, vedic_state] = vedic_compute(blue_pos, blue_vel, blue_yaw, ...
        tgt_pos, tgt_vel, dt_val, mode_str, cfg_v, vedic_state);

    cmd_vn = cmd.vn;
    cmd_ve = cmd.ve;
    cmd_vd = cmd.vd;
    tti = cmd.tti;
    energy_ratio = cmd.energy_ratio;
end
