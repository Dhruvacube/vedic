function [rng, intercept] = slk_range_calc(blue_pos, red_pos)
% SLK_RANGE_CALC  Wrapper for MATLAB Function block.
%   Runs interpreted (called via coder.extrinsic).

    rng = norm(blue_pos - red_pos);
    kill_r = evalin('base', 'kill_radius');
    intercept = (rng < kill_r);
end
