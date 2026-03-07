function d = slk_dist_home(blue_pos)
% SLK_DIST_HOME  Wrapper for MATLAB Function block.
%   Runs interpreted (called via coder.extrinsic).

    home = evalin('base', 'blue_pos_0');
    d = norm(blue_pos(1:2) - home(1:2));
end
