function slk_setup_paths()
% SLK_SETUP_PATHS  Ensure all VEDIC paths are on the MATLAB path.
%   Called once by wrapper functions at initialization.

    persistent paths_added
    if isempty(paths_added)
        mfcn_dir = fileparts(mfilename('fullpath'));
        sim_dir  = fullfile(mfcn_dir, '..');
        mat_dir  = fullfile(sim_dir, '..');
        addpath(mfcn_dir);
        addpath(sim_dir);
        addpath(fullfile(mat_dir, 'vedic'));
        addpath(fullfile(mat_dir, 'dynamics'));
        addpath(mat_dir);
        paths_added = true;
    end
end
