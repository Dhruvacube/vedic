%% AUTONOMOUS DRONE DOGFIGHT — VEDIC Algorithm (Main Entry Point)
%
% VEDIC: Velocity-driven Exponential Domain Intercept Controller
%
% Usage:
%   run_dogfight                   % Default: figure8 with 3D plots
%   run_dogfight('evasive')        % Evasive pattern with 3D plots
%   run_dogfight('circle', '2d')   % Circle pattern with 2D plots
%   run_dogfight('all', 'terminal')% Batch test, terminal only
%   run_dogfight('all')            % Batch test, terminal output
%
% Modes:
%   'terminal' - Text output only (no plots)
%   '2d'       - 2D top-down engagement view
%   '3d'       - Full 3D visualization (default)
%
% Patterns:
%   'figure8', 'circle', 'random', 'straight', 'evasive', 'all'

function results = run_dogfight(pattern, mode)
    if nargin < 1, pattern = 'figure8'; end
    if nargin < 2, mode = '3d'; end

    % Add subdirectories to MATLAB path
    script_dir = fileparts(mfilename('fullpath'));
    addpath(fullfile(script_dir, 'vedic'));
    addpath(fullfile(script_dir, 'dynamics'));

    switch lower(mode)
        case 'terminal'
            results = run_terminal(pattern);
        case '2d'
            if strcmp(pattern, 'all')
                results = run_terminal(pattern);
            else
                results = run_2d(pattern);
            end
        case '3d'
            if strcmp(pattern, 'all')
                results = run_terminal(pattern);
            else
                results = run_3d(pattern);
            end
        otherwise
            error('Unknown mode: %s. Use ''terminal'', ''2d'', or ''3d''.', mode);
    end
end
