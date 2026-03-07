function results = run_terminal(pattern)
% RUN_TERMINAL  Terminal-only drone dogfight simulation.
%
% Runs the VEDIC algorithm and prints text output with flight logs.
% No visualization — equivalent to Python's main.py --no-plot.
%
% Usage:
%   run_terminal('figure8')
%   run_terminal('evasive')
%   run_terminal('all')  % batch test

    if nargin < 1, pattern = 'figure8'; end

    % Batch mode
    if strcmp(pattern, 'all')
        patterns = {'figure8', 'circle', 'random', 'straight', 'evasive'};
        fprintf('\n%s\n', repmat('=', 1, 60));
        fprintf('  BATCH VEDIC DOGFIGHT — Terminal Sim\n');
        fprintf('%s\n', repmat('=', 1, 60));
        hits = 0;
        for i = 1:length(patterns)
            cfg = vedic_config();
            [r, ~] = sim_core(patterns{i}, cfg);
            if r.intercept
                hits = hits + 1;
                fprintf('  [HIT]  %-12s t=%5.1fs  min_range=%.2fm\n', ...
                    patterns{i}, r.intercept_time, r.min_range);
            else
                fprintf('  [MISS] %-12s min_range=%.2fm\n', ...
                    patterns{i}, r.min_range);
            end
        end
        fprintf('%s\n', repmat('=', 1, 60));
        fprintf('  Success Rate: %d/%d (%.0f%%)\n', hits, length(patterns), ...
            hits/length(patterns)*100);
        fprintf('%s\n\n', repmat('=', 1, 60));
        results.batch = true;
        results.hits = hits;
        results.total = length(patterns);
        return;
    end

    % Single run
    cfg = vedic_config();
    fprintf('\n%s\n', repmat('=', 1, 60));
    fprintf('  AUTONOMOUS DRONE DOGFIGHT — VEDIC Algorithm\n');
    fprintf('%s\n', repmat('=', 1, 60));
    fprintf('  Mode:     Terminal (text only)\n');
    fprintf('  Pattern:  %s\n', pattern);
    fprintf('  Kill Radius: %.0fm\n', cfg.kill_radius);
    fprintf('  Max Time: %.0fs\n', cfg.max_time);
    fprintf('%s\n', repmat('-', 1, 60));

    [results, log] = sim_core(pattern, cfg);

    % Print results
    fprintf('%s\n', repmat('-', 1, 60));
    fprintf('  SIMULATION COMPLETE\n');
    fprintf('  Intercept:       %s\n', string(results.intercept));
    if results.intercept
        fprintf('  Intercept time:  %.1f s\n', results.intercept_time);
    end
    fprintf('  Min range:       %.2f m at t=%.1fs\n', results.min_range, results.min_range_time);
    fprintf('  Transitions:     %d\n', length(results.transitions));
    for i = 1:length(results.transitions)
        fprintf('    %s\n', results.transitions{i});
    end
    fprintf('%s\n', repmat('=', 1, 60));

    % Save flight logs
    save_flight_log(log, results, pattern);
end
