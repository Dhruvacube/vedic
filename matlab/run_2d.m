function results = run_2d(pattern)
% RUN_2D  2D top-down drone dogfight visualization.
%
% Runs VEDIC algorithm simulation and displays 2D engagement plots.
% Equivalent to Python's visual_simulation.py (2D Pygame top-down view).
%
% Usage:
%   run_2d('figure8')
%   run_2d('evasive')

    if nargin < 1, pattern = 'figure8'; end

    cfg = vedic_config();
    [results, log] = sim_core(pattern, cfg);

    % Save flight logs
    save_flight_log(log, results, pattern);

    % Print summary
    fprintf('\n  VEDIC 2D Simulation — %s\n', upper(pattern));
    fprintf('  Intercept: %s', string(results.intercept));
    if results.intercept
        fprintf(' at t=%.1fs', results.intercept_time);
    end
    fprintf('\n  Min range: %.2fm\n\n', results.min_range);

    % ── State colors ──
    state_colors = [0.5 0.5 0.5;   % IDLE
                    1.0 0.84 0.0;   % TAKEOFF
                    1.0 0.55 0.0;   % SEARCH
                    0.0 0.75 1.0;   % TRACK
                    1.0 0.0 0.0;    % ENGAGE
                    0.58 0.44 0.86; % RTL
                    0.2 0.8 0.2];   % COMPLETE

    figure('Name', sprintf('VEDIC 2D — %s', pattern), ...
           'Position', [100 100 1400 600], 'Color', 'w');

    % ── Panel 1: Top-Down Engagement View ──
    subplot(1,3,1);
    for i = 2:length(log.time)
        st = log.state(i);
        if st >= 1 && st <= 7, col = state_colors(st,:);
        else, col = [0.5 0.5 0.5]; end
        plot(log.blue_pos(i-1:i,2), log.blue_pos(i-1:i,1), ...
             '-', 'Color', col, 'LineWidth', 1.5); hold on;
    end
    plot(log.red_pos(:,2), log.red_pos(:,1), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Red');
    plot(log.blue_pos(1,2), log.blue_pos(1,1), 'b^', 'MarkerSize', 12, 'MarkerFaceColor', 'b');
    plot(log.red_pos(1,2), log.red_pos(1,1), 'rv', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
    if results.intercept
        [~, idx] = min(log.range);
        plot(log.blue_pos(idx,2), log.blue_pos(idx,1), 'p', ...
             'MarkerSize', 18, 'MarkerFaceColor', [0 1 0], 'MarkerEdgeColor', 'k');
    end
    xlabel('East (m)'); ylabel('North (m)');
    title('Top-Down Engagement View');
    axis equal; grid on;

    % ── Panel 2: Range vs Time ──
    subplot(1,3,2);
    plot(log.time, log.range, 'k-', 'LineWidth', 1.5); hold on;
    yline(cfg.kill_radius, 'r--', sprintf('Kill Radius (%dm)', cfg.kill_radius));
    if results.intercept
        xline(results.intercept_time, 'g:', ...
              sprintf('Intercept t=%.1fs', results.intercept_time), 'LineWidth', 1.5);
    end
    xlabel('Time (s)'); ylabel('Range (m)');
    title('Range to Target'); grid on;
    ylim([0 max(log.range)*1.1]);

    % ── Panel 3: Altitude Profile ──
    subplot(1,3,3);
    plot(log.time, -log.blue_pos(:,3), 'b-', 'LineWidth', 1.5); hold on;
    plot(log.time, -log.red_pos(:,3), 'r-', 'LineWidth', 1.5);
    yline(cfg.tactical_altitude, 'k--', 'Tactical Alt');
    yline(cfg.min_altitude, 'r:', 'Min Alt Floor');
    xlabel('Time (s)'); ylabel('Altitude AGL (m)');
    title('Altitude Profile');
    legend('Blue', 'Red', 'Location', 'best');
    grid on; ylim([0 max(-log.blue_pos(:,3))*1.3+1]);

    sgtitle(sprintf('VEDIC 2D Dogfight — %s', upper(pattern)), ...
            'FontSize', 14, 'FontWeight', 'bold');
end
