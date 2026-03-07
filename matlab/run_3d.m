function results = run_3d(pattern)
% RUN_3D  3D drone dogfight visualization.
%
% Runs VEDIC algorithm simulation and displays 3D engagement plots.
% Equivalent to Python's visual_simulation_3d.py (3D OpenGL view).
%
% Usage:
%   run_3d('figure8')
%   run_3d('evasive')

    if nargin < 1, pattern = 'figure8'; end

    cfg = vedic_config();
    [results, log] = sim_core(pattern, cfg);

    % Save flight logs
    save_flight_log(log, results, pattern);

    % Print summary
    fprintf('\n  VEDIC 3D Simulation — %s\n', upper(pattern));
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
    state_labels = {'IDLE','TAKEOFF','SEARCH','TRACK','ENGAGE','RTL','DONE'};

    figure('Name', sprintf('VEDIC 3D — %s', pattern), ...
           'Position', [50 50 1400 900], 'Color', 'w');

    % ── Panel 1: 3D Trajectory ──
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
    legend('Blue', 'Red', 'Location', 'best');
    grid on; view([-37.5 30]);

    % ── Panel 2: Top-Down View ──
    subplot(2,3,2);
    for i = 2:length(log.time)
        st = log.state(i);
        if st >= 1 && st <= 7, col = state_colors(st,:);
        else, col = [0.5 0.5 0.5]; end
        plot(log.blue_pos(i-1:i,2), log.blue_pos(i-1:i,1), ...
             '-', 'Color', col, 'LineWidth', 1.5); hold on;
    end
    plot(log.red_pos(:,2), log.red_pos(:,1), 'r-', 'LineWidth', 1.5);
    if results.intercept
        [~, idx] = min(log.range);
        plot(log.blue_pos(idx,2), log.blue_pos(idx,1), 'p', ...
             'MarkerSize', 15, 'MarkerFaceColor', [0 1 0]);
    end
    xlabel('East (m)'); ylabel('North (m)');
    title('Top-Down View'); axis equal; grid on;

    % ── Panel 3: Range vs Time ──
    subplot(2,3,3);
    plot(log.time, log.range, 'k-', 'LineWidth', 1.5); hold on;
    yline(cfg.kill_radius, 'r--', sprintf('Kill (%dm)', cfg.kill_radius));
    if results.intercept
        xline(results.intercept_time, 'g:', ...
              sprintf('t=%.1fs', results.intercept_time), 'LineWidth', 1.5);
    end
    xlabel('Time (s)'); ylabel('Range (m)');
    title('Range to Target'); grid on;
    ylim([0 max(log.range)*1.1]);

    % ── Panel 4: FSM Timeline ──
    subplot(2,3,4);
    for i = 2:length(log.time)
        st = log.state(i);
        if st >= 1 && st <= 7, col = state_colors(st,:);
        else, col = [0.5 0.5 0.5]; end
        patch([log.time(i-1) log.time(i) log.time(i) log.time(i-1)], ...
              [st-0.4 st-0.4 st+0.4 st+0.4], col, 'EdgeColor', 'none');
        hold on;
    end
    yticks(1:7); yticklabels(state_labels);
    xlabel('Time (s)'); title('FSM State Timeline');
    ylim([0.5 7.5]); grid on;

    % ── Panel 5: VEDIC Commands ──
    subplot(2,3,5);
    plot(log.time, log.cmd_vx, 'LineWidth', 1); hold on;
    plot(log.time, log.cmd_vz, 'LineWidth', 1);
    xlabel('Time (s)'); ylabel('Command (m/s)');
    title('VEDIC Velocity Commands');
    legend('Vn (North)', 'Vd (Down)', 'Location', 'best');
    grid on;

    % ── Panel 6: Altitude Profile ──
    subplot(2,3,6);
    plot(log.time, -log.blue_pos(:,3), 'b-', 'LineWidth', 1.5); hold on;
    plot(log.time, -log.red_pos(:,3), 'r-', 'LineWidth', 1.5);
    yline(cfg.tactical_altitude, 'k--', 'Tactical Alt');
    yline(cfg.min_altitude, 'r:', 'Min Alt Floor');
    xlabel('Time (s)'); ylabel('Altitude AGL (m)');
    title('Altitude Profile');
    legend('Blue', 'Red', 'Location', 'best');
    grid on; ylim([0 max(-log.blue_pos(:,3))*1.3+1]);

    sgtitle(sprintf('VEDIC 3D Dogfight — %s', upper(pattern)), ...
            'FontSize', 14, 'FontWeight', 'bold');
end
