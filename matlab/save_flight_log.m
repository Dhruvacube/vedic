function save_flight_log(log, results, pattern)
% SAVE_FLIGHT_LOG  Save flight log to CSV/JSON (matches Python FlightLogger).
%
% Saves telemetry.csv, events.json, and summary.json to flight_logs/ folder.

    % Create log directory
    timestamp = datestr(now, 'yyyymmdd_HHMMss');
    log_dir = fullfile(fileparts(mfilename('fullpath')), '..', ...
                       'flight_logs', ['mission_' timestamp]);
    if ~exist(log_dir, 'dir')
        mkdir(log_dir);
    end

    % ── Telemetry CSV ──
    csv_path = fullfile(log_dir, 'telemetry.csv');
    fid = fopen(csv_path, 'w');
    fprintf(fid, 'sim_time,blue_x,blue_y,blue_z,blue_vx,blue_vy,blue_vz,');
    fprintf(fid, 'blue_altitude,red_x,red_y,red_z,range,fsm_state,');
    fprintf(fid, 'guidance_mode,target_visible,cmd_vn,cmd_vd\n');
    
    state_names = {'IDLE','TAKEOFF','SEARCH','TRACK','ENGAGE','RTL','COMPLETE'};
    for i = 1:length(log.time)
        st = log.state(i);
        if st >= 1 && st <= 7
            st_name = state_names{st};
        else
            st_name = 'UNKNOWN';
        end
        fprintf(fid, '%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,', ...
            log.time(i), log.blue_pos(i,1), log.blue_pos(i,2), log.blue_pos(i,3), ...
            log.blue_vel(i,1), log.blue_vel(i,2), log.blue_vel(i,3));
        fprintf(fid, '%.4f,%.4f,%.4f,%.4f,%.4f,%s,', ...
            -log.blue_pos(i,3), log.red_pos(i,1), log.red_pos(i,2), ...
            log.red_pos(i,3), log.range(i), st_name);
        fprintf(fid, 'vedic_%s,%d,%.4f,%.4f\n', ...
            lower(st_name), log.detection(i), log.cmd_vx(i), log.cmd_vz(i));
    end
    fclose(fid);

    % ── Events JSON ──
    events_path = fullfile(log_dir, 'events.json');
    fid = fopen(events_path, 'w');
    fprintf(fid, '[\n');
    if results.intercept
        fprintf(fid, '  {"event": "INTERCEPT", "sim_time": %.2f, "range": %.2f}\n', ...
            results.intercept_time, results.min_range);
    end
    fprintf(fid, ']\n');
    fclose(fid);

    % ── Summary JSON ──
    summary_path = fullfile(log_dir, 'summary.json');
    fid = fopen(summary_path, 'w');
    fprintf(fid, '{\n');
    fprintf(fid, '  "mission_id": "%s",\n', ['mission_' timestamp]);
    fprintf(fid, '  "pattern": "%s",\n', pattern);
    fprintf(fid, '  "sim_duration_s": %.2f,\n', log.time(end));
    fprintf(fid, '  "intercept": %s,\n', mat2str(results.intercept));
    if results.intercept
        fprintf(fid, '  "intercept_time": %.2f,\n', results.intercept_time);
    end
    fprintf(fid, '  "min_range": %.2f,\n', results.min_range);
    fprintf(fid, '  "total_steps": %d,\n', length(log.time));
    fprintf(fid, '  "fsm_transitions": [\n');
    for i = 1:length(results.transitions)
        comma = '';
        if i < length(results.transitions), comma = ','; end
        fprintf(fid, '    "%s"%s\n', results.transitions{i}, comma);
    end
    fprintf(fid, '  ]\n');
    fprintf(fid, '}\n');
    fclose(fid);

    fprintf('[FlightLogger] Logs saved to: %s\n', log_dir);
    fprintf('  telemetry.csv  (%d rows)\n', length(log.time));
    fprintf('  events.json\n');
    fprintf('  summary.json\n');
end
