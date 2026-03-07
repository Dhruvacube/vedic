%% BUILD_VEDIC_SIMULINK_MFCN  Build VEDIC Simulink model (Version A).
%
% Creates vedic_dogfight_mfcn.slx using MATLAB Function blocks that wrap
% the existing .m files (vedic_compute.m, omni_sensor.m, etc.).
% Uses Stateflow for the 7-state FSM.
%
% Prerequisites:
%   - Simulink + Stateflow licenses
%
% Usage:
%   cd('matlab/simulink/mfcn')
%   build_vedic_simulink_mfcn;
%   open_system('vedic_dogfight_mfcn');

    fprintf('Building VEDIC Simulink model (Version A: MATLAB Function blocks)...\n');

    mdl = 'vedic_dogfight_mfcn';

    % Ensure paths are set
    script_dir = fileparts(mfilename('fullpath'));
    simulink_dir = fullfile(script_dir, '..');
    matlab_dir = fullfile(simulink_dir, '..');
    addpath(simulink_dir);   % For vedic_simulink_init
    addpath(fullfile(matlab_dir, 'vedic'));
    addpath(fullfile(matlab_dir, 'dynamics'));

    % Auto-run workspace initialization
    vedic_simulink_init;

    % Close if already open
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end

    % Create new model
    new_system(mdl);
    open_system(mdl);

    % Model configuration
    set_param(mdl, 'Solver', 'FixedStepDiscrete');
    set_param(mdl, 'FixedStep', 'dt');
    set_param(mdl, 'StopTime', 'T_sim');
    % PreLoadFcn: add paths relative to model location, then init
    preload_cmd = sprintf([...
        'mdl_dir = fileparts(which(bdroot));\n' ...
        'sim_dir = fullfile(mdl_dir, ''..'');\n' ...
        'mat_dir = fullfile(sim_dir, ''..'');\n' ...
        'addpath(mdl_dir);\n' ...
        'addpath(sim_dir);\n' ...
        'addpath(fullfile(mat_dir, ''vedic''));\n' ...
        'addpath(fullfile(mat_dir, ''dynamics''));\n' ...
        'addpath(mat_dir);\n' ...
        'vedic_simulink_init;\n']);
    set_param(mdl, 'PreLoadFcn', preload_cmd);
    set_param(mdl, 'SaveOutput', 'on');
    set_param(mdl, 'SaveFormat', 'StructureWithTime');

    %% ════════════════════════════════════════════
    %  LAYOUT CONSTANTS
    %  ════════════════════════════════════════════
    x0 = 30;  y0 = 30;
    bw = 160; bh = 80;  % block width/height
    dx = 250; dy = 200; % spacing

    %% ════════════════════════════════════════════
    %  CLOCK (Simulation Time Source)
    %  ════════════════════════════════════════════
    add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], ...
        'SampleTime', 'dt', ...
        'Position', [x0, y0, x0+80, y0+40]);

    %% ════════════════════════════════════════════
    %  TARGET TRAJECTORY GENERATOR (MATLAB Function)
    %  ════════════════════════════════════════════
    blk_target = [mdl '/Target_Trajectory'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk_target, ...
        'Position', [x0+dx, y0, x0+dx+bw, y0+bh]);

    % Set MATLAB Function code
    target_code = sprintf([...
        'function [red_pos, red_vel] = target_trajectory(t)\n' ...
        '%%#codegen\n' ...
        'coder.extrinsic(''slk_target_trajectory'');\n' ...
        'red_pos = zeros(3,1);\n' ...
        'red_vel = zeros(3,1);\n' ...
        '[red_pos, red_vel] = slk_target_trajectory(t);\n' ...
    ]);
    rt = sfroot;
    target_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_target);
    if ~isempty(target_chart)
        target_chart.Script = target_code;
    end

    %% ════════════════════════════════════════════
    %  OMNI SENSOR (MATLAB Function)
    %  ════════════════════════════════════════════
    blk_sensor = [mdl '/Omni_Sensor'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk_sensor, ...
        'Position', [x0+2*dx, y0, x0+2*dx+bw, y0+bh]);

    sensor_code = sprintf([...
        'function [detected, est_pos, est_vel, rng_val, confidence] = omni_sensor_fcn(blue_pos, red_pos, red_vel)\n' ...
        '%%#codegen\n' ...
        'coder.extrinsic(''slk_omni_sensor'');\n' ...
        'detected = false;\n' ...
        'est_pos = zeros(3,1);\n' ...
        'est_vel = zeros(3,1);\n' ...
        'rng_val = 0;\n' ...
        'confidence = 0;\n' ...
        '[detected, est_pos, est_vel, rng_val, confidence] = slk_omni_sensor(blue_pos, red_pos, red_vel);\n' ...
    ]);
    sensor_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_sensor);
    if ~isempty(sensor_chart)
        sensor_chart.Script = sensor_code;
    end

    %% ════════════════════════════════════════════
    %  VEDIC GUIDANCE (MATLAB Function)
    %  ════════════════════════════════════════════
    blk_vedic = [mdl '/VEDIC_Guidance'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk_vedic, ...
        'Position', [x0+2*dx, y0+dy, x0+2*dx+bw, y0+dy+bh]);

    vedic_code = sprintf([...
        'function [cmd_vn, cmd_ve, cmd_vd, tti, energy_ratio] = vedic_guidance_fcn(blue_pos, blue_vel, blue_yaw, tgt_pos, tgt_vel, fsm_mode)\n' ...
        '%%#codegen\n' ...
        'coder.extrinsic(''slk_vedic_guidance'');\n' ...
        'cmd_vn = 0; cmd_ve = 0; cmd_vd = 0;\n' ...
        'tti = 0; energy_ratio = 0;\n' ...
        '[cmd_vn, cmd_ve, cmd_vd, tti, energy_ratio] = slk_vedic_guidance(blue_pos, blue_vel, blue_yaw, tgt_pos, tgt_vel, fsm_mode);\n' ...
    ]);
    vedic_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_vedic);
    if ~isempty(vedic_chart)
        vedic_chart.Script = vedic_code;
    end

    %% ════════════════════════════════════════════
    %  DRONE DYNAMICS (MATLAB Function)
    %  ════════════════════════════════════════════
    blk_dyn = [mdl '/Drone_Dynamics'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk_dyn, ...
        'Position', [x0+3*dx, y0+dy, x0+3*dx+bw, y0+dy+bh]);

    dynamics_code = sprintf([...
        'function [pos_out, vel_out, yaw_out, altitude_out, speed_out] = drone_dynamics_fcn(cmd_vn, cmd_ve, cmd_vd, yaw_rate_cmd, fsm_mode)\n' ...
        '%%#codegen\n' ...
        'coder.extrinsic(''slk_drone_dynamics'');\n' ...
        'pos_out = zeros(3,1); vel_out = zeros(3,1);\n' ...
        'yaw_out = 0; altitude_out = 0; speed_out = 0;\n' ...
        '[pos_out, vel_out, yaw_out, altitude_out, speed_out] = slk_drone_dynamics(cmd_vn, cmd_ve, cmd_vd, yaw_rate_cmd, fsm_mode);\n' ...
    ]);
    dyn_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_dyn);
    if ~isempty(dyn_chart)
        dyn_chart.Script = dynamics_code;
    end

    %% ════════════════════════════════════════════
    %  FSM — STATEFLOW CHART
    %  ════════════════════════════════════════════
    blk_fsm = [mdl '/FSM'];
    add_block('sflib/Chart', blk_fsm, ...
        'Position', [x0+dx, y0+dy, x0+dx+bw, y0+dy+bh]);

    % Get the Stateflow chart object
    rt = sfroot;
    fsm_chart = rt.find('-isa', 'Stateflow.Chart', 'Path', blk_fsm);

    if ~isempty(fsm_chart)
        fsm_chart = fsm_chart(1);
        fsm_chart.ActionLanguage = 'MATLAB';

        % ── Inputs ──
        in_alt = Stateflow.Data(fsm_chart);
        in_alt.Name = 'altitude'; in_alt.Scope = 'Input';
        in_vis = Stateflow.Data(fsm_chart);
        in_vis.Name = 'target_visible'; in_vis.Scope = 'Input';
        in_rng = Stateflow.Data(fsm_chart);
        in_rng.Name = 'target_range'; in_rng.Scope = 'Input';
        in_dist = Stateflow.Data(fsm_chart);
        in_dist.Name = 'dist_from_home'; in_dist.Scope = 'Input';

        % ── Outputs ──
        out_mode = Stateflow.Data(fsm_chart);
        out_mode.Name = 'fsm_mode'; out_mode.Scope = 'Output';
        out_mode.Props.Type.Method = 'Built-in';
        out_mode.Props.Type.Primitive = 'double';
        out_mode.Props.Array.Size = '1';
        out_mode.Props.InitialValue = '2';

        % ── Local data ──
        loc_lost = Stateflow.Data(fsm_chart);
        loc_lost.Name = 'target_lost_timer'; loc_lost.Scope = 'Local';
        loc_lost.Props.InitialValue = '0';
        loc_det = Stateflow.Data(fsm_chart);
        loc_det.Name = 'detection_count'; loc_det.Scope = 'Local';
        loc_det.Props.InitialValue = '0';
        loc_eng = Stateflow.Data(fsm_chart);
        loc_eng.Name = 'engage_timer'; loc_eng.Scope = 'Local';
        loc_eng.Props.InitialValue = '0';

        % ── Constants from workspace ──
        c1 = Stateflow.Data(fsm_chart);
        c1.Name = 'tact_alt'; c1.Scope = 'Constant';
        c1.Props.InitialValue = '20';
        c2 = Stateflow.Data(fsm_chart);
        c2.Name = 'kill_rad'; c2.Scope = 'Constant';
        c2.Props.InitialValue = '10';
        c3 = Stateflow.Data(fsm_chart);
        c3.Name = 'lost_timeout'; c3.Scope = 'Constant';
        c3.Props.InitialValue = '1.0';
        c4 = Stateflow.Data(fsm_chart);
        c4.Name = 'persist_frames'; c4.Scope = 'Constant';
        c4.Props.InitialValue = '2';
        c5 = Stateflow.Data(fsm_chart);
        c5.Name = 'geo_radius'; c5.Scope = 'Constant';
        c5.Props.InitialValue = '500';

        % ── States ──
        % TAKEOFF (state 2, default)
        s_takeoff = Stateflow.State(fsm_chart);
        s_takeoff.Name = 'Takeoff';
        s_takeoff.Position = [100 50 150 80];
        s_takeoff.LabelString = sprintf('Takeoff\nentry: fsm_mode = 2;');

        % SEARCH (state 3)
        s_search = Stateflow.State(fsm_chart);
        s_search.Name = 'Search';
        s_search.Position = [350 50 150 80];
        s_search.LabelString = sprintf(['Search\n' ...
            'entry: fsm_mode = 3;\n' ...
            'detection_count = 0;\n' ...
            'target_lost_timer = 0;\n' ...
            'during: if target_visible\n' ...
            'detection_count = detection_count + 1;\n' ...
            'else\n' ...
            'detection_count = 0;\n' ...
            'end']);

        % TRACK (state 4)
        s_track = Stateflow.State(fsm_chart);
        s_track.Name = 'Track';
        s_track.Position = [600 50 150 80];
        s_track.LabelString = sprintf('Track\nentry: fsm_mode = 4;');

        % ENGAGE (state 5)
        s_engage = Stateflow.State(fsm_chart);
        s_engage.Name = 'Engage';
        s_engage.Position = [600 250 150 80];
        s_engage.LabelString = sprintf(['Engage\n' ...
            'entry: fsm_mode = 5;\n' ...
            'engage_timer = 0;']);

        % RTL (state 6)
        s_rtl = Stateflow.State(fsm_chart);
        s_rtl.Name = 'RTL';
        s_rtl.Position = [100 250 150 80];
        s_rtl.LabelString = sprintf('RTL\nentry: fsm_mode = 6;');

        % COMPLETE (state 7)
        s_complete = Stateflow.State(fsm_chart);
        s_complete.Name = 'Complete';
        s_complete.Position = [350 250 150 80];
        s_complete.LabelString = sprintf('Complete\nentry: fsm_mode = 7;');

        % ── Default transition → Takeoff ──
        dt1 = Stateflow.Transition(fsm_chart);
        dt1.Source = [];
        dt1.Destination = s_takeoff;
        dt1.SourceOClock = 0;
        dt1.DestinationOClock = 9;

        % ── Transitions ──
        % Takeoff → Search: altitude reached
        t1 = Stateflow.Transition(fsm_chart);
        t1.Source = s_takeoff;
        t1.Destination = s_search;
        t1.LabelString = '[abs(altitude - tact_alt) < 0.5]';
        t1.SourceOClock = 3;
        t1.DestinationOClock = 9;

        % Search → Track: target detected enough times
        t2 = Stateflow.Transition(fsm_chart);
        t2.Source = s_search;
        t2.Destination = s_track;
        t2.LabelString = '[target_visible == 1 && detection_count >= persist_frames]{detection_count = detection_count + 1;}';
        t2.SourceOClock = 3;
        t2.DestinationOClock = 9;

        % Track → Engage: in kill range
        t3 = Stateflow.Transition(fsm_chart);
        t3.Source = s_track;
        t3.Destination = s_engage;
        t3.LabelString = '[target_range < kill_rad]';
        t3.SourceOClock = 6;
        t3.DestinationOClock = 0;

        % Track → Search: target lost
        t4 = Stateflow.Transition(fsm_chart);
        t4.Source = s_track;
        t4.Destination = s_search;
        t4.LabelString = '[target_visible == 0 && target_lost_timer > lost_timeout]';
        t4.SourceOClock = 9;
        t4.DestinationOClock = 3;

        % Engage → Track: target far away again
        t5 = Stateflow.Transition(fsm_chart);
        t5.Source = s_engage;
        t5.Destination = s_track;
        t5.LabelString = '[target_visible == 1 && target_range > 2*kill_rad]';
        t5.SourceOClock = 0;
        t5.DestinationOClock = 6;

        % Engage → Search: lost during engage
        t6 = Stateflow.Transition(fsm_chart);
        t6.Source = s_engage;
        t6.Destination = s_search;
        t6.LabelString = '[target_visible == 0 && target_lost_timer > lost_timeout]';
        t6.SourceOClock = 9;
        t6.DestinationOClock = 6;

        % RTL → Complete: home reached
        t7 = Stateflow.Transition(fsm_chart);
        t7.Source = s_rtl;
        t7.Destination = s_complete;
        t7.LabelString = '[dist_from_home < 3 && altitude < 2]';
        t7.SourceOClock = 3;
        t7.DestinationOClock = 9;

        % Geofence transitions (any active → RTL)
        % Takeoff → RTL
        tg1 = Stateflow.Transition(fsm_chart);
        tg1.Source = s_takeoff;
        tg1.Destination = s_rtl;
        tg1.LabelString = '[dist_from_home > geo_radius || altitude > 50]';
        tg1.SourceOClock = 6;
        tg1.DestinationOClock = 0;

        % Search → RTL
        tg2 = Stateflow.Transition(fsm_chart);
        tg2.Source = s_search;
        tg2.Destination = s_rtl;
        tg2.LabelString = '[dist_from_home > geo_radius || altitude > 50]';
        tg2.SourceOClock = 6;
        tg2.DestinationOClock = 12;

        % Track → RTL
        tg3 = Stateflow.Transition(fsm_chart);
        tg3.Source = s_track;
        tg3.Destination = s_rtl;
        tg3.LabelString = '[dist_from_home > geo_radius || altitude > 50]';
        tg3.SourceOClock = 8;
        tg3.DestinationOClock = 1;

        % Engage → RTL
        tg4 = Stateflow.Transition(fsm_chart);
        tg4.Source = s_engage;
        tg4.Destination = s_rtl;
        tg4.LabelString = '[dist_from_home > geo_radius || altitude > 50]';
        tg4.SourceOClock = 8;
        tg4.DestinationOClock = 2;

        fprintf('  Stateflow FSM chart created (7 states)\n');
    end

    %% ════════════════════════════════════════════
    %  INTERCEPT DETECTION
    %  ════════════════════════════════════════════
    % Range computation block
    blk_range = [mdl '/Range_Calc'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk_range, ...
        'Position', [x0+3*dx, y0, x0+3*dx+bw, y0+bh]);

    range_code = sprintf([...
        'function [rng, intercept] = range_calc(blue_pos, red_pos)\n' ...
        '%%#codegen\n' ...
        'coder.extrinsic(''slk_range_calc'');\n' ...
        'rng = 0;\n' ...
        'intercept = false;\n' ...
        '[rng, intercept] = slk_range_calc(blue_pos, red_pos);\n' ...
    ]);
    range_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_range);
    if ~isempty(range_chart)
        range_chart.Script = range_code;
    end

    %% ════════════════════════════════════════════
    %  TARGET MUX (select sensor or true position)
    %  ════════════════════════════════════════════
    blk_mux = [mdl '/Target_Select'];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk_mux, ...
        'Position', [x0+dx, y0+2*dy, x0+dx+bw, y0+2*dy+60]);

    mux_code = sprintf([...
        'function [tgt_pos, tgt_vel] = target_select(detected, est_pos, est_vel, red_pos, red_vel)\n' ...
        '%%#codegen\n' ...
        '%% Use sensor estimate if detected, otherwise true position\n' ...
        'if detected\n' ...
        '    tgt_pos = est_pos;\n' ...
        '    tgt_vel = est_vel;\n' ...
        'else\n' ...
        '    tgt_pos = red_pos;\n' ...
        '    tgt_vel = red_vel;\n' ...
        'end\n' ...
    ]);
    mux_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk_mux);
    if ~isempty(mux_chart)
        mux_chart.Script = mux_code;
    end

    %% ════════════════════════════════════════════
    %  SCOPES AND LOGGING
    %  ════════════════════════════════════════════
    % Range scope
    add_block('simulink/Sinks/Scope', [mdl '/Range_Scope'], ...
        'Position', [x0+4*dx, y0, x0+4*dx+60, y0+40], ...
        'NumInputPorts', '1');

    % Altitude scope
    add_block('simulink/Sinks/Scope', [mdl '/Altitude_Scope'], ...
        'Position', [x0+4*dx, y0+60, x0+4*dx+60, y0+100], ...
        'NumInputPorts', '1');

    % FSM state scope
    add_block('simulink/Sinks/Scope', [mdl '/FSM_Scope'], ...
        'Position', [x0+4*dx, y0+120, x0+4*dx+60, y0+160], ...
        'NumInputPorts', '1');

    % Velocity command scope
    add_block('simulink/Sinks/Scope', [mdl '/Velocity_Scope'], ...
        'Position', [x0+4*dx, y0+180, x0+4*dx+60, y0+220], ...
        'NumInputPorts', '1');

    % To Workspace blocks for post-sim analysis
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Range'], ...
        'VariableName', 'sim_range', 'SaveFormat', 'Timeseries', ...
        'Position', [x0+4*dx+80, y0, x0+4*dx+160, y0+30]);

    add_block('simulink/Sinks/To Workspace', [mdl '/Log_BluePosN'], ...
        'VariableName', 'sim_blue_pos', 'SaveFormat', 'Timeseries', ...
        'Position', [x0+4*dx+80, y0+40, x0+4*dx+160, y0+70]);

    add_block('simulink/Sinks/To Workspace', [mdl '/Log_RedPosN'], ...
        'VariableName', 'sim_red_pos', 'SaveFormat', 'Timeseries', ...
        'Position', [x0+4*dx+80, y0+80, x0+4*dx+160, y0+110]);

    add_block('simulink/Sinks/To Workspace', [mdl '/Log_FSM'], ...
        'VariableName', 'sim_fsm', 'SaveFormat', 'Timeseries', ...
        'Position', [x0+4*dx+80, y0+120, x0+4*dx+160, y0+150]);

    %% ════════════════════════════════════════════
    %  STOP SIMULATION on Intercept
    %  ════════════════════════════════════════════
    add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop_On_Intercept'], ...
        'Position', [x0+4*dx, y0+2*dy, x0+4*dx+60, y0+2*dy+40]);

    %% ════════════════════════════════════════════
    %  SIGNAL ROUTING — CONNECT ALL BLOCKS
    %  ════════════════════════════════════════════

    % We cannot directly add_line between MATLAB Function ports with complex
    % routing, so we use Goto/From tags for clean signal routing.

    % ── Goto/From Tags for Blue Drone State ──
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_BluePosA'], ...
        'GotoTag', 'blue_pos', 'TagVisibility', 'global', ...
        'Position', [x0+3*dx+bw+20, y0+dy, x0+3*dx+bw+100, y0+dy+20]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_BlueVel'], ...
        'GotoTag', 'blue_vel', 'TagVisibility', 'global', ...
        'Position', [x0+3*dx+bw+20, y0+dy+25, x0+3*dx+bw+100, y0+dy+45]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_BlueYaw'], ...
        'GotoTag', 'blue_yaw', 'TagVisibility', 'global', ...
        'Position', [x0+3*dx+bw+20, y0+dy+50, x0+3*dx+bw+100, y0+dy+70]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_Altitude'], ...
        'GotoTag', 'altitude', 'TagVisibility', 'global', ...
        'Position', [x0+3*dx+bw+20, y0+dy+75, x0+3*dx+bw+100, y0+dy+95]);

    % From tags (used as inputs to other blocks)
    add_block('simulink/Signal Routing/From', [mdl '/From_BluePosS'], ...
        'GotoTag', 'blue_pos', ...
        'Position', [x0+2*dx-120, y0+30, x0+2*dx-40, y0+50]);
    add_block('simulink/Signal Routing/From', [mdl '/From_BluePosV'], ...
        'GotoTag', 'blue_pos', ...
        'Position', [x0+2*dx-120, y0+dy+10, x0+2*dx-40, y0+dy+30]);
    add_block('simulink/Signal Routing/From', [mdl '/From_BlueVelV'], ...
        'GotoTag', 'blue_vel', ...
        'Position', [x0+2*dx-120, y0+dy+35, x0+2*dx-40, y0+dy+55]);
    add_block('simulink/Signal Routing/From', [mdl '/From_BlueYawV'], ...
        'GotoTag', 'blue_yaw', ...
        'Position', [x0+2*dx-120, y0+dy+60, x0+2*dx-40, y0+dy+80]);
    add_block('simulink/Signal Routing/From', [mdl '/From_BluePosR'], ...
        'GotoTag', 'blue_pos', ...
        'Position', [x0+3*dx-120, y0+10, x0+3*dx-40, y0+30]);
    add_block('simulink/Signal Routing/From', [mdl '/From_AltFSM'], ...
        'GotoTag', 'altitude', ...
        'Position', [x0+dx-120, y0+dy+10, x0+dx-40, y0+dy+30]);

    % ── Goto/From for Red Drone State ──
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_RedPos'], ...
        'GotoTag', 'red_pos', 'TagVisibility', 'global', ...
        'Position', [x0+dx+bw+20, y0, x0+dx+bw+100, y0+20]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_RedVel'], ...
        'GotoTag', 'red_vel', 'TagVisibility', 'global', ...
        'Position', [x0+dx+bw+20, y0+25, x0+dx+bw+100, y0+45]);

    add_block('simulink/Signal Routing/From', [mdl '/From_RedPosS'], ...
        'GotoTag', 'red_pos', ...
        'Position', [x0+2*dx-120, y0+55, x0+2*dx-40, y0+75]);
    add_block('simulink/Signal Routing/From', [mdl '/From_RedVelS'], ...
        'GotoTag', 'red_vel', ...
        'Position', [x0+2*dx-120, y0+80, x0+2*dx-40, y0+100]);
    add_block('simulink/Signal Routing/From', [mdl '/From_RedPosR'], ...
        'GotoTag', 'red_pos', ...
        'Position', [x0+3*dx-120, y0+35, x0+3*dx-40, y0+55]);

    % ── Goto/From for Sensor Outputs ──
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_Detected'], ...
        'GotoTag', 'detected', 'TagVisibility', 'global', ...
        'Position', [x0+2*dx+bw+20, y0, x0+2*dx+bw+100, y0+15]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_EstPos'], ...
        'GotoTag', 'est_pos', 'TagVisibility', 'global', ...
        'Position', [x0+2*dx+bw+20, y0+20, x0+2*dx+bw+100, y0+35]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_EstVel'], ...
        'GotoTag', 'est_vel', 'TagVisibility', 'global', ...
        'Position', [x0+2*dx+bw+20, y0+40, x0+2*dx+bw+100, y0+55]);

    % ── Goto/From for FSM output ──
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_FSM'], ...
        'GotoTag', 'fsm_mode', 'TagVisibility', 'global', ...
        'Position', [x0+dx+bw+20, y0+dy+30, x0+dx+bw+100, y0+dy+50]);
    add_block('simulink/Signal Routing/From', [mdl '/From_FSM_V'], ...
        'GotoTag', 'fsm_mode', ...
        'Position', [x0+2*dx-120, y0+dy+85, x0+2*dx-40, y0+dy+100]);
    add_block('simulink/Signal Routing/From', [mdl '/From_FSM_D'], ...
        'GotoTag', 'fsm_mode', ...
        'Position', [x0+3*dx-120, y0+dy+60, x0+3*dx-40, y0+dy+80]);

    % ── Goto/From for Range ──
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_Range'], ...
        'GotoTag', 'range_val', 'TagVisibility', 'global', ...
        'Position', [x0+3*dx+bw+20, y0, x0+3*dx+bw+100, y0+15]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_Intercept'], ...
        'GotoTag', 'intercept_flag', 'TagVisibility', 'global', ...
        'Position', [x0+3*dx+bw+20, y0+20, x0+3*dx+bw+100, y0+35]);

    add_block('simulink/Signal Routing/From', [mdl '/From_Range_Scope'], ...
        'GotoTag', 'range_val', ...
        'Position', [x0+4*dx-60, y0+5, x0+4*dx-10, y0+20]);
    add_block('simulink/Signal Routing/From', [mdl '/From_Alt_Scope'], ...
        'GotoTag', 'altitude', ...
        'Position', [x0+4*dx-60, y0+65, x0+4*dx-10, y0+80]);
    add_block('simulink/Signal Routing/From', [mdl '/From_FSM_Scope'], ...
        'GotoTag', 'fsm_mode', ...
        'Position', [x0+4*dx-60, y0+125, x0+4*dx-10, y0+140]);
    add_block('simulink/Signal Routing/From', [mdl '/From_Intercept_Stop'], ...
        'GotoTag', 'intercept_flag', ...
        'Position', [x0+4*dx-60, y0+2*dy+10, x0+4*dx-10, y0+2*dy+25]);

    % From tags for Target Select block
    add_block('simulink/Signal Routing/From', [mdl '/From_DetMS'], ...
        'GotoTag', 'detected', ...
        'Position', [x0+dx-120, y0+2*dy, x0+dx-40, y0+2*dy+15]);
    add_block('simulink/Signal Routing/From', [mdl '/From_EstPosMS'], ...
        'GotoTag', 'est_pos', ...
        'Position', [x0+dx-120, y0+2*dy+18, x0+dx-40, y0+2*dy+33]);
    add_block('simulink/Signal Routing/From', [mdl '/From_EstVelMS'], ...
        'GotoTag', 'est_vel', ...
        'Position', [x0+dx-120, y0+2*dy+36, x0+dx-40, y0+2*dy+51]);
    add_block('simulink/Signal Routing/From', [mdl '/From_RedPosMS'], ...
        'GotoTag', 'red_pos', ...
        'Position', [x0+dx-120, y0+2*dy+54, x0+dx-40, y0+2*dy+69]);
    add_block('simulink/Signal Routing/From', [mdl '/From_RedVelMS'], ...
        'GotoTag', 'red_vel', ...
        'Position', [x0+dx-120, y0+2*dy+72, x0+dx-40, y0+2*dy+87]);

    % Goto for target select outputs
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_TgtPos'], ...
        'GotoTag', 'tgt_pos', 'TagVisibility', 'global', ...
        'Position', [x0+dx+bw+20, y0+2*dy, x0+dx+bw+100, y0+2*dy+15]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_TgtVel'], ...
        'GotoTag', 'tgt_vel', 'TagVisibility', 'global', ...
        'Position', [x0+dx+bw+20, y0+2*dy+20, x0+dx+bw+100, y0+2*dy+35]);

    % From tags for VEDIC tgt inputs
    add_block('simulink/Signal Routing/From', [mdl '/From_TgtPosV'], ...
        'GotoTag', 'tgt_pos', ...
        'Position', [x0+2*dx-120, y0+dy+110, x0+2*dx-40, y0+dy+125]);
    add_block('simulink/Signal Routing/From', [mdl '/From_TgtVelV'], ...
        'GotoTag', 'tgt_vel', ...
        'Position', [x0+2*dx-120, y0+dy+135, x0+2*dx-40, y0+dy+150]);

    % From tags for FSM target_range input
    add_block('simulink/Signal Routing/From', [mdl '/From_Range_FSM'], ...
        'GotoTag', 'range_val', ...
        'Position', [x0+dx-120, y0+dy+55, x0+dx-40, y0+dy+70]);
    add_block('simulink/Signal Routing/From', [mdl '/From_Det_FSM'], ...
        'GotoTag', 'detected', ...
        'Position', [x0+dx-120, y0+dy+35, x0+dx-40, y0+dy+50]);

    % ── Now connect signal lines ──
    % Clock → Target_Trajectory
    add_line(mdl, 'Clock/1', 'Target_Trajectory/1');

    % Target_Trajectory outputs → Goto tags
    add_line(mdl, 'Target_Trajectory/1', 'Goto_RedPos/1');
    add_line(mdl, 'Target_Trajectory/2', 'Goto_RedVel/1');

    % Sensor inputs from From tags
    add_line(mdl, 'From_BluePosS/1', 'Omni_Sensor/1');
    add_line(mdl, 'From_RedPosS/1', 'Omni_Sensor/2');
    add_line(mdl, 'From_RedVelS/1', 'Omni_Sensor/3');

    % Sensor outputs → Goto tags
    add_line(mdl, 'Omni_Sensor/1', 'Goto_Detected/1');
    add_line(mdl, 'Omni_Sensor/2', 'Goto_EstPos/1');
    add_line(mdl, 'Omni_Sensor/3', 'Goto_EstVel/1');

    % FSM inputs from From tags
    add_line(mdl, 'From_AltFSM/1', 'FSM/1');
    add_line(mdl, 'From_Det_FSM/1', 'FSM/2');
    add_line(mdl, 'From_Range_FSM/1', 'FSM/3');

    % FSM needs dist_from_home — compute from blue_pos
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Dist_Home'], ...
        'Position', [x0+dx-220, y0+dy+75, x0+dx-130, y0+dy+95]);
    dist_code = sprintf([...
        'function d = dist_home(blue_pos)\n' ...
        '%%#codegen\n' ...
        'coder.extrinsic(''slk_dist_home'');\n' ...
        'd = 0;\n' ...
        'd = slk_dist_home(blue_pos);\n']);
    dist_chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Dist_Home']);
    if ~isempty(dist_chart)
        dist_chart.Script = dist_code;
    end
    add_block('simulink/Signal Routing/From', [mdl '/From_BluePosH'], ...
        'GotoTag', 'blue_pos', ...
        'Position', [x0+dx-340, y0+dy+78, x0+dx-260, y0+dy+93]);
    add_line(mdl, 'From_BluePosH/1', 'Dist_Home/1');
    add_line(mdl, 'Dist_Home/1', 'FSM/4');

    % FSM output → Goto
    add_line(mdl, 'FSM/1', 'Goto_FSM/1');

    % Target Select inputs
    add_line(mdl, 'From_DetMS/1', 'Target_Select/1');
    add_line(mdl, 'From_EstPosMS/1', 'Target_Select/2');
    add_line(mdl, 'From_EstVelMS/1', 'Target_Select/3');
    add_line(mdl, 'From_RedPosMS/1', 'Target_Select/4');
    add_line(mdl, 'From_RedVelMS/1', 'Target_Select/5');

    % Target Select outputs → Goto
    add_line(mdl, 'Target_Select/1', 'Goto_TgtPos/1');
    add_line(mdl, 'Target_Select/2', 'Goto_TgtVel/1');

    % VEDIC Guidance inputs
    add_line(mdl, 'From_BluePosV/1', 'VEDIC_Guidance/1');
    add_line(mdl, 'From_BlueVelV/1', 'VEDIC_Guidance/2');
    add_line(mdl, 'From_BlueYawV/1', 'VEDIC_Guidance/3');
    add_line(mdl, 'From_TgtPosV/1', 'VEDIC_Guidance/4');
    add_line(mdl, 'From_TgtVelV/1', 'VEDIC_Guidance/5');
    add_line(mdl, 'From_FSM_V/1', 'VEDIC_Guidance/6');

    % VEDIC Guidance → Drone Dynamics (first 3 outputs: vn, ve, vd)
    % We need to route cmd_vn, cmd_ve, cmd_vd and fsm_mode to dynamics
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_CmdVn'], ...
        'GotoTag', 'cmd_vn', 'TagVisibility', 'global', ...
        'Position', [x0+2*dx+bw+20, y0+dy, x0+2*dx+bw+100, y0+dy+15]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_CmdVe'], ...
        'GotoTag', 'cmd_ve', 'TagVisibility', 'global', ...
        'Position', [x0+2*dx+bw+20, y0+dy+18, x0+2*dx+bw+100, y0+dy+33]);
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_CmdVd'], ...
        'GotoTag', 'cmd_vd', 'TagVisibility', 'global', ...
        'Position', [x0+2*dx+bw+20, y0+dy+36, x0+2*dx+bw+100, y0+dy+51]);

    add_line(mdl, 'VEDIC_Guidance/1', 'Goto_CmdVn/1');
    add_line(mdl, 'VEDIC_Guidance/2', 'Goto_CmdVe/1');
    add_line(mdl, 'VEDIC_Guidance/3', 'Goto_CmdVd/1');

    % Drone Dynamics inputs from From tags
    add_block('simulink/Signal Routing/From', [mdl '/From_CmdVn'], ...
        'GotoTag', 'cmd_vn', ...
        'Position', [x0+3*dx-120, y0+dy+10, x0+3*dx-40, y0+dy+25]);
    add_block('simulink/Signal Routing/From', [mdl '/From_CmdVe'], ...
        'GotoTag', 'cmd_ve', ...
        'Position', [x0+3*dx-120, y0+dy+28, x0+3*dx-40, y0+dy+43]);
    add_block('simulink/Signal Routing/From', [mdl '/From_CmdVd'], ...
        'GotoTag', 'cmd_vd', ...
        'Position', [x0+3*dx-120, y0+dy+46, x0+3*dx-40, y0+dy+61]);

    % Yaw rate = 0 constant for dynamics
    add_block('simulink/Sources/Constant', [mdl '/Zero_YawRate'], ...
        'Value', '0', ...
        'Position', [x0+3*dx-120, y0+dy+80, x0+3*dx-80, y0+dy+95]);

    add_line(mdl, 'From_CmdVn/1', 'Drone_Dynamics/1');
    add_line(mdl, 'From_CmdVe/1', 'Drone_Dynamics/2');
    add_line(mdl, 'From_CmdVd/1', 'Drone_Dynamics/3');
    add_line(mdl, 'Zero_YawRate/1', 'Drone_Dynamics/4');
    add_line(mdl, 'From_FSM_D/1', 'Drone_Dynamics/5');

    % Drone Dynamics outputs → Unit Delay → Goto tags (breaks algebraic loop)
    add_block('simulink/Discrete/Unit Delay', [mdl '/Z_BluePos'], ...
        'InitialCondition', 'blue_pos_0', 'SampleTime', 'dt', ...
        'Position', [x0+3*dx+bw+10, y0+dy-5, x0+3*dx+bw+50, y0+dy+15]);
    add_block('simulink/Discrete/Unit Delay', [mdl '/Z_BlueVel'], ...
        'InitialCondition', '[0;0;0]', 'SampleTime', 'dt', ...
        'Position', [x0+3*dx+bw+10, y0+dy+18, x0+3*dx+bw+50, y0+dy+38]);
    add_block('simulink/Discrete/Unit Delay', [mdl '/Z_BlueYaw'], ...
        'InitialCondition', '0', 'SampleTime', 'dt', ...
        'Position', [x0+3*dx+bw+10, y0+dy+41, x0+3*dx+bw+50, y0+dy+61]);
    add_block('simulink/Discrete/Unit Delay', [mdl '/Z_Alt'], ...
        'InitialCondition', '0', 'SampleTime', 'dt', ...
        'Position', [x0+3*dx+bw+10, y0+dy+64, x0+3*dx+bw+50, y0+dy+84]);

    add_line(mdl, 'Drone_Dynamics/1', 'Z_BluePos/1');
    add_line(mdl, 'Drone_Dynamics/2', 'Z_BlueVel/1');
    add_line(mdl, 'Drone_Dynamics/3', 'Z_BlueYaw/1');
    add_line(mdl, 'Drone_Dynamics/4', 'Z_Alt/1');

    add_line(mdl, 'Z_BluePos/1', 'Goto_BluePosA/1');
    add_line(mdl, 'Z_BlueVel/1', 'Goto_BlueVel/1');
    add_line(mdl, 'Z_BlueYaw/1', 'Goto_BlueYaw/1');
    add_line(mdl, 'Z_Alt/1', 'Goto_Altitude/1');

    % Range calc inputs
    add_line(mdl, 'From_BluePosR/1', 'Range_Calc/1');
    add_line(mdl, 'From_RedPosR/1', 'Range_Calc/2');

    % Range calc outputs → Goto
    add_line(mdl, 'Range_Calc/1', 'Goto_Range/1');
    add_line(mdl, 'Range_Calc/2', 'Goto_Intercept/1');

    % Scopes from From tags
    add_line(mdl, 'From_Range_Scope/1', 'Range_Scope/1');
    add_line(mdl, 'From_Alt_Scope/1', 'Altitude_Scope/1');
    add_line(mdl, 'From_FSM_Scope/1', 'FSM_Scope/1');

    % Stop on intercept
    add_line(mdl, 'From_Intercept_Stop/1', 'Stop_On_Intercept/1');

    % Logging connections
    add_block('simulink/Signal Routing/From', [mdl '/From_Range_Log'], ...
        'GotoTag', 'range_val', ...
        'Position', [x0+4*dx+60, y0+5, x0+4*dx+78, y0+20]);
    add_line(mdl, 'From_Range_Log/1', 'Log_Range/1');

    add_block('simulink/Signal Routing/From', [mdl '/From_BluePos_Log'], ...
        'GotoTag', 'blue_pos', ...
        'Position', [x0+4*dx+60, y0+45, x0+4*dx+78, y0+60]);
    add_line(mdl, 'From_BluePos_Log/1', 'Log_BluePosN/1');

    add_block('simulink/Signal Routing/From', [mdl '/From_RedPos_Log'], ...
        'GotoTag', 'red_pos', ...
        'Position', [x0+4*dx+60, y0+85, x0+4*dx+78, y0+100]);
    add_line(mdl, 'From_RedPos_Log/1', 'Log_RedPosN/1');

    add_block('simulink/Signal Routing/From', [mdl '/From_FSM_Log'], ...
        'GotoTag', 'fsm_mode', ...
        'Position', [x0+4*dx+60, y0+125, x0+4*dx+78, y0+140]);
    add_line(mdl, 'From_FSM_Log/1', 'Log_FSM/1');

    % Velocity cmd scope — use a Mux
    add_block('simulink/Signal Routing/From', [mdl '/From_CmdVn_Scope'], ...
        'GotoTag', 'cmd_vn', ...
        'Position', [x0+4*dx-100, y0+182, x0+4*dx-50, y0+197]);
    add_block('simulink/Signal Routing/From', [mdl '/From_CmdVe_Scope'], ...
        'GotoTag', 'cmd_ve', ...
        'Position', [x0+4*dx-100, y0+199, x0+4*dx-50, y0+214]);
    add_block('simulink/Signal Routing/From', [mdl '/From_CmdVd_Scope'], ...
        'GotoTag', 'cmd_vd', ...
        'Position', [x0+4*dx-100, y0+216, x0+4*dx-50, y0+231]);
    add_block('simulink/Commonly Used Blocks/Mux', [mdl '/Vel_Mux'], ...
        'Inputs', '3', ...
        'Position', [x0+4*dx-40, y0+182, x0+4*dx-35, y0+231]);
    add_line(mdl, 'From_CmdVn_Scope/1', 'Vel_Mux/1');
    add_line(mdl, 'From_CmdVe_Scope/1', 'Vel_Mux/2');
    add_line(mdl, 'From_CmdVd_Scope/1', 'Vel_Mux/3');
    add_line(mdl, 'Vel_Mux/1', 'Velocity_Scope/1');

    %% ════════════════════════════════════════════
    %  ADD TITLE ANNOTATION
    %  ════════════════════════════════════════════
    add_block('built-in/Note', [mdl '/Title'], ...
        'Position', [x0, y0-60, x0+500, y0-30], ...
        'Text', 'VEDIC Dogfight Simulation (Version A: MATLAB Function Blocks)', ...
        'FontSize', 14, 'FontWeight', 'bold');

    %% ════════════════════════════════════════════
    %  SAVE MODEL
    %  ════════════════════════════════════════════
    save_system(mdl, fullfile(pwd, [mdl '.slx']));

    fprintf('✓ Model saved: %s.slx\n', mdl);
    fprintf('  To run: vedic_simulink_init; sim(''%s'');\n', mdl);
    fprintf('  Or press the green Play button in Simulink.\n');
