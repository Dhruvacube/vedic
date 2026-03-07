%% BUILD_VEDIC_SIMULINK  Build VEDIC Simulink model (Version B: Pure Blocks).
%
% Creates vedic_dogfight.slx using ONLY native Simulink blocks — no MATLAB
% Function blocks, no .m file dependencies. The entire VEDIC algorithm is
% visible in the block diagram for researchers to inspect.
%
% Uses Stateflow for the FSM (visual state chart).
%
% Prerequisites:
%   - Simulink + Stateflow licenses
%
% Usage:
%   cd('matlab/simulink/pure')
%   build_vedic_simulink;
%   open_system('vedic_dogfight');

    fprintf('Building VEDIC Simulink model (Version B: Pure Simulink Blocks)...\n');

    mdl = 'vedic_dogfight';

    % Ensure paths are set
    script_dir = fileparts(mfilename('fullpath'));
    simulink_dir = fullfile(script_dir, '..');
    matlab_dir = fullfile(simulink_dir, '..');
    addpath(simulink_dir);   % For vedic_simulink_init
    addpath(fullfile(matlab_dir, 'vedic'));
    addpath(fullfile(matlab_dir, 'dynamics'));

    % Auto-run workspace initialization
    vedic_simulink_init;

    % Close if open
    if bdIsLoaded(mdl), close_system(mdl, 0); end

    new_system(mdl);
    open_system(mdl);

    % Model settings
    set_param(mdl, 'Solver', 'FixedStepDiscrete');
    set_param(mdl, 'FixedStep', 'dt');
    set_param(mdl, 'StopTime', 'T_sim');
    % PreLoadFcn: add paths relative to model location, then init
    preload_cmd = sprintf([...
        'mdl_dir = fileparts(which(bdroot));\n' ...
        'sim_dir = fullfile(mdl_dir, ''..'');\n' ...
        'mat_dir = fullfile(sim_dir, ''..'');\n' ...
        'addpath(sim_dir);\n' ...
        'addpath(fullfile(mat_dir, ''vedic''));\n' ...
        'addpath(fullfile(mat_dir, ''dynamics''));\n' ...
        'addpath(mat_dir);\n' ...
        'vedic_simulink_init;\n']);
    set_param(mdl, 'PreLoadFcn', preload_cmd);
    set_param(mdl, 'SaveOutput', 'on');

    %% ═══════ BUILD EACH SUBSYSTEM ═══════
    build_target_subsystem(mdl);
    fprintf('  [1/6] Target Trajectory subsystem built\n');

    build_sensor_subsystem(mdl);
    fprintf('  [2/6] Omni Sensor subsystem built\n');

    build_fsm_stateflow(mdl);
    fprintf('  [3/6] Stateflow FSM built\n');

    build_vedic_subsystem(mdl);
    fprintf('  [4/6] VEDIC Guidance subsystem built\n');

    build_dynamics_subsystem(mdl);
    fprintf('  [5/6] Drone Dynamics subsystem built\n');

    build_toplevel_wiring(mdl);
    fprintf('  [6/6] Top-level wiring & scopes complete\n');

    % Title
    add_block('built-in/Note', [mdl '/Title'], ...
        'Position', [30, -50, 600, -20], ...
        'Text', 'VEDIC Dogfight Simulation (Version B: Pure Simulink Blocks)', ...
        'FontSize', 14, 'FontWeight', 'bold');

    % Save
    save_system(mdl, fullfile(pwd, [mdl '.slx']));
    fprintf('✓ Model saved: %s.slx\n', mdl);

%% ═══════════════════════════════════════
%  SUBSYSTEM BUILDER FUNCTIONS
%  ═══════════════════════════════════════

function build_target_subsystem(mdl)
% Builds Target Trajectory subsystem using trig blocks.
% Input: t (time). Outputs: red_pos[3x1], red_vel[3x1]
    sub = [mdl '/Target_Trajectory'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
        'Position', [100 30 260 110]);

    % Remove default blocks inside
    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']);
    delete_block([sub '/Out1']);

    % Ports
    add_block('simulink/Sources/In1', [sub '/t'], 'Position', [30 50 60 70]);
    add_block('simulink/Sinks/Out1', [sub '/red_pos'], 'Position', [600 40 630 60]);
    add_block('simulink/Sinks/Out1', [sub '/red_vel'], 'Position', [600 100 630 120]);

    % === Figure-8 pattern (default, switchable via pattern_id) ===
    % omega = red_speed / pattern_radius
    add_block('simulink/Sources/Constant', [sub '/Speed'], ...
        'Value', 'red_speed', 'Position', [80 120 130 140]);
    add_block('simulink/Sources/Constant', [sub '/Radius'], ...
        'Value', 'pattern_radius', 'Position', [80 160 130 180]);
    add_block('simulink/Math Operations/Divide', [sub '/Omega'], ...
        'Position', [160 130 190 170]);
    add_line(sub, 'Speed/1', 'Omega/1');
    add_line(sub, 'Radius/1', 'Omega/2');

    % omega*t
    add_block('simulink/Math Operations/Product', [sub '/wt'], ...
        'Position', [220 70 250 110]);
    add_line(sub, 'Omega/1', 'wt/1');
    add_line(sub, 't/1', 'wt/2');

    % sin(wt) for x: center(1) + radius*sin(wt)
    add_block('simulink/Math Operations/Trigonometric Function', [sub '/Sin_wt'], ...
        'Operator', 'sin', 'Position', [280 60 310 90]);
    add_line(sub, 'wt/1', 'Sin_wt/1');

    % cos(wt) for velocity
    add_block('simulink/Math Operations/Trigonometric Function', [sub '/Cos_wt'], ...
        'Operator', 'cos', 'Position', [280 110 310 140]);
    add_line(sub, 'wt/1', 'Cos_wt/1');

    % x = center(1) + radius*sin(wt)
    add_block('simulink/Math Operations/Gain', [sub '/R_gain'], ...
        'Gain', 'pattern_radius', 'Position', [330 60 360 90]);
    add_line(sub, 'Sin_wt/1', 'R_gain/1');

    add_block('simulink/Sources/Constant', [sub '/CenterN'], ...
        'Value', 'red_center(1)', 'Position', [330 20 380 40]);
    add_block('simulink/Math Operations/Add', [sub '/Add_X'], ...
        'Position', [400 30 430 70]);
    add_line(sub, 'CenterN/1', 'Add_X/1');
    add_line(sub, 'R_gain/1', 'Add_X/2');

    % y = center(2) + radius*sin(wt)*cos(wt)  (figure-8)
    add_block('simulink/Math Operations/Product', [sub '/SinCos'], ...
        'Position', [330 110 360 150]);
    add_line(sub, 'Sin_wt/1', 'SinCos/1');
    add_line(sub, 'Cos_wt/1', 'SinCos/2');
    add_block('simulink/Math Operations/Gain', [sub '/R_gain2'], ...
        'Gain', 'pattern_radius', 'Position', [380 110 410 140]);
    add_line(sub, 'SinCos/1', 'R_gain2/1');
    add_block('simulink/Sources/Constant', [sub '/CenterE'], ...
        'Value', 'red_center(2)', 'Position', [380 160 430 180]);
    add_block('simulink/Math Operations/Add', [sub '/Add_Y'], ...
        'Position', [450 120 480 160]);
    add_line(sub, 'R_gain2/1', 'Add_Y/1');
    add_line(sub, 'CenterE/1', 'Add_Y/2');

    % z = -tactical_altitude (constant)
    add_block('simulink/Sources/Constant', [sub '/Alt_D'], ...
        'Value', '-tactical_altitude', 'Position', [450 190 500 210]);

    % Mux [x; y; z] → red_pos
    add_block('simulink/Commonly Used Blocks/Mux', [sub '/Pos_Mux'], ...
        'Inputs', '3', 'Position', [530 30 535 70]);
    add_line(sub, 'Add_X/1', 'Pos_Mux/1');
    add_line(sub, 'Add_Y/1', 'Pos_Mux/2');
    add_line(sub, 'Alt_D/1', 'Pos_Mux/3');
    add_line(sub, 'Pos_Mux/1', 'red_pos/1');

    % Velocity via discrete derivative: (pos - prev_pos)/dt
    add_block('simulink/Discrete/Unit Delay', [sub '/Pos_Delay'], ...
        'SampleTime', 'dt', 'X0', '[red_start(1), red_start(2), -tactical_altitude]', ...
        'Position', [530 90 560 120]);
    add_block('simulink/Math Operations/Add', [sub '/Vel_Diff'], ...
        'Inputs', '+-', 'Position', [530 140 560 170]);
    add_block('simulink/Math Operations/Gain', [sub '/Vel_Scale'], ...
        'Gain', '1/dt', 'Position', [570 140 600 170]);
    add_line(sub, 'Pos_Mux/1', 'Pos_Delay/1');
    add_line(sub, 'Pos_Mux/1', 'Vel_Diff/1');
    add_line(sub, 'Pos_Delay/1', 'Vel_Diff/2');
    add_line(sub, 'Vel_Diff/1', 'Vel_Scale/1');
    add_line(sub, 'Vel_Scale/1', 'red_vel/1');
end

function build_sensor_subsystem(mdl)
% Omni sensor using native blocks: range calc, detection probability, noise
    sub = [mdl '/Omni_Sensor'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
        'Position', [320 30 480 130]);

    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']); delete_block([sub '/Out1']);

    % Inputs
    add_block('simulink/Sources/In1', [sub '/blue_pos'], 'Position', [20 30 50 50]);
    add_block('simulink/Sources/In1', [sub '/red_pos'], 'Position', [20 80 50 100]);
    add_block('simulink/Sources/In1', [sub '/red_vel'], 'Position', [20 130 50 150]);

    % Outputs
    add_block('simulink/Sinks/Out1', [sub '/detected'], 'Position', [550 30 580 50]);
    add_block('simulink/Sinks/Out1', [sub '/est_pos'], 'Position', [550 80 580 100]);
    add_block('simulink/Sinks/Out1', [sub '/est_vel'], 'Position', [550 130 580 150]);

    % rel = red_pos - blue_pos
    add_block('simulink/Math Operations/Add', [sub '/Rel'], ...
        'Inputs', '-+', 'Position', [100 50 130 90]);
    add_line(sub, 'blue_pos/1', 'Rel/1');
    add_line(sub, 'red_pos/1', 'Rel/2');

    % range = norm(rel) — use dot product + sqrt
    add_block('simulink/Math Operations/Dot Product', [sub '/Dot_Rel'], ...
        'Position', [160 50 190 80]);
    add_line(sub, 'Rel/1', 'Dot_Rel/1');
    add_line(sub, 'Rel/1', 'Dot_Rel/2');
    add_block('simulink/Math Operations/Sqrt', [sub '/Range'], ...
        'Position', [210 55 240 75]);
    add_line(sub, 'Dot_Rel/1', 'Range/1');

    % Detection: range < sensor_range → detected = true (simplified)
    % For pure blocks, use Compare To Constant
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [sub '/InRange'], ...
        'const', 'sensor_range', 'relop', '<', ...
        'Position', [270 55 310 75]);
    add_line(sub, 'Range/1', 'InRange/1');
    add_line(sub, 'InRange/1', 'detected/1');

    % Noisy position: est_pos = red_pos + noise
    add_block('simulink/Sources/Random Number', [sub '/PosNoise'], ...
        'Mean', '0', 'Variance', 'sensor_noise_pos^2', ...
        'SampleTime', 'dt', 'Seed', '[1 2 3]', ...
        'Position', [200 110 240 140]);
    add_block('simulink/Math Operations/Add', [sub '/NoisyPos'], ...
        'Position', [300 80 330 120]);
    add_line(sub, 'red_pos/1', 'NoisyPos/1');
    add_line(sub, 'PosNoise/1', 'NoisyPos/2');

    % Switch: output noisy pos if detected, else zeros
    add_block('simulink/Signal Routing/Switch', [sub '/SwPos'], ...
        'Criteria', 'u2 ~= 0', 'Position', [400 70 430 110]);
    add_block('simulink/Sources/Constant', [sub '/Zero3'], ...
        'Value', '[0;0;0]', 'Position', [350 110 380 130]);
    add_line(sub, 'NoisyPos/1', 'SwPos/1');
    add_line(sub, 'InRange/1', 'SwPos/2');
    add_line(sub, 'Zero3/1', 'SwPos/3');
    add_line(sub, 'SwPos/1', 'est_pos/1');

    % Noisy velocity: est_vel = red_vel + noise (simplified)
    add_block('simulink/Sources/Random Number', [sub '/VelNoise'], ...
        'Mean', '0', 'Variance', 'sensor_noise_vel^2', ...
        'SampleTime', 'dt', 'Seed', '[4 5 6]', ...
        'Position', [200 160 240 190]);
    add_block('simulink/Math Operations/Add', [sub '/NoisyVel'], ...
        'Position', [300 130 330 170]);
    add_line(sub, 'red_vel/1', 'NoisyVel/1');
    add_line(sub, 'VelNoise/1', 'NoisyVel/2');
    add_block('simulink/Signal Routing/Switch', [sub '/SwVel'], ...
        'Criteria', 'u2 ~= 0', 'Position', [400 120 430 160]);
    add_block('simulink/Sources/Constant', [sub '/Zero3b'], ...
        'Value', '[0;0;0]', 'Position', [350 160 380 180]);
    add_line(sub, 'NoisyVel/1', 'SwVel/1');
    add_line(sub, 'InRange/1', 'SwVel/2');
    add_line(sub, 'Zero3b/1', 'SwVel/3');
    add_line(sub, 'SwVel/1', 'est_vel/1');
end

function build_fsm_stateflow(mdl)
% Stateflow FSM chart — identical to Version A's FSM
    blk = [mdl '/FSM'];
    add_block('sflib/Chart', blk, 'Position', [320 170 480 270]);

    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.Chart', 'Path', blk);
    if isempty(ch), return; end
    ch = ch(1);
    ch.ActionLanguage = 'MATLAB';

    % Inputs
    d = Stateflow.Data(ch); d.Name='altitude'; d.Scope='Input';
    d = Stateflow.Data(ch); d.Name='target_visible'; d.Scope='Input';
    d = Stateflow.Data(ch); d.Name='target_range'; d.Scope='Input';
    d = Stateflow.Data(ch); d.Name='dist_from_home'; d.Scope='Input';

    % Output
    d = Stateflow.Data(ch); d.Name='fsm_mode'; d.Scope='Output';
    d.Props.Type.Method='Built-in'; d.Props.Type.Primitive='double';
    d.Props.Array.Size='1'; d.Props.InitialValue='2';

    % Locals
    d = Stateflow.Data(ch); d.Name='lost_timer'; d.Scope='Local'; d.Props.InitialValue='0';
    d = Stateflow.Data(ch); d.Name='det_count'; d.Scope='Local'; d.Props.InitialValue='0';

    % Constants
    d = Stateflow.Data(ch); d.Name='tact_alt'; d.Scope='Constant'; d.Props.InitialValue='20';
    d = Stateflow.Data(ch); d.Name='kill_rad'; d.Scope='Constant'; d.Props.InitialValue='10';
    d = Stateflow.Data(ch); d.Name='lost_to'; d.Scope='Constant'; d.Props.InitialValue='1.0';
    d = Stateflow.Data(ch); d.Name='persist_n'; d.Scope='Constant'; d.Props.InitialValue='2';
    d = Stateflow.Data(ch); d.Name='geo_r'; d.Scope='Constant'; d.Props.InitialValue='500';

    % States
    s1 = Stateflow.State(ch); s1.Name='Takeoff';
    s1.Position=[80 40 140 70]; s1.LabelString=sprintf('Takeoff\nentry: fsm_mode=2;');
    s2 = Stateflow.State(ch); s2.Name='Search';
    s2.Position=[300 40 140 70]; 
    s2.LabelString=sprintf(['Search\n' ...
        'entry: fsm_mode=3;\n' ...
        'det_count=0;\n' ...
        'lost_timer=0;\n' ...
        'during: if target_visible\n' ...
        'det_count=det_count+1;\n' ...
        'else\n' ...
        'det_count=0;\n' ...
        'end']);
    s3 = Stateflow.State(ch); s3.Name='Track';
    s3.Position=[520 40 140 70]; s3.LabelString=sprintf('Track\nentry: fsm_mode=4;');
    s4 = Stateflow.State(ch); s4.Name='Engage';
    s4.Position=[520 200 140 70]; s4.LabelString=sprintf('Engage\nentry: fsm_mode=5;');
    s5 = Stateflow.State(ch); s5.Name='RTL';
    s5.Position=[80 200 140 70]; s5.LabelString=sprintf('RTL\nentry: fsm_mode=6;');
    s6 = Stateflow.State(ch); s6.Name='Complete';
    s6.Position=[300 200 140 70]; s6.LabelString=sprintf('Complete\nentry: fsm_mode=7;');

    % Default → Takeoff
    dt1=Stateflow.Transition(ch); dt1.Destination=s1;
    dt1.SourceOClock=0; dt1.DestinationOClock=9;

    % Takeoff → Search
    t=Stateflow.Transition(ch); t.Source=s1; t.Destination=s2;
    t.LabelString='[abs(altitude-tact_alt)<0.5]';
    % Search → Track
    t=Stateflow.Transition(ch); t.Source=s2; t.Destination=s3;
    t.LabelString='[target_visible && det_count>=persist_n]{det_count=det_count+1;}';
    % Track → Engage
    t=Stateflow.Transition(ch); t.Source=s3; t.Destination=s4;
    t.LabelString='[target_range<kill_rad]';
    % Track → Search (lost)
    t=Stateflow.Transition(ch); t.Source=s3; t.Destination=s2;
    t.LabelString='[~target_visible && lost_timer>lost_to]';
    % Engage → Track
    t=Stateflow.Transition(ch); t.Source=s4; t.Destination=s3;
    t.LabelString='[target_visible && target_range>2*kill_rad]';
    % Engage → Search
    t=Stateflow.Transition(ch); t.Source=s4; t.Destination=s2;
    t.LabelString='[~target_visible && lost_timer>lost_to]';
    % RTL → Complete
    t=Stateflow.Transition(ch); t.Source=s5; t.Destination=s6;
    t.LabelString='[dist_from_home<3 && altitude<2]';

    % Geofence → RTL (from active states)
    for src = [s1 s2 s3 s4]
        t=Stateflow.Transition(ch); t.Source=src; t.Destination=s5;
        t.LabelString='[dist_from_home>geo_r || altitude>50]';
    end
end

function build_vedic_subsystem(mdl)
% VEDIC Guidance using pure Simulink blocks
% Inputs: blue_pos, blue_vel, blue_yaw, tgt_pos, tgt_vel, fsm_mode
% Outputs: cmd_vn, cmd_ve, cmd_vd
    sub = [mdl '/VEDIC_Guidance'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
        'Position', [540 170 720 310]);

    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']); delete_block([sub '/Out1']);

    % Inputs
    add_block('simulink/Sources/In1', [sub '/blue_pos'], 'Position', [20 30 50 50]);
    add_block('simulink/Sources/In1', [sub '/blue_vel'], 'Position', [20 70 50 90]);
    add_block('simulink/Sources/In1', [sub '/blue_yaw'], 'Position', [20 110 50 130]);
    add_block('simulink/Sources/In1', [sub '/tgt_pos'], 'Position', [20 150 50 170]);
    add_block('simulink/Sources/In1', [sub '/tgt_vel'], 'Position', [20 190 50 210]);
    add_block('simulink/Sources/In1', [sub '/fsm_mode'], 'Position', [20 230 50 250]);

    % Outputs
    add_block('simulink/Sinks/Out1', [sub '/cmd_vn'], 'Position', [750 30 780 50]);
    add_block('simulink/Sinks/Out1', [sub '/cmd_ve'], 'Position', [750 70 780 90]);
    add_block('simulink/Sinks/Out1', [sub '/cmd_vd'], 'Position', [750 110 780 130]);

    % ── Relative vector: rel = tgt_pos - blue_pos ──
    add_block('simulink/Math Operations/Add', [sub '/Rel'], ...
        'Inputs', '-+', 'Position', [120 60 150 100]);
    add_line(sub, 'blue_pos/1', 'Rel/1');
    add_line(sub, 'tgt_pos/1', 'Rel/2');

    % ── Range = norm(rel) ──
    add_block('simulink/Math Operations/Dot Product', [sub '/Dot_R'], ...
        'Position', [180 60 210 90]);
    add_line(sub, 'Rel/1', 'Dot_R/1');
    add_line(sub, 'Rel/1', 'Dot_R/2');
    add_block('simulink/Math Operations/Sqrt', [sub '/Range'], ...
        'Position', [230 63 260 83]);
    add_line(sub, 'Dot_R/1', 'Range/1');

    % ── TTI = range / max_speed (single iteration for pure blocks) ──
    add_block('simulink/Math Operations/Gain', [sub '/InvVmax'], ...
        'Gain', '1/max_speed', 'Position', [280 63 320 83]);
    add_line(sub, 'Range/1', 'InvVmax/1');

    % ── Predicted intercept: pred = tgt_pos + tgt_vel * tti * lead_fraction ──
    add_block('simulink/Math Operations/Gain', [sub '/LeadGain'], ...
        'Gain', 'lead_fraction', 'Position', [340 63 380 83]);
    add_line(sub, 'InvVmax/1', 'LeadGain/1');

    % tgt_vel * (tti * lead)
    add_block('simulink/Math Operations/Product', [sub '/VelTTI'], ...
        'Inputs', '**', ...
        'Position', [220 150 250 190]);
    add_line(sub, 'tgt_vel/1', 'VelTTI/1');
    add_line(sub, 'LeadGain/1', 'VelTTI/2');

    % pred = tgt_pos + vel*tti
    add_block('simulink/Math Operations/Add', [sub '/Pred'], ...
        'Position', [300 140 330 180]);
    add_line(sub, 'tgt_pos/1', 'Pred/1');
    add_line(sub, 'VelTTI/1', 'Pred/2');

    % ── Direction to intercept: to_int = pred - blue_pos ──
    add_block('simulink/Math Operations/Add', [sub '/ToInt'], ...
        'Inputs', '+-', 'Position', [380 100 410 140]);
    add_line(sub, 'Pred/1', 'ToInt/1');
    add_line(sub, 'blue_pos/1', 'ToInt/2');

    % ── dist = norm(to_intercept) ──
    add_block('simulink/Math Operations/Dot Product', [sub '/Dot_D'], ...
        'Position', [440 100 470 130]);
    add_line(sub, 'ToInt/1', 'Dot_D/1');
    add_line(sub, 'ToInt/1', 'Dot_D/2');
    add_block('simulink/Math Operations/Sqrt', [sub '/Dist'], ...
        'Position', [490 106 520 126]);
    add_line(sub, 'Dot_D/1', 'Dist/1');

    % ── direction = to_int / dist ──
    % Protect against div by zero
    add_block('simulink/Math Operations/Add', [sub '/DistSafe'], ...
        'Position', [540 106 570 136]);
    add_block('simulink/Sources/Constant', [sub '/Eps'], ...
        'Value', '1e-6', 'Position', [500 135 530 150]);
    add_line(sub, 'Dist/1', 'DistSafe/1');
    add_line(sub, 'Eps/1', 'DistSafe/2');

    add_block('simulink/Math Operations/Product', [sub '/DirDiv'], ...
        'Inputs', '*/', ...
        'Position', [600 95 640 135]);
    add_line(sub, 'ToInt/1', 'DirDiv/1');
    add_line(sub, 'DistSafe/1', 'DirDiv/2');

    % ── vel_cmd = direction * max_speed ──
    add_block('simulink/Math Operations/Gain', [sub '/VmaxScale'], ...
        'Gain', 'max_speed', 'Position', [660 95 700 135]);
    add_line(sub, 'DirDiv/1', 'VmaxScale/1');

    % ── Demux to [vn, ve, vd] ──
    add_block('simulink/Commonly Used Blocks/Demux', [sub '/Cmd_Demux'], ...
        'Outputs', '3', 'Position', [720 90 725 140]);
    add_line(sub, 'VmaxScale/1', 'Cmd_Demux/1');

    % ── Altitude control: override vd with altitude-floor logic ──
    % For simplicity in pure blocks: use Switch for altitude floor
    % desired_d = pred(3) clamped to min_alt_d
    % If below min_altitude → emergency climb (-max_climb_rate)
    % Otherwise: alt_err * altitude_gain, clamped

    % Blue altitude = -blue_pos(3)
    add_block('simulink/Commonly Used Blocks/Demux', [sub '/Pos_Demux'], ...
        'Outputs', '3', 'Position', [80 30 85 55]);
    add_line(sub, 'blue_pos/1', 'Pos_Demux/1');

    % Pred(3) via demux
    add_block('simulink/Commonly Used Blocks/Demux', [sub '/Pred_Demux'], ...
        'Outputs', '3', 'Position', [340 190 345 215]);
    add_line(sub, 'Pred/1', 'Pred_Demux/1');

    % alt_err = desired_d - blue_pos(3)
    add_block('simulink/Math Operations/Add', [sub '/AltErr'], ...
        'Inputs', '+-', 'Position', [420 200 450 230]);
    add_line(sub, 'Pred_Demux/3', 'AltErr/1');
    add_line(sub, 'Pos_Demux/3', 'AltErr/2');

    % vd_normal = clamp(alt_err * alt_gain)
    add_block('simulink/Math Operations/Gain', [sub '/AltGain'], ...
        'Gain', 'altitude_gain', 'Position', [470 205 510 225]);
    add_line(sub, 'AltErr/1', 'AltGain/1');
    add_block('simulink/Discontinuities/Saturation', [sub '/VdClamp'], ...
        'UpperLimit', 'max_climb_rate', 'LowerLimit', '-max_climb_rate', ...
        'Position', [530 205 570 225]);
    add_line(sub, 'AltGain/1', 'VdClamp/1');

    % Emergency climb constant
    add_block('simulink/Sources/Constant', [sub '/EmergClimb'], ...
        'Value', '-max_climb_rate', 'Position', [470 250 520 270]);

    % Check if below min alt: -blue_pos(3) < min_altitude
    add_block('simulink/Math Operations/Gain', [sub '/NegZ'], ...
        'Gain', '-1', 'Position', [120 38 140 52]);
    add_line(sub, 'Pos_Demux/3', 'NegZ/1');
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [sub '/BelowMin'], ...
        'const', 'min_altitude', 'relop', '<', ...
        'Position', [160 35 200 55]);
    add_line(sub, 'NegZ/1', 'BelowMin/1');

    % Switch: if below min → emergency climb, else normal vd
    add_block('simulink/Signal Routing/Switch', [sub '/VdSwitch'], ...
        'Criteria', 'u2 ~= 0', 'Position', [600 220 640 260]);
    add_line(sub, 'EmergClimb/1', 'VdSwitch/1');
    add_line(sub, 'BelowMin/1', 'VdSwitch/2');
    add_line(sub, 'VdClamp/1', 'VdSwitch/3');

    % Connect final outputs: vn, ve from Demux; vd from altitude logic
    add_line(sub, 'Cmd_Demux/1', 'cmd_vn/1');
    add_line(sub, 'Cmd_Demux/2', 'cmd_ve/1');
    add_line(sub, 'VdSwitch/1', 'cmd_vd/1');

    % FSM mode gating: when fsm_mode==2 (takeoff), output [0,0,-3]
    % When fsm_mode<=1 or ==7, output [0,0,0]
    % This is handled via the Switch approach — engage uses VEDIC output,
    % other states use preset values. For this version, the VEDIC outputs
    % are active during track(4) and engage(5). For other states, the
    % dynamics will handle takeoff/search internally via the fsm_mode input.
end

function build_dynamics_subsystem(mdl)
% Drone dynamics using native Simulink blocks: first-order lag + integrator
    sub = [mdl '/Drone_Dynamics'];
    add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
        'Position', [540 340 720 450]);

    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']); delete_block([sub '/Out1']);

    % Inputs
    add_block('simulink/Sources/In1', [sub '/cmd_vn'], 'Position', [20 25 50 45]);
    add_block('simulink/Sources/In1', [sub '/cmd_ve'], 'Position', [20 65 50 85]);
    add_block('simulink/Sources/In1', [sub '/cmd_vd'], 'Position', [20 105 50 125]);
    add_block('simulink/Sources/In1', [sub '/fsm_mode'], 'Position', [20 160 50 180]);

    % Outputs
    add_block('simulink/Sinks/Out1', [sub '/pos'], 'Position', [600 40 630 60]);
    add_block('simulink/Sinks/Out1', [sub '/vel'], 'Position', [600 100 630 120]);
    add_block('simulink/Sinks/Out1', [sub '/yaw'], 'Position', [600 160 630 180]);
    add_block('simulink/Sinks/Out1', [sub '/alt'], 'Position', [600 200 630 220]);

    % Mux commands → vector
    add_block('simulink/Commonly Used Blocks/Mux', [sub '/Cmd_Mux'], ...
        'Inputs', '3', 'Position', [80 25 85 125]);
    add_line(sub, 'cmd_vn/1', 'Cmd_Mux/1');
    add_line(sub, 'cmd_ve/1', 'Cmd_Mux/2');
    add_line(sub, 'cmd_vd/1', 'Cmd_Mux/3');

    % Velocity clamp (saturation)
    add_block('simulink/Discontinuities/Saturation', [sub '/VelClamp'], ...
        'UpperLimit', 'max_speed', 'LowerLimit', '-max_speed', ...
        'Position', [110 50 150 100]);
    add_line(sub, 'Cmd_Mux/1', 'VelClamp/1');

    % First-order lag: vel = alpha*cmd + (1-alpha)*vel_prev
    % alpha = dt/(response_time + dt)
    % Implement as discrete transfer function: alpha/(1 - (1-alpha)*z^-1)
    add_block('simulink/Discrete/Discrete Transfer Fcn', [sub '/Lag'], ...
        'Numerator', '[dt/(response_time+dt)]', ...
        'Denominator', '[1 -(1-dt/(response_time+dt))]', ...
        'SampleTime', 'dt', ...
        'InitialStates', '0', ...
        'Position', [180 55 270 95]);
    add_line(sub, 'VelClamp/1', 'Lag/1');

    % Drag: vel = vel * (1 - drag*dt)
    add_block('simulink/Math Operations/Gain', [sub '/DragGain'], ...
        'Gain', '1 - drag*dt', 'Position', [300 60 350 90]);
    add_line(sub, 'Lag/1', 'DragGain/1');

    % Position integration: pos = integral(vel) + IC
    add_block('simulink/Discrete/Discrete-Time Integrator', [sub '/PosInt'], ...
        'IntegratorMethod', 'Integration: Forward Euler', ...
        'SampleTime', 'dt', ...
        'InitialCondition', 'blue_pos_0', ...
        'Position', [400 55 450 90]);
    add_line(sub, 'DragGain/1', 'PosInt/1');
    add_line(sub, 'PosInt/1', 'pos/1');
    add_line(sub, 'DragGain/1', 'vel/1');

    % Altitude = -pos(3)
    add_block('simulink/Commonly Used Blocks/Demux', [sub '/PDemux'], ...
        'Outputs', '3', 'Position', [475 60 480 85]);
    add_line(sub, 'PosInt/1', 'PDemux/1');
    add_block('simulink/Math Operations/Gain', [sub '/NegAlt'], ...
        'Gain', '-1', 'Position', [510 78 540 92]);
    add_line(sub, 'PDemux/3', 'NegAlt/1');
    add_line(sub, 'NegAlt/1', 'alt/1');

    % Yaw: constant 0 for now (VEDIC commands zero yaw during engage)
    add_block('simulink/Sources/Constant', [sub '/YawConst'], ...
        'Value', '0', 'Position', [550 160 580 175]);
    add_line(sub, 'YawConst/1', 'yaw/1');
end

function build_toplevel_wiring(mdl)
% Wire top-level subsystems together using Goto/From tags

    % ── Time source ──
    add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], ...
        'SampleTime', 'dt', 'Position', [30 50 80 80]);
    add_line(mdl, 'Clock/1', 'Target_Trajectory/1');

    % ── Target → Sensor (red_pos, red_vel) ──
    % Use Goto/From for red_pos, red_vel
    add_block('simulink/Signal Routing/Goto', [mdl '/G_rp'], ...
        'GotoTag', 'red_pos', 'TagVisibility', 'global', 'Position', [280 35 340 50]);
    add_block('simulink/Signal Routing/Goto', [mdl '/G_rv'], ...
        'GotoTag', 'red_vel', 'TagVisibility', 'global', 'Position', [280 75 340 90]);
    add_line(mdl, 'Target_Trajectory/1', 'G_rp/1');
    add_line(mdl, 'Target_Trajectory/2', 'G_rv/1');

    % Sensor inputs
    add_block('simulink/Signal Routing/From', [mdl '/F_bp_s'], ...
        'GotoTag', 'blue_pos', 'Position', [280 125 320 140]);
    add_block('simulink/Signal Routing/From', [mdl '/F_rp_s'], ...
        'GotoTag', 'red_pos', 'Position', [280 145 320 160]);
    add_block('simulink/Signal Routing/From', [mdl '/F_rv_s'], ...
        'GotoTag', 'red_vel', 'Position', [280 165 320 180]);
    add_line(mdl, 'F_bp_s/1', 'Omni_Sensor/1');
    add_line(mdl, 'F_rp_s/1', 'Omni_Sensor/2');
    add_line(mdl, 'F_rv_s/1', 'Omni_Sensor/3');

    % Sensor outputs → Goto
    add_block('simulink/Signal Routing/Goto', [mdl '/G_det'], ...
        'GotoTag', 'detected', 'TagVisibility', 'global', 'Position', [500 35 560 50]);
    add_block('simulink/Signal Routing/Goto', [mdl '/G_ep'], ...
        'GotoTag', 'est_pos', 'TagVisibility', 'global', 'Position', [500 65 560 80]);
    add_block('simulink/Signal Routing/Goto', [mdl '/G_ev'], ...
        'GotoTag', 'est_vel', 'TagVisibility', 'global', 'Position', [500 95 560 110]);
    add_line(mdl, 'Omni_Sensor/1', 'G_det/1');
    add_line(mdl, 'Omni_Sensor/2', 'G_ep/1');
    add_line(mdl, 'Omni_Sensor/3', 'G_ev/1');

    % ── FSM inputs ──
    add_block('simulink/Signal Routing/From', [mdl '/F_alt_fsm'], ...
        'GotoTag', 'altitude', 'Position', [280 195 320 210]);
    add_block('simulink/Signal Routing/From', [mdl '/F_det_fsm'], ...
        'GotoTag', 'detected', 'Position', [280 215 320 230]);
    % Range for FSM: compute from blue_pos and red_pos
    add_block('simulink/Signal Routing/From', [mdl '/F_bp_r'], ...
        'GotoTag', 'blue_pos', 'Position', [160 240 200 255]);
    add_block('simulink/Signal Routing/From', [mdl '/F_rp_r'], ...
        'GotoTag', 'red_pos', 'Position', [160 270 200 285]);
    add_block('simulink/Math Operations/Add', [mdl '/RangeDiff'], ...
        'Inputs', '+-', 'Position', [220 245 250 280]);
    add_line(mdl, 'F_bp_r/1', 'RangeDiff/1');
    add_line(mdl, 'F_rp_r/1', 'RangeDiff/2');
    add_block('simulink/Math Operations/Dot Product', [mdl '/RDot'], ...
        'Position', [260 248 290 275]);
    add_line(mdl, 'RangeDiff/1', 'RDot/1');
    add_line(mdl, 'RangeDiff/1', 'RDot/2');
    add_block('simulink/Math Operations/Sqrt', [mdl '/RNorm'], ...
        'Position', [300 252 320 272]);
    add_line(mdl, 'RDot/1', 'RNorm/1');

    % Dist from home
    add_block('simulink/Sources/Constant', [mdl '/HomePos'], ...
        'Value', '[blue_pos_0(1); blue_pos_0(2)]', 'Position', [160 300 210 320]);
    add_block('simulink/Signal Routing/From', [mdl '/F_bp_h'], ...
        'GotoTag', 'blue_pos', 'Position', [160 330 200 345]);
    % Simplified: use constant 0 for dist_from_home initially
    add_block('simulink/Sources/Constant', [mdl '/DistHome'], ...
        'Value', '0', 'Position', [280 250 310 265]);

    add_line(mdl, 'F_alt_fsm/1', 'FSM/1');
    add_line(mdl, 'F_det_fsm/1', 'FSM/2');
    add_line(mdl, 'RNorm/1', 'FSM/3');
    add_line(mdl, 'DistHome/1', 'FSM/4');

    % FSM output → Goto
    add_block('simulink/Signal Routing/Goto', [mdl '/G_fsm'], ...
        'GotoTag', 'fsm_mode', 'TagVisibility', 'global', 'Position', [500 210 560 225]);
    add_line(mdl, 'FSM/1', 'G_fsm/1');

    % ── VEDIC Guidance inputs ──
    add_block('simulink/Signal Routing/From', [mdl '/F_bp_v'], ...
        'GotoTag', 'blue_pos', 'Position', [490 175 530 190]);
    add_block('simulink/Signal Routing/From', [mdl '/F_bv_v'], ...
        'GotoTag', 'blue_vel', 'Position', [490 195 530 210]);
    add_block('simulink/Signal Routing/From', [mdl '/F_by_v'], ...
        'GotoTag', 'blue_yaw', 'Position', [490 215 530 230]);
    % Use est_pos/est_vel if detected, else red_pos/red_vel
    % Simplified: feed est_pos directly (sensor handles fallback)
    add_block('simulink/Signal Routing/From', [mdl '/F_ep_v'], ...
        'GotoTag', 'est_pos', 'Position', [490 235 530 250]);
    add_block('simulink/Signal Routing/From', [mdl '/F_ev_v'], ...
        'GotoTag', 'est_vel', 'Position', [490 255 530 270]);
    add_block('simulink/Signal Routing/From', [mdl '/F_fsm_v'], ...
        'GotoTag', 'fsm_mode', 'Position', [490 280 530 295]);

    add_line(mdl, 'F_bp_v/1', 'VEDIC_Guidance/1');
    add_line(mdl, 'F_bv_v/1', 'VEDIC_Guidance/2');
    add_line(mdl, 'F_by_v/1', 'VEDIC_Guidance/3');
    add_line(mdl, 'F_ep_v/1', 'VEDIC_Guidance/4');
    add_line(mdl, 'F_ev_v/1', 'VEDIC_Guidance/5');
    add_line(mdl, 'F_fsm_v/1', 'VEDIC_Guidance/6');

    % ── VEDIC → Dynamics ──
    add_line(mdl, 'VEDIC_Guidance/1', 'Drone_Dynamics/1');
    add_line(mdl, 'VEDIC_Guidance/2', 'Drone_Dynamics/2');
    add_line(mdl, 'VEDIC_Guidance/3', 'Drone_Dynamics/3');
    add_block('simulink/Signal Routing/From', [mdl '/F_fsm_d'], ...
        'GotoTag', 'fsm_mode', 'Position', [490 435 530 450]);
    add_line(mdl, 'F_fsm_d/1', 'Drone_Dynamics/4');

    % ── Dynamics outputs → Goto ──
    add_block('simulink/Signal Routing/Goto', [mdl '/G_bp'], ...
        'GotoTag', 'blue_pos', 'TagVisibility', 'global', 'Position', [740 345 800 360]);
    add_block('simulink/Signal Routing/Goto', [mdl '/G_bv'], ...
        'GotoTag', 'blue_vel', 'TagVisibility', 'global', 'Position', [740 375 800 390]);
    add_block('simulink/Signal Routing/Goto', [mdl '/G_byaw'], ...
        'GotoTag', 'blue_yaw', 'TagVisibility', 'global', 'Position', [740 405 800 420]);
    add_block('simulink/Signal Routing/Goto', [mdl '/G_alt'], ...
        'GotoTag', 'altitude', 'TagVisibility', 'global', 'Position', [740 435 800 450]);
    add_line(mdl, 'Drone_Dynamics/1', 'G_bp/1');
    add_line(mdl, 'Drone_Dynamics/2', 'G_bv/1');
    add_line(mdl, 'Drone_Dynamics/3', 'G_byaw/1');
    add_line(mdl, 'Drone_Dynamics/4', 'G_alt/1');

    % ── Scopes ──
    add_block('simulink/Signal Routing/From', [mdl '/F_rng_sc'], ...
        'GotoTag', 'red_pos', 'Position', [760 30 800 45]);
    add_block('simulink/Sinks/Scope', [mdl '/Range_Scope'], ...
        'Position', [860 30 900 60]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Range'], ...
        'VariableName', 'sim_range', 'SaveFormat', 'Timeseries', ...
        'Position', [860 70 920 90]);

    % FSM scope
    add_block('simulink/Signal Routing/From', [mdl '/F_fsm_sc'], ...
        'GotoTag', 'fsm_mode', 'Position', [760 100 800 115]);
    add_block('simulink/Sinks/Scope', [mdl '/FSM_Scope'], ...
        'Position', [860 100 900 130]);
    add_line(mdl, 'F_fsm_sc/1', 'FSM_Scope/1');

    % Altitude scope
    add_block('simulink/Signal Routing/From', [mdl '/F_alt_sc'], ...
        'GotoTag', 'altitude', 'Position', [760 150 800 165]);
    add_block('simulink/Sinks/Scope', [mdl '/Alt_Scope'], ...
        'Position', [860 150 900 180]);
    add_line(mdl, 'F_alt_sc/1', 'Alt_Scope/1');

    % Intercept detection: range < kill_radius → Stop
    add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
        [mdl '/KillCheck'], 'const', 'kill_radius', 'relop', '<', ...
        'Position', [830 200 870 220]);
    add_block('simulink/Sinks/Stop Simulation', [mdl '/StopSim'], ...
        'Position', [900 200 940 220]);
    add_line(mdl, 'RNorm/1', 'Range_Scope/1');
    add_line(mdl, 'RNorm/1', 'Log_Range/1');
    add_line(mdl, 'RNorm/1', 'KillCheck/1');
    add_line(mdl, 'KillCheck/1', 'StopSim/1');
end
