function [fsm, action] = fsm_update(fsm, dt, data, cfg)
% FSM_UPDATE  Dogfight Finite State Machine (matches Python DogfightFSM).
%
% States: 1=IDLE, 2=TAKEOFF, 3=SEARCH, 4=TRACK, 5=ENGAGE, 6=RTL, 7=COMPLETE
%
% Inputs:
%   fsm   - FSM state struct (pass [] on first call)
%   dt    - Time step (s)
%   data  - struct: .altitude, .target_visible, .target_range,
%           .distance_from_home, .arm_command
%   cfg   - Config from vedic_config()
%
% Outputs:
%   fsm    - Updated FSM state
%   action - struct: .mode (string), .transitions (cell)

    % State constants
    IDLE=1; TAKEOFF=2; SEARCH=3; TRACK=4; ENGAGE=5; RTL=6; COMPLETE=7;
    names = {'idle','takeoff','search','track','engage','rtl','complete'};

    % Initialize on first call
    if isempty(fsm)
        fsm.state = TAKEOFF;
        fsm.target_lost_timer = 0;
        fsm.detection_count = 0;
        fsm.engage_timer = 0;
        fsm.transitions = {};
    end

    prev = fsm.state;

    % Safety checks
    if fsm.state > IDLE && fsm.state < RTL
        if data.distance_from_home > cfg.geofence_radius || data.altitude > 50
            fsm.state = RTL;
        end
    end

    switch fsm.state
        case TAKEOFF
            if abs(data.altitude - cfg.tactical_altitude) < 0.5
                fsm.state = SEARCH;
            end

        case SEARCH
            if data.target_visible
                fsm.detection_count = fsm.detection_count + 1;
                if fsm.detection_count >= cfg.persistence_frames
                    fsm.state = TRACK;
                    fsm.detection_count = 0;
                end
            else
                fsm.detection_count = 0;
            end

        case TRACK
            % Kill range check FIRST — regardless of detection
            if data.target_range < cfg.kill_radius
                fsm.state = ENGAGE;
                fsm.engage_timer = 0;
            elseif data.target_visible
                fsm.target_lost_timer = 0;
            else
                fsm.target_lost_timer = fsm.target_lost_timer + dt;
                if fsm.target_lost_timer > cfg.target_lost_timeout
                    fsm.state = SEARCH;
                    fsm.target_lost_timer = 0;
                end
            end

        case ENGAGE
            fsm.engage_timer = fsm.engage_timer + dt;
            if data.target_visible
                if data.target_range > cfg.kill_radius * 2.0
                    fsm.state = TRACK;
                    fsm.engage_timer = 0;
                end
            else
                fsm.target_lost_timer = fsm.target_lost_timer + dt;
                if fsm.target_lost_timer > cfg.target_lost_timeout
                    fsm.state = SEARCH;
                    fsm.target_lost_timer = 0;
                    fsm.engage_timer = 0;
                end
            end

        case RTL
            if data.distance_from_home < 3 && data.altitude < 2
                fsm.state = COMPLETE;
            end
    end

    if fsm.state ~= prev
        fsm.transitions{end+1} = sprintf('%s -> %s', names{prev}, names{fsm.state});
    end

    action.mode = names{fsm.state};
    action.transitions = fsm.transitions;
end
