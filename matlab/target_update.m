function [new_pos, new_vel] = target_update(t, dt, pattern, params)
% TARGET_UPDATE  Update target drone position based on flight pattern
%
% Inputs:
%   t       - current simulation time
%   dt      - time step
%   pattern - 'figure8', 'circle', 'random', 'straight', 'evasive'
%   params  - struct with fields: center, speed, radius, altitude,
%             rng_direction (for random pattern)
%
% Outputs:
%   new_pos - [3x1] new position (NED)
%   new_vel - [3x1] velocity (NED)

    speed = params.speed;
    radius = params.radius;
    altitude = params.altitude;
    center = params.center;
    
    switch pattern
        case 'figure8'
            omega = speed / radius;
            x = center(1) + radius * sin(omega * t);
            y = center(2) + radius * sin(omega * t) * cos(omega * t);
            new_pos = [x; y; -altitude];
            
        case 'circle'
            omega = speed / radius;
            x = center(1) + radius * cos(omega * t);
            y = center(2) + radius * sin(omega * t);
            new_pos = [x; y; -altitude];
            
        case 'straight'
            new_pos = params.start_pos(:) + [speed * t; 0; 0];
            new_pos(3) = -altitude;
            
        case 'evasive'
            omega = speed / (radius * 0.5);
            x = center(1) + radius * sin(omega*t) + radius * 0.3 * sin(3.7*omega*t);
            y = center(2) + radius * cos(1.3*omega*t) + radius * 0.2 * cos(2.1*omega*t);
            alt_var = altitude + 3 * sin(0.5 * omega * t);
            new_pos = [x; y; -alt_var];
            
        case 'random'
            % Random walk with periodic direction changes
            x = center(1) + speed * cos(params.rng_direction) * t;
            y = center(2) + speed * sin(params.rng_direction) * t;
            new_pos = [x; y; -altitude];
            
        otherwise
            new_pos = [center(1); center(2); -altitude];
    end
    
    % Estimate velocity numerically
    if nargout > 1
        t2 = t - dt;
        if t2 < 0, t2 = 0; end
        params2 = params;
        old_pos = target_update(t2, dt, pattern, params2);
        if dt > 0
            new_vel = (new_pos - old_pos) / dt;
        else
            new_vel = zeros(3,1);
        end
    end
end
