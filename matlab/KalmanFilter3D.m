classdef KalmanFilter3D < handle
    % KALMANFILTER3D  Linear Kalman Filter for 3D target tracking
    %   Tracks target position and velocity in NED frame.
    %   State vector: [x, y, z, vx, vy, vz]'
    %   Measurement:  [x, y, z]'
    %
    % Reference: Section 3.3 of the research document.
    
    properties
        x           % State vector [6x1]
        P           % State covariance [6x6]
        F           % State transition matrix [6x6]
        Q           % Process noise covariance [6x6]
        H           % Measurement matrix [3x6]
        R           % Measurement noise covariance [3x3]
        dt          % Time step
        initialized % Boolean flag
        coast_time  % Time since last measurement
        max_coast_time  % Max coast duration
    end
    
    methods
        function obj = KalmanFilter3D(dt, process_noise, measurement_noise)
            % Constructor
            if nargin < 1, dt = 0.05; end
            if nargin < 2, process_noise = 2.0; end
            if nargin < 3, measurement_noise = 5.0; end
            
            obj.dt = dt;
            obj.x = zeros(6, 1);
            obj.P = eye(6) * 100;
            
            % State transition (constant velocity)
            obj.F = eye(6);
            obj.F(1,4) = dt;
            obj.F(2,5) = dt;
            obj.F(3,6) = dt;
            
            % Process noise
            q = process_noise;
            G = [0.5*dt^2, 0, 0;
                 0, 0.5*dt^2, 0;
                 0, 0, 0.5*dt^2;
                 dt, 0, 0;
                 0, dt, 0;
                 0, 0, dt];
            obj.Q = G * (eye(3) * q^2) * G';
            
            % Measurement matrix (observe position only)
            obj.H = [eye(3), zeros(3)];
            
            % Measurement noise
            obj.R = eye(3) * measurement_noise^2;
            
            obj.initialized = false;
            obj.coast_time = 0;
            obj.max_coast_time = 3.0;
        end
        
        function initialize(obj, position)
            obj.x(1:3) = position(:);
            obj.x(4:6) = 0;
            obj.P = eye(6) * 100;
            obj.P(1:3, 1:3) = eye(3) * 10;
            obj.initialized = true;
            obj.coast_time = 0;
        end
        
        function predict(obj, dt_override)
            if nargin > 1 && dt_override ~= obj.dt
                F_loc = eye(6);
                F_loc(1,4) = dt_override;
                F_loc(2,5) = dt_override;
                F_loc(3,6) = dt_override;
                dt_use = dt_override;
            else
                F_loc = obj.F;
                dt_use = obj.dt;
            end
            
            obj.x = F_loc * obj.x;
            obj.P = F_loc * obj.P * F_loc' + obj.Q;
            obj.coast_time = obj.coast_time + dt_use;
        end
        
        function update(obj, measurement)
            if ~obj.initialized
                obj.initialize(measurement);
                return;
            end
            
            % Innovation
            y = measurement(:) - obj.H * obj.x;
            S = obj.H * obj.P * obj.H' + obj.R;
            K = obj.P * obj.H' / S;  % Kalman gain
            
            obj.x = obj.x + K * y;
            
            % Joseph form for numerical stability
            I_KH = eye(6) - K * obj.H;
            obj.P = I_KH * obj.P * I_KH' + K * obj.R * K';
            
            obj.coast_time = 0;
        end
        
        function pos = get_position(obj)
            pos = obj.x(1:3);
        end
        
        function vel = get_velocity(obj)
            vel = obj.x(4:6);
        end
        
        function lost = is_track_lost(obj)
            lost = obj.coast_time > obj.max_coast_time;
        end
        
        function pred = get_predicted_position(obj, t_ahead)
            pred = obj.x(1:3) + obj.x(4:6) * t_ahead;
        end
    end
end
