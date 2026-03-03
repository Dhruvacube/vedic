classdef PIDController < handle
    % PIDCONTROLLER  Discrete PID with anti-windup and derivative filtering
    %   u(t) = Kp*e + Ki*integral(e) + Kd*de/dt
    %
    % Reference: Section 4.3 of the research document.
    
    properties
        kp
        ki
        kd
        output_min
        output_max
        integral_limit
        d_filter
        integral_val
        prev_error
        prev_derivative
        first_call
    end
    
    methods
        function obj = PIDController(kp, ki, kd, out_min, out_max, int_limit, d_filt)
            if nargin < 4, out_min = -inf; end
            if nargin < 5, out_max = inf; end
            if nargin < 6, int_limit = 10.0; end
            if nargin < 7, d_filt = 0.1; end
            
            obj.kp = kp;
            obj.ki = ki;
            obj.kd = kd;
            obj.output_min = out_min;
            obj.output_max = out_max;
            obj.integral_limit = int_limit;
            obj.d_filter = d_filt;
            obj.reset();
        end
        
        function output = compute(obj, error, dt)
            if dt <= 0
                output = 0;
                return;
            end
            
            % Proportional
            p_term = obj.kp * error;
            
            % Integral with anti-windup
            obj.integral_val = obj.integral_val + error * dt;
            obj.integral_val = max(-obj.integral_limit, min(obj.integral_limit, obj.integral_val));
            i_term = obj.ki * obj.integral_val;
            
            % Derivative with filtering
            if obj.first_call
                raw_deriv = 0;
                obj.first_call = false;
            else
                raw_deriv = (error - obj.prev_error) / dt;
            end
            
            filt_deriv = obj.d_filter * obj.prev_derivative + (1 - obj.d_filter) * raw_deriv;
            d_term = obj.kd * filt_deriv;
            
            obj.prev_error = error;
            obj.prev_derivative = filt_deriv;
            
            % Total output, clamped
            output = p_term + i_term + d_term;
            output = max(obj.output_min, min(obj.output_max, output));
        end
        
        function reset(obj)
            obj.integral_val = 0;
            obj.prev_error = 0;
            obj.prev_derivative = 0;
            obj.first_call = true;
        end
    end
end
