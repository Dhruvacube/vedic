function angle = wrap_angle(angle)
% WRAP_ANGLE Wrap angle to [-pi, pi] range
    angle = mod(angle + pi, 2*pi) - pi;
end
