function R = rotation_matrix_z(yaw)
% ROTATION_MATRIX_Z  3x3 rotation matrix about Z-axis (yaw)
    c = cos(yaw); s = sin(yaw);
    R = [c, -s, 0;
         s,  c, 0;
         0,  0, 1];
end
