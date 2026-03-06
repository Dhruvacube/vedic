function v_body = inertial_to_body(v_inertial, yaw)
% INERTIAL_TO_BODY Transform velocity from inertial (NED) to body frame
    R = rotation_matrix_z(yaw);
    v_body = R' * v_inertial(:);
end
