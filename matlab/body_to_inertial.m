function v_inertial = body_to_inertial(v_body, yaw)
% BODY_TO_INERTIAL Transform velocity from body to inertial (NED) frame
    R = rotation_matrix_z(yaw);
    v_inertial = R * v_body(:);
end
