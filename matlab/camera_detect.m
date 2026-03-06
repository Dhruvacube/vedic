function detection = camera_detect(rel_body, params)
% CAMERA_DETECT  Simulate monocular camera detection (pinhole model)
%
% Inputs:
%   rel_body - [3x1] target position relative to camera in body frame
%              [forward, right, down]
%   params   - struct with camera parameters (optional)
%
% Output:
%   detection - struct with fields:
%       visible, u, v, bbox_width, range_est, err_x, err_y, true_range
%
% Reference: Section 3.1.1 of the research document.

    if nargin < 2
        params.image_width = 1280;
        params.image_height = 720;
        params.fov_h = deg2rad(110);
        params.target_width = 1.0;  % meters (Group 1-2 UAS)
        params.pixel_noise_std = 3.0;
        params.detection_prob = 0.95;
        params.min_detection_px = 2;
        params.max_det_range = 500;
    end
    
    % Focal length from FOV
    focal = (params.image_width / 2) / tan(params.fov_h / 2);
    cx = params.image_width / 2;
    cy = params.image_height / 2;
    
    % Default: not visible
    detection.visible = false;
    detection.u = 0; detection.v = 0;
    detection.bbox_width = 0;
    detection.range_est = 0;
    detection.err_x = 0; detection.err_y = 0;
    detection.true_range = 0;
    
    x = rel_body(1); y = rel_body(2); z = rel_body(3);
    
    % Must be in front of camera
    if x < 1.0
        return;
    end
    
    % Project to image plane (pinhole model)
    u = focal * (y / x) + cx;
    v = focal * (z / x) + cy;
    
    % Check FOV bounds
    margin = 20;
    if u < -margin || u > params.image_width + margin || ...
       v < -margin || v > params.image_height + margin
        return;
    end
    
    % Range and bounding box
    true_range = sqrt(x^2 + y^2 + z^2);
    if true_range > params.max_det_range
        return;
    end
    
    % Bbox size: f * W_physical / range  (Sec 3.1.1)
    bbox_w = focal * params.target_width / true_range;
    
    if bbox_w < params.min_detection_px
        return;
    end
    
    % Add noise
    u_noisy = u + randn * params.pixel_noise_std;
    v_noisy = v + randn * params.pixel_noise_std;
    bbox_w_noisy = max(bbox_w + randn * params.pixel_noise_std * 0.5, params.min_detection_px);
    
    % Random detection miss
    if rand > params.detection_prob
        return;
    end
    
    % Normalized errors [-1, 1]
    err_x = (u_noisy - cx) / (params.image_width / 2);
    err_y = (v_noisy - cy) / (params.image_height / 2);
    err_x = max(-1, min(1, err_x));
    err_y = max(-1, min(1, err_y));
    
    % Range estimation from bbox
    range_est = focal * params.target_width / bbox_w_noisy;
    
    detection.visible = true;
    detection.u = u_noisy;
    detection.v = v_noisy;
    detection.bbox_width = bbox_w_noisy;
    detection.range_est = range_est;
    detection.err_x = err_x;
    detection.err_y = err_y;
    detection.true_range = true_range;
end
