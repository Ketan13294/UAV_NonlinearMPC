function [euler_angs] = rotm2eulZYX(R)
% ROTM2EULZYX Convert rotation matrix to ZYX Euler angles
%
% Inputs:
%   R - 3x3 rotation matrix
%
% Outputs:
%   roll  - rotation about X-axis (rad)
%   pitch - rotation about Y-axis (rad)
%   yaw   - rotation about Z-axis (rad)

    % Validate input
    if ~isequal(size(R), [3 3])
        error('Input must be a 3x3 matrix');
    end

    % Numerical tolerance for singularity check
    tol = 1e-6;

    % Pitch angle
    pitch = -asin(R(3,1));

    % Check for gimbal lock
    if abs(cos(pitch)) > tol
        roll = atan2(R(3,2), R(3,3));
        yaw  = atan2(R(2,1), R(1,1));
    else
        % Gimbal lock case
        roll = 0;
        yaw  = atan2(-R(1,2), R(2,2));
    end
    euler_angs = [roll,pitch,yaw];
end