function depth = raycast(pose, map, sensorOrigin, angles, maxRange)
% RAYCAST  Predict depth measurements from a pose into a wall map.
%
%   depth = raycast(pose, map, sensorOrigin, angles, maxRange)
%
%   Thin wrapper around depthPredict that additionally supports an explicit
%   maxRange and clips outputs to [0, maxRange]. Returns K-by-1 depths in
%   meters, where K = numel(angles). Rays that do not intersect any wall
%   within maxRange return maxRange.
%
%   INPUTS
%       pose          3x1 [x; y; theta] robot pose in global frame
%       map           Nx4 walls [x1 y1 x2 y2]
%       sensorOrigin  1x2 sensor origin in body frame [xs ys]
%       angles        Kx1 ray angles in the sensor-fixed frame (rad)
%       maxRange      scalar max sensor range (m). Default = 10.
%
%   OUTPUTS
%       depth         Kx1 predicted depths (m)
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 5 || isempty(maxRange)
        maxRange = 10;
    end
    if isempty(map)
        depth = maxRange * ones(numel(angles), 1);
        return;
    end

    depth = depthPredict(pose(:), map, sensorOrigin(:)', angles(:));

    % depthPredict already caps at its internal maxD=10 and multiplies by
    % cos(angle) to convert range->depth. Enforce the user-supplied max.
    depthMax = maxRange * cos(angles(:));
    depth = min(depth, depthMax);
    depth(depth < 0) = 0;
end
