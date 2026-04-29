function [cmdV, cmdW, pathIdx] = trajectoryController(pose, path, pathIdx, params)
% TRAJECTORYCONTROLLER  Feedback-linearization path follower.
%
%   [cmdV, cmdW, pathIdx] = trajectoryController(pose, path, pathIdx, params)
%
%   Uses feedback linearization to drive a point offset by epsilon ahead of
%   the robot toward path(pathIdx+1,:). Advances pathIdx when within
%   params.closeEnough of the current target.
%
%   INPUTS
%       pose        3x1 [x; y; theta]
%       path        Px2 [x y] path
%       pathIdx     current leg index (1 = heading from path(1) to path(2))
%       params      optional struct with:
%                     .epsilon       feedback-lin offset (m) [default 0.15]
%                     .closeEnough   advance threshold (m) [default 0.15]
%                     .maxV          forward velocity cap (m/s) [default 0.2]
%                     .Kp            gain (default 1.0)
%                     .wheel2Center  (default 0.13)
%
%   OUTPUTS
%       cmdV, cmdW  velocity commands (already rate-limited)
%       pathIdx     updated index
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 4 || isempty(params), params = struct; end
    defaults = struct('epsilon', 0.15, 'closeEnough', 0.15, 'maxV', 0.2, ...
                      'Kp', 1.0, 'wheel2Center', 0.13);
    fn = fieldnames(defaults);
    for i = 1:numel(fn)
        if ~isfield(params, fn{i}) || isempty(params.(fn{i}))
            params.(fn{i}) = defaults.(fn{i});
        end
    end

    if isempty(path) || size(path,1) < 2
        cmdV = 0; cmdW = 0; return;
    end
    if pathIdx + 1 > size(path, 1)
        cmdV = 0; cmdW = 0; return;
    end

    target = path(pathIdx + 1, :);
    dx = target(1) - pose(1);
    dy = target(2) - pose(2);
    distToTarget = sqrt(dx^2 + dy^2);

    % Advance through intermediate waypoints when close
    while distToTarget < params.closeEnough && (pathIdx + 2) <= size(path, 1)
        pathIdx = pathIdx + 1;
        target = path(pathIdx + 1, :);
        dx = target(1) - pose(1);
        dy = target(2) - pose(2);
        distToTarget = sqrt(dx^2 + dy^2);
    end

    cmdVx = params.Kp * dx;
    cmdVy = params.Kp * dy;

    [cmdV, cmdW] = feedbackLin(cmdVx, cmdVy, pose(3), params.epsilon);
    [cmdV, cmdW] = limitCmds(cmdV, cmdW, params.maxV, params.wheel2Center);
end
