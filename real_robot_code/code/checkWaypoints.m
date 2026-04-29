function [unvisitedWP, unvisitedEC, visitedWP, visitedEC, beeped] = ...
        checkWaypoints(Robot, mu, Sigma, unvisitedWP, unvisitedEC, ...
                       visitedWP, visitedEC, closeEnough, covThresh, tNow)
% CHECKWAYPOINTS  If the robot is confidently within `closeEnough` of any
%   unvisited waypoint, beep and mark it visited.
%
%   [unvisitedWP, unvisitedEC, visitedWP, visitedEC, beeped] =
%       checkWaypoints(Robot, mu, Sigma, unvisitedWP, unvisitedEC,
%                      visitedWP, visitedEC, closeEnough, covThresh, tNow)
%
%   A waypoint is considered "reached" iff
%       ||mu(1:2) - wp|| < closeEnough       (default 0.15 m)
%       trace(Sigma(1:2,1:2)) < covThresh    (default 0.1)
%   These conditions together eliminate most false-positive beeps.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 8 || isempty(closeEnough), closeEnough = 0.15; end
    if nargin < 9 || isempty(covThresh),  covThresh  = 0.10; end
    if nargin < 10 || isempty(tNow),       tNow = toc;        end

    beeped = false;
    posTrace = trace(Sigma(1:2, 1:2));

    if posTrace > covThresh
        return;
    end

    pos = mu(1:2)';

    % Regular waypoints
    if ~isempty(unvisitedWP)
        d = sqrt(sum((unvisitedWP - pos).^2, 2));
        [minD, idx] = min(d);
        if minD < closeEnough
            beep(Robot);
            visitedWP = [visitedWP; tNow, unvisitedWP(idx,:)];
            unvisitedWP(idx, :) = [];
            beeped = true;
            return;
        end
    end

    % EC waypoints
    if ~isempty(unvisitedEC)
        d = sqrt(sum((unvisitedEC - pos).^2, 2));
        [minD, idx] = min(d);
        if minD < closeEnough
            beep(Robot);
            visitedEC = [visitedEC; tNow, unvisitedEC(idx,:)];
            unvisitedEC(idx, :) = [];
            beeped = true;
            return;
        end
    end
end


function beep(Robot)
% BEEP  Real-robot/sim transparent BeepRoomba dispatch.
%   On the real robot Robot is a struct with a CreatePort field; on the
%   simulator Robot is the CreateRobot handle itself. Try the real-robot
%   port first, fall back to the sim handle.
    try
        BeepRoomba(Robot.CreatePort);
        return;
    catch
    end
    try
        BeepRoomba(Robot);
    catch
    end
end
