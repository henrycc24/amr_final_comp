function updateSimHeadless(timerSim, ~, obj)
% UPDATESIMHEADLESS  Physics-only version of updateSim (no GUI).
%   Advances robot state (position, collisions, odometry) each timer tick
%   without any plotting or GUI handle access.

try
    % Get time since last update
    tStep = timerSim.InstantPeriod;
    if isnan(tStep)
        tStep = timerSim.Period;
    end

    % Capture state before physics step (for odometry delta)
    oldstate = getState(obj);

    % Check for collisions with walls
    collPts = findCollisions(obj);

    % Update position based on collision state
    if isempty(collPts)
        driveNormal(obj, tStep);
    elseif size(collPts,1) == 1
        if ~collPts(4)
            drive1Wall(obj, tStep, collPts);
        else
            driveCorner(obj, tStep, collPts);
        end
    else
        if ~any(collPts(:,4))
            drive2Wall(obj, tStep, collPts);
        elseif xor(collPts(1,4), collPts(2,4))
            collPts = collPts(find(~collPts(:,4)), :);
            drive1Wall(obj, tStep, collPts);
        else
            x = oldstate(1); y = oldstate(2); v = oldstate(4:5);
            vec1 = [collPts(1,1)-x collPts(1,2)-y] / ...
                sqrt((collPts(1,1)-x)^2 + (collPts(1,2)-y)^2);
            vec2 = [collPts(2,1)-x collPts(2,2)-y] / ...
                sqrt((collPts(2,1)-x)^2 + (collPts(2,2)-y)^2);
            [~, closeIdx] = max([dot(v,vec1) dot(v,vec2)]);
            collPts = collPts(closeIdx,:);
            driveCorner(obj, tStep, collPts);
        end
    end

    % Update output log and odometry with pre/post state
    updateOutput(obj);
    state = getState(obj);
    updateOdom(obj, oldstate, state);

catch ME
    fprintf('updateSimHeadless ERROR: %s\n', ME.message);
end
end
