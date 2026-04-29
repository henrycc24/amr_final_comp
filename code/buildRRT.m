function path = buildRRT(walls, boundary, q_start, q_goal, radius, stepSize)
% BUILDRRT  Build an RRT for a circular robot in a wall-segment workspace.
%
%   path = buildRRT_lab4(walls, boundary, q_start, q_goal, radius)
%   path = buildRRT_lab4(walls, boundary, q_start, q_goal, radius, stepSize)
%
%   INPUTS:
%       walls       Nx4 matrix of wall segments [x1 y1 x2 y2]
%       boundary    1x4 workspace boundary [xmin ymin xmax ymax]
%       q_start     1x2 start location [x, y]
%       q_goal      1x2 goal location [x, y]
%       radius      Robot radius (m)
%       stepSize    RRT step size (m); default = 0.3
%
%   OUTPUT:
%       path        Nx2 matrix of waypoints from start to goal
%       treeNodes   All RRT tree nodes (for plotting)
%       treeParent  Parent indices for each node
%
%   Adapted for Lab 4 wall-segment map format. Inflates walls by robot
%   radius to create configuration-space obstacles.
%
%   Calderon, Henry -- Lab 4

    q_start = q_start(:)';
    q_goal  = q_goal(:)';

    if nargin < 6 || isempty(stepSize)
        stepSize = 0.15; % decreased from 0.3 to create more branches
    end

    % Shrink workspace boundary by radius
    xmin = boundary(1) + radius;
    ymin = boundary(2) + radius;
    xmax = boundary(3) - radius;
    ymax = boundary(4) - radius;

    % Create inflated wall segments (offset each wall by robot radius on both sides)
    % For collision checking, we check if the path segment intersects any
    % wall segment, with a buffer of the robot radius.
    % We do this by creating "fat" walls.
    inflatedWalls = inflateWalls(walls, radius);

    goalBias  = 0.05; % decreased from 0.15 so it explores more branches
    maxIter   = 10000;
    goalTol   = stepSize * 1.5;

    treeNodes  = q_start;
    treeParent = 0;

    for iter = 1:maxIter
        % Sample random point (with goal bias)
        if rand < goalBias
            qRand = q_goal;
        else
            qRand = [xmin + rand*(xmax-xmin), ymin + rand*(ymax-ymin)];
        end

        % Find nearest node
        dists = sqrt(sum((treeNodes - qRand).^2, 2));
        [~, nearIdx] = min(dists);
        qNear = treeNodes(nearIdx, :);

        % Steer toward random point
        direction = qRand - qNear;
        distToRand = norm(direction);
        if distToRand < 1e-10, continue; end
        direction = direction / distToRand;

        if distToRand <= stepSize
            qNew = qRand;
        else
            qNew = qNear + stepSize * direction;
        end

        % Check bounds
        if qNew(1) < xmin || qNew(1) > xmax || qNew(2) < ymin || qNew(2) > ymax
            continue;
        end

        % Check collision with inflated walls
        if ~isCollisionFreeWalls(qNear, qNew, inflatedWalls)
            continue;
        end

        % Add node
        treeNodes  = [treeNodes; qNew];
        treeParent = [treeParent; nearIdx];
        newIdx = size(treeNodes, 1);

        % Check if we can connect to goal
        if norm(qNew - q_goal) < goalTol && isCollisionFreeWalls(qNew, q_goal, inflatedWalls)
            treeNodes  = [treeNodes; q_goal];
            treeParent = [treeParent; newIdx];
            % Backtrack path
            path = q_goal;
            node = size(treeNodes, 1);
            while treeParent(node) > 0
                node = treeParent(node);
                path = [treeNodes(node, :); path];
            end
            return;
        end
    end

    % Return best-effort path to closest node
    dists = sqrt(sum((treeNodes - q_goal).^2, 2));
    [~, bestIdx] = min(dists);
    path = [];
    node = bestIdx;
    while node > 0
        path = [treeNodes(node, :); path];
        node = treeParent(node);
    end
end


function free = isCollisionFreeWalls(p1, p2, walls)
% Check if segment p1-p2 is collision-free against all wall segments.
    free = true;
    for i = 1:size(walls, 1)
        if lineSegIntersect(p1, p2, walls(i, 1:2), walls(i, 3:4))
            free = false;
            return;
        end
    end
end


function inflated = inflateWalls(walls, radius)
% INFLATEWALLS Create inflated wall segments by offsetting perpendicular to each wall.
%   For each wall segment, create 4 wall segments forming a rectangle of width 2*radius.
    nWalls = size(walls, 1);
    inflated = zeros(nWalls * 4, 4);
    idx = 0;
    for i = 1:nWalls
        x1 = walls(i, 1); y1 = walls(i, 2);
        x2 = walls(i, 3); y2 = walls(i, 4);

        dx = x2 - x1; dy = y2 - y1;
        len = sqrt(dx^2 + dy^2);
        if len < 1e-10, continue; end

        % Normal direction (perpendicular)
        nx = -dy / len;
        ny =  dx / len;

        % Extend wall by radius at each end
        ex = dx / len * radius;
        ey = dy / len * radius;

        % Four corners of the inflated rectangle
        c1 = [x1 - ex + nx*radius, y1 - ey + ny*radius];
        c2 = [x2 + ex + nx*radius, y2 + ey + ny*radius];
        c3 = [x2 + ex - nx*radius, y2 + ey - ny*radius];
        c4 = [x1 - ex - nx*radius, y1 - ey - ny*radius];

        idx = idx + 1; inflated(idx, :) = [c1, c2];
        idx = idx + 1; inflated(idx, :) = [c2, c3];
        idx = idx + 1; inflated(idx, :) = [c3, c4];
        idx = idx + 1; inflated(idx, :) = [c4, c1];
    end
    inflated = inflated(1:idx, :);
end
