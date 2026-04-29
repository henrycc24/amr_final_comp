function path = astar(grid, startXY, goalXY)
% ASTAR  A* search on an occupancy grid, returning a path of (x,y) points.
%
%   path = astar(grid, startXY, goalXY)
%
%   INPUTS
%       grid      struct from buildOccupancyGrid
%       startXY   1x2 start location (m)
%       goalXY    1x2 goal location (m)
%
%   OUTPUTS
%       path      P-by-2 matrix of world (x,y) waypoints from start to
%                 goal (inclusive). Returns empty on failure.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    occ = grid.occ;
    nx = grid.nx; ny = grid.ny;
    res = grid.resolution;

    [sx, sy] = grid.toCell(startXY(1), startXY(2));
    [gx, gy] = grid.toCell(goalXY(1),  goalXY(2));

    % If start or goal are inside an occupied cell, nudge them to the
    % nearest free cell.
    if occ(sy, sx), [sy, sx] = nearestFree(occ, sy, sx); end
    if occ(gy, gx), [gy, gx] = nearestFree(occ, gy, gx); end

    INF = inf;
    gScore = INF * ones(ny, nx);
    fScore = INF * ones(ny, nx);
    cameFromY = zeros(ny, nx);
    cameFromX = zeros(ny, nx);
    closed = false(ny, nx);

    gScore(sy, sx) = 0;
    fScore(sy, sx) = heuristic(sx, sy, gx, gy);

    % min-heap via parallel arrays -> use a simple linear open set since
    % grids here are modest (a few thousand cells).
    openMask = false(ny, nx);
    openMask(sy, sx) = true;

    neigh = [ -1 -1; -1 0; -1 1;
               0 -1;        0 1;
               1 -1;  1 0;  1 1 ];
    neighCost = sqrt(sum(neigh.^2, 2));

    path = [];
    maxIter = nx * ny;
    for it = 1:maxIter
        % find open cell with smallest f
        f = fScore;
        f(~openMask) = inf;
        [minF, idx] = min(f(:));
        if ~isfinite(minF)
            return;  % no path
        end
        [cy, cx] = ind2sub(size(f), idx);
        if cy == gy && cx == gx
            % reconstruct path
            pathCells = [cy cx];
            while ~(cy == sy && cx == sx)
                py = cameFromY(cy, cx); px = cameFromX(cy, cx);
                pathCells = [py px; pathCells];
                cy = py; cx = px;
            end
            path = zeros(size(pathCells, 1), 2);
            for i = 1:size(pathCells,1)
                path(i, 1) = grid.xmin + (pathCells(i,2) - 1) * res;
                path(i, 2) = grid.ymin + (pathCells(i,1) - 1) * res;
            end
            return;
        end
        openMask(cy, cx) = false;
        closed(cy, cx) = true;

        for n = 1:size(neigh, 1)
            ny_ = cy + neigh(n, 1);
            nx_ = cx + neigh(n, 2);
            if ny_ < 1 || ny_ > ny || nx_ < 1 || nx_ > nx, continue; end
            if occ(ny_, nx_) || closed(ny_, nx_), continue; end
            tentative = gScore(cy, cx) + neighCost(n);
            if tentative < gScore(ny_, nx_)
                gScore(ny_, nx_) = tentative;
                fScore(ny_, nx_) = tentative + heuristic(nx_, ny_, gx, gy);
                cameFromY(ny_, nx_) = cy;
                cameFromX(ny_, nx_) = cx;
                openMask(ny_, nx_) = true;
            end
        end
    end
end


function h = heuristic(ax, ay, bx, by)
    h = sqrt((ax - bx)^2 + (ay - by)^2);
end


function [y, x] = nearestFree(occ, y, x)
    [ny, nx] = size(occ);
    for r = 1:max(ny, nx)
        for dy = -r:r
            for dx = -r:r
                yy = y + dy; xx = x + dx;
                if yy >= 1 && yy <= ny && xx >= 1 && xx <= nx && ~occ(yy, xx)
                    y = yy; x = xx;
                    return;
                end
            end
        end
    end
end
