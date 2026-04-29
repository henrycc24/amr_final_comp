function grid = buildOccupancyGrid(map, resolution, buffer, boundary)
% BUILDOCCUPANCYGRID  Create a binary occupancy grid over the map extent.
%
%   grid = buildOccupancyGrid(map, resolution, buffer, boundary)
%
%   Each cell is marked occupied (true) if any wall segment passes within
%   `buffer` meters of the cell center.
%
%   INPUTS
%       map         Nx4 wall segments (active map + boundary walls)
%       resolution  cell size in meters (default 0.05)
%       buffer      robot-radius buffer (default 0.17)
%       boundary    1x4 [xmin ymin xmax ymax] (default derived from map)
%
%   OUTPUTS
%       grid  struct with fields:
%               .occ        (logical array, size [ny nx], rows=y, cols=x)
%               .resolution
%               .xmin, .ymin, .xmax, .ymax
%               .nx, .ny
%               .toCell     function handle (x,y) -> (ix,iy) 1-based
%               .toWorld    function handle (ix,iy) -> (x,y)
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 2 || isempty(resolution), resolution = 0.05; end
    if nargin < 3 || isempty(buffer),     buffer = 0.17;     end
    if nargin < 4 || isempty(boundary)
        xs = [map(:,1); map(:,3)]; ys = [map(:,2); map(:,4)];
        boundary = [min(xs)-0.1, min(ys)-0.1, max(xs)+0.1, max(ys)+0.1];
    end

    xmin = boundary(1); ymin = boundary(2);
    xmax = boundary(3); ymax = boundary(4);

    nx = max(2, ceil((xmax - xmin) / resolution));
    ny = max(2, ceil((ymax - ymin) / resolution));

    occ = false(ny, nx);

    % Rasterize each wall by stepping along it in small increments and
    % marking cells within the buffer.
    bufCells = ceil(buffer / resolution);
    for w = 1:size(map, 1)
        x1 = map(w,1); y1 = map(w,2); x2 = map(w,3); y2 = map(w,4);
        segLen = hypot(x2 - x1, y2 - y1);
        nSteps = max(2, ceil(segLen / (resolution * 0.5)));
        xs = linspace(x1, x2, nSteps);
        ys = linspace(y1, y2, nSteps);
        for s = 1:nSteps
            ix = round((xs(s) - xmin) / resolution) + 1;
            iy = round((ys(s) - ymin) / resolution) + 1;
            for di = -bufCells:bufCells
                for dj = -bufCells:bufCells
                    ixx = ix + di; iyy = iy + dj;
                    if ixx >= 1 && ixx <= nx && iyy >= 1 && iyy <= ny
                        if (di^2 + dj^2) <= bufCells^2
                            occ(iyy, ixx) = true;
                        end
                    end
                end
            end
        end
    end

    grid.occ = occ;
    grid.resolution = resolution;
    grid.xmin = xmin; grid.ymin = ymin;
    grid.xmax = xmax; grid.ymax = ymax;
    grid.nx = nx; grid.ny = ny;

    grid.toCell = @(x, y) localToCell(x, y, xmin, ymin, resolution, nx, ny);
    grid.toWorld = @(ix, iy) deal(xmin + (ix - 1) * resolution, ...
                                  ymin + (iy - 1) * resolution);
end


function [ix, iy] = localToCell(x, y, xmin, ymin, resolution, nx, ny)
    ix = round((x - xmin) / resolution) + 1;
    iy = round((y - ymin) / resolution) + 1;
    ix = min(max(ix, 1), nx);
    iy = min(max(iy, 1), ny);
end
