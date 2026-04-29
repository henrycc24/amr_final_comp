function order = planWaypointOrder(currentPos, unvisitedWP, unvisitedEC, ...
                                   map, boundary, robotRadius)
% PLANWAYPOINTORDER  Greedy nearest-neighbor ordering over unvisited points.
%
%   order = planWaypointOrder(currentPos, unvisitedWP, unvisitedEC, map,
%                             boundary, robotRadius)
%
%   Returns an ordered list of [x y] points representing a greedy tour that
%   visits all unvisited regular waypoints first (worth +10) and then
%   extra-credit waypoints (+20). Distance is Euclidean for speed; the
%   trajectory controller will request a RRT path for each leg.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 4, map = []; end
    if nargin < 5, boundary = []; end
    if nargin < 6, robotRadius = 0.17; end

    order = zeros(0, 2);
    pos = currentPos(:)';

    remaining = unvisitedWP;
    while ~isempty(remaining)
        d = sqrt(sum((remaining - pos).^2, 2));
        [~, i] = min(d);
        pos = remaining(i, :);
        order = [order; pos];
        remaining(i, :) = [];
    end

    remaining = unvisitedEC;
    while ~isempty(remaining)
        d = sqrt(sum((remaining - pos).^2, 2));
        [~, i] = min(d);
        pos = remaining(i, :);
        order = [order; pos];
        remaining(i, :) = [];
    end
end
