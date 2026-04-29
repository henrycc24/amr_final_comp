function intersects = lineSegIntersect(p1, p2, p3, p4)
% LINESEGINTERSECT Check if line segment p1-p2 intersects segment p3-p4.
%
%   intersects = lineSegIntersect(p1, p2, p3, p4)
%
%   Each input is a 1x2 or 2x1 vector [x, y].
%   Returns true if the segments properly intersect (excluding shared endpoints).

    d1 = p2(:)' - p1(:)';
    d2 = p4(:)' - p3(:)';

    denom = d1(1)*d2(2) - d1(2)*d2(1);

    if abs(denom) < 1e-12
        intersects = false;
        return;
    end

    d3 = p3(:)' - p1(:)';
    t = (d3(1)*d2(2) - d3(2)*d2(1)) / denom;
    u = (d3(1)*d1(2) - d3(2)*d1(1)) / denom;

    eps_val = 1e-10;
    intersects = (t > eps_val) && (t < 1 - eps_val) && (u > eps_val) && (u < 1 - eps_val);
end
