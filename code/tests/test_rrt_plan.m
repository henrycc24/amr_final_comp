function test_rrt_plan()
% TEST_RRT_PLAN  Plan a path between two far-apart waypoints on the practice
%   map using the RRT and verify the path stays clear of inflated walls.

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);
    S = load(fullfile(fileparts(codeDir), 'practiceMap2026_4credit.mat'));
    boundary_map = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
    map = [S.map; boundary_map];
    boundary = [-5, -4, 5, 4];
    radius = 0.17;

    start = S.waypoints(2, :);   % (-2.454, -1.032)
    goal  = S.waypoints(1, :);   % ( 2.449, -1.380)
    rng(42);
    path = buildRRT(map, boundary, start, goal, radius);

    fprintf('RRT path length: %d nodes\n', size(path, 1));
    if isempty(path) || size(path,1) < 2
        error('RRT returned empty path');
    end

    % Verify no segment of the path collides with any wall (inflated by radius).
    ok = true;
    for i = 1:size(path,1)-1
        if ~isSegFree(path(i,:), path(i+1,:), map, radius)
            ok = false;
            fprintf('  Segment %d collides!\n', i);
            break;
        end
    end

    % Also check start is at path(1) and goal at path(end)
    startOk = norm(path(1,:) - start) < 1e-3;
    goalOk  = norm(path(end,:) - goal) < 1e-3;

    fig = figure('Color','w', 'Position',[100 100 900 700]);
    hold on; axis equal; grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
    for w = 1:size(map,1)
        plot(map(w,[1 3]), map(w,[2 4]), 'k-', 'LineWidth', 1.5);
    end
    plot(S.waypoints(:,1), S.waypoints(:,2), 'bs', 'MarkerSize',10,'LineWidth',1.5);
    plot(S.ECwaypoints(:,1), S.ECwaypoints(:,2), 'cd','MarkerSize',10,'LineWidth',1.5);
    plot(path(:,1), path(:,2), 'b-', 'LineWidth', 2);
    plot(start(1), start(2), 'go','MarkerSize',12,'MarkerFaceColor','g');
    plot(goal(1),  goal(2),  'r^','MarkerSize',12,'MarkerFaceColor','r');
    pass = ok && startOk && goalOk;
    title(sprintf('RRT plan: %d nodes -- %s', size(path,1), ...
          ternary(pass,'PASS','FAIL')),'Color','k');
    xlabel('x (m)','Color','k'); ylabel('y (m)','Color','k');

    outDir = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir,'dir'), mkdir(outDir); end
    exportgraphics(fig, fullfile(outDir,'test_rrt_plan.png'), ...
        'BackgroundColor','white','Resolution',150);
    close(fig);

    if ~pass
        error('RRT plan test failed');
    end

    % Also quick sanity check of trajectoryController on this path.
    pose = [start(1); start(2); 0];
    [cmdV, cmdW, newIdx] = trajectoryController(pose, path, 1);
    fprintf('Trajectory controller: cmdV=%.3f, cmdW=%.3f, newIdx=%d\n', ...
        cmdV, cmdW, newIdx);
    assert(abs(cmdV) <= 0.2 + 1e-6, 'trajectoryController exceeded v cap');

    fprintf('RRT PLAN TEST PASSED.\n');
end

function free = isSegFree(p1, p2, walls, radius)
    % Create inflated walls (rectangles around each segment) and check.
    free = true;
    for i = 1:size(walls,1)
        x1 = walls(i,1); y1 = walls(i,2);
        x2 = walls(i,3); y2 = walls(i,4);
        dx = x2-x1; dy = y2-y1;
        len = hypot(dx, dy); if len < 1e-10, continue; end
        nx = -dy/len; ny = dx/len;
        ex = dx/len*radius; ey = dy/len*radius;
        c1 = [x1 - ex + nx*radius, y1 - ey + ny*radius];
        c2 = [x2 + ex + nx*radius, y2 + ey + ny*radius];
        c3 = [x2 + ex - nx*radius, y2 + ey - ny*radius];
        c4 = [x1 - ex - nx*radius, y1 - ey - ny*radius];
        segs = {[c1 c2], [c2 c3], [c3 c4], [c4 c1]};
        for s = 1:numel(segs)
            w = segs{s};
            if lineSegIntersect(p1, p2, w(1:2), w(3:4))
                free = false; return;
            end
        end
    end
end

function s = ternary(c,a,b), if c, s=a; else, s=b; end, end
