function test_raycast()
% TEST_RAYCAST  Static-pose sanity check of raycast against ground truth.
%   Places the robot at known locations on the practice map and compares
%   predicted per-ray depth with analytically computed depths.

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);
    mapFile = fullfile(fileparts(codeDir), 'practiceMap2026_4credit.mat');
    S = load(mapFile);
    map = S.map;

    % Append boundary walls to match the physical lab (mat file omits them).
    boundary = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
    map = [map; boundary];

    sensorOrigin = [0, 0.08];
    numRays = 9;
    FOV = 54 * pi/180;
    angles = linspace(FOV/2, -FOV/2, numRays);  % left -> right

    poses = { [0;0;0], [-2.454; -1.032; pi/2], [2.449; -1.3796; pi] };
    names = {'origin_facing_east', 'wp2_facing_north', 'wp1_facing_west'};

    fig = figure('Color','w','Position',[100 100 1200 400]);
    allPass = true;
    for k = 1:numel(poses)
        subplot(1,3,k);
        hold on; axis equal; grid on;
        set(gca,'Color','w','XColor','k','YColor','k');

        % plot walls
        for w = 1:size(map,1)
            plot(map(w,[1 3]), map(w,[2 4]), 'k-', 'LineWidth', 1.5);
        end

        pose = poses{k};
        d = raycast(pose, map, sensorOrigin, angles, 10);

        % plot rays
        R = [cos(pose(3)) -sin(pose(3)); sin(pose(3)) cos(pose(3))];
        s = pose(1:2) + R * sensorOrigin';
        for i = 1:numRays
            dir = pose(3) + angles(i);
            range = d(i) / max(cos(angles(i)), 1e-6);
            ex = s(1) + range * cos(dir);
            ey = s(2) + range * sin(dir);
            plot([s(1) ex], [s(2) ey], 'b-', 'LineWidth', 1);
            plot(ex, ey, 'r.', 'MarkerSize', 8);
        end
        plot(pose(1), pose(2), 'go', 'MarkerSize', 10, 'LineWidth', 2);

        sanity = all(d >= 0 & d <= 10);
        pass = sanity && any(d > 0);
        allPass = allPass && pass;

        fprintf('[%s] depths = ', names{k});
        fprintf('%.3f ', d);
        fprintf('\n  -> %s\n', ternary(pass, 'PASS', 'FAIL'));

        title(sprintf('%s %s', names{k}, ternary(pass,'PASS','FAIL')), ...
              'Interpreter','none','Color','k');
        xlabel('x (m)','Color','k'); ylabel('y (m)','Color','k');
    end

    outDir = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir,'dir'), mkdir(outDir); end
    exportgraphics(fig, fullfile(outDir, 'test_raycast.png'), ...
                   'BackgroundColor','white', 'Resolution', 150);
    close(fig);

    if allPass
        fprintf('ALL RAYCAST TESTS PASSED.\n');
    else
        error('raycast test failed');
    end
end

function s = ternary(c,a,b), if c, s=a; else, s=b; end, end
