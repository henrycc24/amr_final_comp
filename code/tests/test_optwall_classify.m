function test_optwall_classify()
% TEST_OPTWALL_CLASSIFY  Verify the log-odds update converges correctly.
%   Ground truth: on the practice map we declare walls 1 and 3 present,
%   wall 2 absent. Simulate several poses that look at each optional wall,
%   use ground-truth depth as the measurement, and verify that the final
%   log-odds cross the +/-2 thresholds correctly.

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);
    S = load(fullfile(fileparts(codeDir), 'practiceMap2026_4credit.mat'));
    boundary = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
    knownMap = [S.map; boundary];
    optWalls = S.optWalls;
    present = [true; false; true];
    truthMap = [knownMap; optWalls(present, :)];

    sensorOrigin = [0, 0.08];
    numRays = 9;
    angles = linspace(27,-27,numRays) * pi/180;

    % Pick viewpoints near each optional wall so rays definitely hit it.
    % Multiple viewpoints per wall to accumulate evidence faster.
    poses = {
        [2.5;  1.8;  pi]          % look west at optWall 1 (x=1.775, y~1.3..2.286)
        [2.3;  1.9;  pi]
        [2.5;  1.0;  pi]          % look west at optWall 2 (y=1.322, x in 1.856..3.048)
        [2.0;  0.9;  pi/2]        % look north at optWall 2
        [0.1; -0.6; -pi/2]        % look south at optWall 3 (y=-1.029)
        [0.0; -0.7; -pi/2]
    };
    logOdds = zeros(3, 1);

    rng(2);
    nIters = 12;
    fig = figure('Color','w','Position',[100 100 1100 400]);
    for iter = 1:nIters
        for p = 1:numel(poses)
            pose = poses{p};
            z = raycast(pose, truthMap, sensorOrigin, angles, 10);
            z = z + 0.05 * randn(size(z));
            logOdds = classifyOptionalWalls(pose, z, knownMap, optWalls, ...
                        logOdds, sensorOrigin, angles, 10);
        end
    end

    fprintf('Final log-odds: [%.2f %.2f %.2f]\n', logOdds);
    correct = (logOdds(1) > 2) && (logOdds(2) < -2) && (logOdds(3) > 2);

    % Plot
    subplot(1,2,1);
    hold on; axis equal; grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
    for w = 1:size(knownMap,1)
        plot(knownMap(w,[1 3]), knownMap(w,[2 4]), 'k-', 'LineWidth',1.2);
    end
    for w = 1:size(optWalls,1)
        if present(w)
            plot(optWalls(w,[1 3]), optWalls(w,[2 4]), 'b-', 'LineWidth',2);
        else
            plot(optWalls(w,[1 3]), optWalls(w,[2 4]), 'r--','LineWidth',2);
        end
    end
    for p = 1:numel(poses)
        pose = poses{p};
        plot(pose(1), pose(2), 'gp','MarkerSize',10,'MarkerFaceColor','g');
        quiver(pose(1),pose(2),0.3*cos(pose(3)),0.3*sin(pose(3)), ...
               0,'g','LineWidth',2);
    end
    title('Map (blue=present, red=absent)','Color','k');
    xlabel('x (m)','Color','k'); ylabel('y (m)','Color','k');

    subplot(1,2,2);
    bar(logOdds, 'FaceColor',[0.3 0.6 0.9]); grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
    yline(2, 'k--'); yline(-2, 'k--');
    xlabel('optional wall','Color','k');
    ylabel('log-odds','Color','k');
    title(sprintf('classify result: %s', ternary(correct,'PASS','FAIL')), ...
          'Color','k');

    outDir = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir,'dir'), mkdir(outDir); end
    exportgraphics(fig, fullfile(outDir,'test_optwall_classify.png'), ...
        'BackgroundColor','white','Resolution',150);
    close(fig);

    if ~correct
        error('Optional-wall classification failed: [%.2f %.2f %.2f]', ...
              logOdds(1), logOdds(2), logOdds(3));
    end
    fprintf('OPTWALL CLASSIFY TEST PASSED.\n');
end

function s = ternary(c,a,b), if c, s=a; else, s=b; end, end
