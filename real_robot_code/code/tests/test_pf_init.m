function test_pf_init()
% TEST_PF_INIT  Synthetic particle filter init test.
%   For each candidate waypoint + orientation, synthesize a full rotation
%   of depth measurements on the practice map, feed them through the
%   weight-update / resampling pipeline, and verify that the cloud
%   collapses near the ground-truth pose.

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);
    S = load(fullfile(fileparts(codeDir), 'practiceMap2026_4credit.mat'));
    map = S.map;
    boundary = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
    map = [map; boundary];
    waypoints = S.waypoints;
    beaconLoc = S.beaconLoc;

    sensorOrigin = [0, 0.08];
    FOV = 54 * pi/180;
    numRays = 9;
    sensorAngles = linspace(FOV/2, -FOV/2, numRays);

    sigmaDepth = 0.15;
    trueIdx = 2;
    trueTheta = pi/4;
    truePose = [waypoints(trueIdx,1); waypoints(trueIdx,2); trueTheta];

    % Synthesize depth readings from a full rotation
    nSteps = 24;  % 15 deg per step
    dth = 2*pi / nSteps;

    particles = initializeParticles(waypoints, 240, 12);
    M = size(particles, 1);
    weights = ones(M, 1) / M;
    rng(0);

    figPath = fullfile(codeDir, 'figures', 'tests');
    if ~exist(figPath, 'dir'), mkdir(figPath); end

    fig = figure('Color','w', 'Position',[100 100 1200 400]);

    snapshots = [1, round(nSteps/3), round(2*nSteps/3), nSteps];
    snapIdx = 1;

    for step = 1:nSteps
        thetaNow = truePose(3) + (step-1) * dth;
        poseNow = [truePose(1); truePose(2); thetaNow];

        % Measured depths (add noise)
        zTrue = raycast(poseNow, map, sensorOrigin, sensorAngles, 10);
        z = zTrue + sigmaDepth * randn(numRays, 1);
        z = max(z, 0.01);

        % Propagate particles by the rotation (noisy)
        for m = 1:M
            particles(m, 3) = particles(m, 3) + dth + 0.02 * randn;
        end

        weights = updateParticleWeights(particles, weights, z, map, ...
                    sensorOrigin, sensorAngles, sigmaDepth, [], beaconLoc, 0.15, 0.08);

        ess = 1 / sum(weights.^2);
        if ess < M/2
            [particles, weights] = resampleParticles(particles, weights);
        end

        if snapIdx <= numel(snapshots) && step == snapshots(snapIdx)
            subplot(1, numel(snapshots), snapIdx);
            hold on; axis equal; grid on;
            set(gca, 'Color','w', 'XColor','k', 'YColor','k');
            for w = 1:size(map,1)
                plot(map(w,[1 3]), map(w,[2 4]), 'k-', 'LineWidth', 1);
            end
            scatter(particles(:,1), particles(:,2), 6, weights, 'filled');
            plot(waypoints(:,1), waypoints(:,2), 'bs', 'MarkerSize', 8);
            plot(truePose(1), truePose(2), 'rp', 'MarkerSize', 12, ...
                 'MarkerFaceColor','r');
            title(sprintf('step %d', step), 'Color','k');
            xlabel('x (m)','Color','k'); ylabel('y (m)','Color','k');
            snapIdx = snapIdx + 1;
        end
    end

    [poseEst, Sigma, converged] = extractPoseFromParticles(particles, weights);
    err = norm(poseEst(1:2) - truePose(1:2));
    thErr = abs(atan2(sin(poseEst(3)-truePose(3)), cos(poseEst(3)-truePose(3))));

    fprintf('PF init truePose=[%.3f %.3f %.2f], est=[%.3f %.3f %.2f]\n', ...
        truePose, poseEst);
    fprintf('  xy error = %.3f m, theta error = %.3f rad\n', err, thErr);
    fprintf('  converged flag = %d\n', converged);

    pass = (err < 0.25) && (thErr < 0.3);

    sgtitle(sprintf('PF init: xy err %.3f m, theta err %.3f rad  %s', ...
        err, thErr, ternary(pass,'PASS','FAIL')), 'Color','k');
    exportgraphics(fig, fullfile(figPath, 'test_pf_init.png'), ...
        'BackgroundColor','white', 'Resolution',150);
    close(fig);

    if ~pass
        error('PF init failed: xy err %.3f, theta err %.3f', err, thErr);
    end
    fprintf('PF INIT TEST PASSED.\n');
end

function s = ternary(c,a,b), if c, s=a; else, s=b; end, end
