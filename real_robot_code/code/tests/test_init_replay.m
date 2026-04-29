function test_init_replay()
% TEST_INIT_REPLAY  Regression for the second-run init-localization failure.
%
%   Loads the real-robot dataStore that was saved when the second
%   competition run failed (`datastore_second_run.mat`). The robot was
%   physically placed at EC4 = (-1.83, 1.67) but `finalCompetition.m`
%   was only passing the 4 regular waypoints to `initialLocalization`,
%   so the PF could not represent an EC start and locked onto WP1
%   (2.4 m off). Every "visited" beep that followed was therefore a
%   false positive.
%
%   This test re-runs the Phase-1 rotation window (t < 6 s) of the saved
%   sensor stream through the PF init pipeline twice:
%
%     - Buggy   : candidate set = waypoints (only 4)        -> expected
%                                                            to lock on
%                                                            WP1.
%     - Fixed   : candidate set = [waypoints; ECwaypoints]  -> expected
%                                                            to converge
%                                                            within 0.30
%                                                            m of the
%                                                            truth start
%                                                            at EC4.
%
%   It asserts both behaviours, draws a side-by-side comparison figure
%   to figures/tests/test_init_replay.png, and prints PASS/FAIL.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);

    realRoot = fileparts(codeDir);
    matPath = fullfile(realRoot, 'datastore_second_run.mat');
    if ~exist(matPath, 'file')
        error('test_init_replay: required data file missing: %s', matPath);
    end
    S = load(matPath);
    ds = S.dataStore;

    map         = ds.map;
    waypoints   = ds.waypoints;
    ECwaypoints = ds.ECwaypoints;
    beaconLoc   = ds.beaconLoc;
    truth       = ds.truthPose;

    % Same boundary logic as finalCompetition's ensureBoundary
    xs = [map(:,1); map(:,3)];
    ys = [map(:,2); map(:,4)];
    hasOuter = (min(xs) < -4.5) || (max(xs) > 4.5) || ...
               (min(ys) < -3.5) || (max(ys) > 3.5);
    if ~hasOuter
        boundary = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
        map = [map; boundary];
    end

    truthStart = truth(1, 2:3);

    % ---- Sensor / PF parameters (match finalCompetition.m) ----
    sensorOrigin = [0, 0.08];
    FOV = 54 * pi/180;
    numRays = 9;
    sensorAngles = linspace(FOV/2, -FOV/2, numRays);
    sigmaDepth = 0.08;
    sigmaBeaconRange = 0.08;
    sigmaBeaconBearing = 0.04;

    % Phase-1 rotation window. The first false beep was at t = 6.10 s, so
    % use everything strictly before that as the init window.
    tEnd = 6.0;
    odom    = ds.odometry(ds.odometry(:, 1) <= tEnd, :);
    depths  = ds.rsdepth(ds.rsdepth(:, 1) <= tEnd, :);
    if isempty(ds.beacon)
        beacons = [];
    else
        beacons = ds.beacon(ds.beacon(:, 1) <= tEnd, :);
    end

    % Sanity: we should have a meaningful number of rotation samples.
    if size(odom, 1) < 3 || size(depths, 1) < 3
        error('test_init_replay: too few sensor rows in the rotation window (odom=%d, depth=%d).', ...
              size(odom, 1), size(depths, 1));
    end

    % ---- Run buggy and fixed init replays ----
    [muBuggy, particlesBuggy] = replayInit(waypoints, ...
        odom, depths, beacons, map, beaconLoc, sensorOrigin, sensorAngles, ...
        sigmaDepth, sigmaBeaconRange, sigmaBeaconBearing);

    [muFixed, particlesFixed] = replayInit([waypoints; ECwaypoints], ...
        odom, depths, beacons, map, beaconLoc, sensorOrigin, sensorAngles, ...
        sigmaDepth, sigmaBeaconRange, sigmaBeaconBearing);

    errBuggy = norm(muBuggy(1:2)' - truthStart);
    errFixed = norm(muFixed(1:2)' - truthStart);

    dBugWP = sqrt(sum((waypoints - muBuggy(1:2)').^2, 2));
    [minBugWP, bugWPidx] = min(dBugWP);

    dFixEC = sqrt(sum((ECwaypoints - muFixed(1:2)').^2, 2));
    [minFixEC, fixECidx] = min(dFixEC);

    fprintf('\n--- test_init_replay summary ---\n');
    fprintf('Truth start                 : (%6.3f, %6.3f) (~ EC4)\n', ...
        truthStart(1), truthStart(2));
    fprintf('Buggy  (waypoints only)     : est=(%6.3f, %6.3f)  err=%5.3f m  -> WP%d at %.3f m\n', ...
        muBuggy(1), muBuggy(2), errBuggy, bugWPidx, minBugWP);
    fprintf('Fixed  (waypoints + EC)     : est=(%6.3f, %6.3f)  err=%5.3f m  -> EC%d at %.3f m\n', ...
        muFixed(1), muFixed(2), errFixed, fixECidx, minFixEC);

    % ---- Comparison figure ----
    fig = figure('Color','w', 'Position', [100 100 1400 620]);
    titles = { ...
        sprintf('BUGGY: candidates = waypoints only   (err vs truth = %.2f m)', errBuggy), ...
        sprintf('FIXED: candidates = [waypoints; ECwaypoints]   (err vs truth = %.2f m)', errFixed)};
    clouds    = {particlesBuggy, particlesFixed};
    estimates = {muBuggy,        muFixed};

    for j = 1:2
        subplot(1, 2, j); hold on; axis equal; grid on;
        set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
        for w = 1:size(map, 1)
            plot(map(w, [1 3]), map(w, [2 4]), 'k-', 'LineWidth', 1.4);
        end
        scatter(clouds{j}(:,1), clouds{j}(:,2), 8, 'o', ...
                'MarkerFaceColor', [1 0.55 0], ...
                'MarkerEdgeColor', 'none', ...
                'MarkerFaceAlpha', 0.45);
        % Regular waypoints: blue squares
        plot(waypoints(:,1), waypoints(:,2), 's', ...
             'MarkerSize', 12, ...
             'MarkerEdgeColor', [0.05 0.43 0.99], ...
             'MarkerFaceColor', [0.81 0.89 1.00], ...
             'LineWidth', 1.6);
        for k = 1:size(waypoints, 1)
            text(waypoints(k,1) + 0.1, waypoints(k,2) + 0.15, sprintf('WP%d', k), ...
                 'Color', [0.05 0.43 0.99], 'FontWeight', 'bold');
        end
        % EC waypoints: purple diamonds
        plot(ECwaypoints(:,1), ECwaypoints(:,2), 'd', ...
             'MarkerSize', 12, ...
             'MarkerEdgeColor', [0.48 0.00 0.70], ...
             'MarkerFaceColor', [0.95 0.83 1.00], ...
             'LineWidth', 1.6);
        for k = 1:size(ECwaypoints, 1)
            text(ECwaypoints(k,1) + 0.1, ECwaypoints(k,2) - 0.20, sprintf('EC%d', k), ...
                 'Color', [0.48 0.00 0.70], 'FontWeight', 'bold');
        end
        % Truth start: red star
        plot(truthStart(1), truthStart(2), 'p', ...
             'MarkerSize', 18, ...
             'MarkerEdgeColor', 'k', ...
             'MarkerFaceColor', 'r', ...
             'LineWidth', 1.0);
        % Estimate: black plus
        plot(estimates{j}(1), estimates{j}(2), '+', ...
             'MarkerSize', 16, 'LineWidth', 2.5, 'Color', 'k');

        title(titles{j}, 'Color', 'k', 'FontSize', 11);
        xlabel('x (m)', 'Color', 'k'); ylabel('y (m)', 'Color', 'k');
        xlim([-3.5, 3.5]); ylim([-2.5, 2.5]);
    end

    sgtitle({'Init localization replay on datastore\_second\_run.mat (rotation window t < 6 s)', ...
             'Robot truly started at EC4. Adding EC waypoints to the candidate set fixes the false WP1 lock.'}, ...
            'Color', 'k', 'FontSize', 12);

    outDir = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir, 'dir'), mkdir(outDir); end
    figPath = fullfile(outDir, 'test_init_replay.png');
    exportgraphics(fig, figPath, 'BackgroundColor', 'white', 'Resolution', 150);
    close(fig);

    % ---- Assertions ----
    failures = {};
    if minBugWP > 0.45
        failures{end+1} = sprintf( ...
            'Buggy variant did not collapse onto any regular WP (closest WP%d at %.2f m).', ...
            bugWPidx, minBugWP);
    end
    if errBuggy < 1.5
        failures{end+1} = sprintf( ...
            'Buggy variant was unexpectedly close to truth (%.2f m); the failure mode no longer reproduces.', ...
            errBuggy);
    end
    if errFixed > 0.30
        failures{end+1} = sprintf( ...
            'Fixed variant did not converge near the truth EC start (err = %.2f m).', ...
            errFixed);
    end
    if ~isempty(failures)
        for k = 1:numel(failures)
            fprintf('!! %s\n', failures{k});
        end
        error('test_init_replay FAILED.');
    end

    fprintf( ...
        'TEST_INIT_REPLAY PASSED.  Buggy locked on WP%d (%.2f m off truth); Fixed converged %.2f m from truth (EC%d).\n', ...
        bugWPidx, errBuggy, errFixed, fixECidx);
    fprintf('Figure: %s\n', figPath);
end


% ====================== helpers ======================

function [mu, particles] = replayInit(candidates, odom, depths, beacons, ...
        map, beaconLoc, sensorOrigin, sensorAngles, sigmaDepth, ...
        sigmaBeaconRange, sigmaBeaconBearing)
% REPLAYINIT  Re-run the PF init pipeline against the saved sensor rows.

    rng(42, 'twister');

    Nparticles = 240;
    orientationsPerWP = max(18, ceil(Nparticles / max(size(candidates, 1), 1)));
    particles = initializeParticles(candidates, Nparticles, orientationsPerWP);
    M = size(particles, 1);
    weights = ones(M, 1) / M;

    odomIdx = 1;
    nOdom = size(odom, 1);

    for i = 1:size(depths, 1)
        tDepth = depths(i, 1);

        % Propagate particles through every odometry row at or before tDepth.
        while odomIdx <= nOdom && odom(odomIdx, 1) <= tDepth
            d   = odom(odomIdx, 2);
            phi = odom(odomIdx, 3);
            dNoise   = 0.004 * randn(M, 1);
            phiNoise = 0.006 * randn(M, 1);
            for m = 1:M
                p = integrateOdom(particles(m, :)', d + dNoise(m), phi + phiNoise(m));
                particles(m, :) = p(:, end)';
            end
            particles(:, 3) = particles(:, 3) + 0.02 * randn(M, 1);
            particles(:, 3) = atan2(sin(particles(:, 3)), cos(particles(:, 3)));
            odomIdx = odomIdx + 1;
        end

        % Depth update for this row.
        actualDepth = depths(i, 3:end)';

        % Beacon detections within 0.5 s of this depth row (mirrors finalCompetition's latestBeacons).
        beaconObs = [];
        if ~isempty(beacons)
            mask = abs(beacons(:, 1) - tDepth) < 0.5;
            rows = beacons(mask, :);
            if ~isempty(rows)
                tags = rows(:, 3);
                Xc = rows(:, 4); Yc = rows(:, 5);
                bx = Xc + sensorOrigin(1);
                by = Yc + sensorOrigin(2);
                rng_ = sqrt(bx.^2 + by.^2);
                brg = atan2(by, bx);
                beaconObs = [tags, rng_, brg]; %#ok<AGROW>
            end
        end

        weights = updateParticleWeights(particles, weights, actualDepth, ...
            map, sensorOrigin, sensorAngles, sigmaDepth, beaconObs, beaconLoc, ...
            sigmaBeaconRange, sigmaBeaconBearing);

        ess = 1 / sum(weights .^ 2);
        if ess < M / 2
            [particles, weights] = resampleParticles(particles, weights);
            particles(:, 1:2) = particles(:, 1:2) + 0.006 * randn(M, 2);
            particles(:, 3)   = particles(:, 3)   + 0.015 * randn(M, 1);
            particles(:, 3)   = atan2(sin(particles(:, 3)), cos(particles(:, 3)));
        end
    end

    [mu, ~, ~] = extractPoseFromParticles(particles, weights);
end
