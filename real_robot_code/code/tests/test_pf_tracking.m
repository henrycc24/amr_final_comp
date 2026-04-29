function test_pf_tracking()
% TEST_PF_TRACKING  Synthetic continuous PF tracking test.
%   Simulates a robot moving through the practice map with noisy odometry and
%   depth readings, then verifies the PF estimate remains close to truth.

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);
    S = load(fullfile(fileparts(codeDir), 'practiceMap2026_4credit.mat'));
    boundary = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
    map = [S.map; boundary];

    sensorOrigin = [0, 0.08];
    FOV = 54 * pi/180;
    numRays = 9;
    sensorAngles = linspace(FOV/2, -FOV/2, numRays);
    sigmaDepth = 0.10;

    rng(2);
    M = 450;
    trueP = [-4; 2; 0.1];
    initSigma = diag([0.08, 0.08, 0.10]);
    particles = repmat(trueP', M, 1) + randn(M, 3) * chol(initSigma);
    particles(:, 3) = atan2(sin(particles(:, 3)), cos(particles(:, 3)));
    weights = ones(M, 1) / M;

    params = struct('distNoiseBase',0.004, 'distNoiseScale',0.05, ...
                    'angleNoiseBase',0.006, 'angleNoiseScale',0.05, ...
                    'rougheningXY',0.005, 'rougheningTheta',0.012, ...
                    'resampleThreshold',0.5);

    N = 90;
    truePoses = zeros(N, 3);
    estPoses = zeros(N, 3);
    essFrac = zeros(N, 1);

    for t = 1:N
        d = 0.045;
        phi = 0.02 + 0.015 * sin(t / 13);

        trueP = integrateOdom(trueP, d, phi);
        trueP = trueP(:, end);
        truePoses(t, :) = trueP';

        dNoisy = d + 0.004 * randn;
        phiNoisy = phi + 0.006 * randn;
        z = raycast(trueP, map, sensorOrigin, sensorAngles, 10);
        z = max(z + sigmaDepth * randn(numRays, 1), 0.01);

        [particles, weights, mu, ~, stats] = pfPredictUpdate( ...
            particles, weights, [t, dNoisy, phiNoisy], z, map, sensorOrigin, ...
            sensorAngles, sigmaDepth, [], S.beaconLoc, 0.08, 0.04, params);

        estPoses(t, :) = mu';
        essFrac(t) = stats.essFrac;
    end

    err = sqrt(mean(sum((truePoses(:, 1:2) - estPoses(:, 1:2)).^2, 2)));
    finalErr = norm(truePoses(end, 1:2) - estPoses(end, 1:2));
    fprintf('PF tracking RMSE (xy) = %.4f m, final err = %.4f m\n', err, finalErr);

    fig = figure('Color','w', 'Position',[100 100 1000 650]);
    subplot(1, 2, 1);
    hold on; axis equal; grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
    for w = 1:size(map, 1)
        plot(map(w, [1 3]), map(w, [2 4]), 'k-', 'LineWidth', 1);
    end
    plot(truePoses(:,1), truePoses(:,2), 'g-', 'LineWidth', 2, 'DisplayName','Truth');
    plot(estPoses(:,1), estPoses(:,2), 'b--', 'LineWidth', 2, 'DisplayName','PF');
    plot(truePoses(1,1), truePoses(1,2), 'ko', 'MarkerFaceColor','g');
    plot(truePoses(end,1), truePoses(end,2), 'ks', 'MarkerFaceColor','g');
    legend('Location','best','TextColor','k');
    title(sprintf('PF tracking: RMSE %.3f m', err), 'Color','k');
    xlabel('x (m)','Color','k'); ylabel('y (m)','Color','k');

    subplot(1, 2, 2);
    plot(1:N, essFrac, 'b-', 'LineWidth', 1.5);
    grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
    ylim([0 1]);
    title('Effective sample size fraction', 'Color','k');
    xlabel('step','Color','k'); ylabel('ESS / M','Color','k');

    outDir = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir, 'dir'), mkdir(outDir); end
    exportgraphics(fig, fullfile(outDir, 'test_pf_tracking.png'), ...
        'BackgroundColor','white', 'Resolution',150);
    close(fig);

    if err > 0.30 || finalErr > 0.45
        error('PF tracking failed: RMSE %.4f, final err %.4f', err, finalErr);
    end
    fprintf('PF TRACKING TEST PASSED.\n');
end
