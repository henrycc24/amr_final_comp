function test_ekf()
% TEST_EKF  Synthetic EKF trajectory test with noisy odometry + depth.
%   Simulates a robot moving on an arc across the practice map with the
%   ground-truth pose rolling out via integrateOdom. At each step the
%   depth reading is generated from the ground-truth pose (with noise),
%   then fed through ekfPredict + ekfCorrectDepth. We report RMSE.

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);
    S = load(fullfile(fileparts(codeDir), 'practiceMap2026_4credit.mat'));
    boundary = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
    map = [S.map; boundary];

    sensorOrigin = [0, 0.08];
    FOV = 54 * pi/180;
    numRays = 9;
    angles = linspace(FOV/2, -FOV/2, numRays);
    sigmaDepth = 0.1;

    Rproc = diag([0.002, 0.002, 0.005]);  % process noise
    mu = [-4; 2; 0];
    trueP = mu;
    Sigma = diag([0.05, 0.05, 0.05]);

    N = 80;
    truePoses = zeros(N, 3);
    estPoses  = zeros(N, 3);
    rng(1);

    for t = 1:N
        d = 0.04;
        phi = 0.03;

        % Ground-truth update
        trueP = integrateOdom(trueP, d, phi);
        trueP = trueP(:, end);
        truePoses(t, :) = trueP';

        % Noisy odometry fed to the filter
        dNoisy = d + 0.003 * randn;
        phiNoisy = phi + 0.005 * randn;

        [mu, Sigma] = ekfPredict(mu, Sigma, dNoisy, phiNoisy, Rproc);

        % Synthetic depth reading
        z = raycast(trueP, map, sensorOrigin, angles, 10);
        z = z + sigmaDepth * randn(numRays, 1);
        z = max(z, 0.01);

        [mu, Sigma] = ekfCorrectDepth(mu, Sigma, z, map, sensorOrigin, ...
                                      angles, sigmaDepth, 1.0);
        estPoses(t, :) = mu';
    end

    err = sqrt(mean(sum((truePoses(:,1:2) - estPoses(:,1:2)).^2, 2)));
    fprintf('EKF RMSE (xy) = %.4f m\n', err);

    fig = figure('Color','w', 'Position',[100 100 900 600]);
    hold on; axis equal; grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
    for w = 1:size(map,1)
        plot(map(w,[1 3]), map(w,[2 4]), 'k-', 'LineWidth', 1);
    end
    plot(truePoses(:,1), truePoses(:,2), 'g-', 'LineWidth', 2, 'DisplayName','Truth');
    plot(estPoses(:,1),  estPoses(:,2),  'b--','LineWidth', 2, 'DisplayName','EKF');
    plot(truePoses(1,1), truePoses(1,2), 'ko', 'MarkerSize',8, 'MarkerFaceColor','g');
    plot(truePoses(end,1), truePoses(end,2), 'ks','MarkerSize',8, 'MarkerFaceColor','g');
    legend('Location','best','TextColor','k');
    title(sprintf('EKF synthetic test: RMSE = %.3f m', err), 'Color','k');
    xlabel('x (m)','Color','k'); ylabel('y (m)','Color','k');

    outDir = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir,'dir'), mkdir(outDir); end
    exportgraphics(fig, fullfile(outDir,'test_ekf.png'), ...
        'BackgroundColor','white','Resolution',150);
    close(fig);

    if err > 0.25
        error('EKF RMSE too high: %.4f', err);
    end
    fprintf('EKF TEST PASSED.\n');
end
