function test_beacon_update()
% TEST_BEACON_UPDATE  Verify that a beacon observation pulls the EKF mean
%   toward the ground-truth pose.

    codeDir = fileparts(fileparts(mfilename('fullpath')));
    addpath(codeDir);
    S = load(fullfile(fileparts(codeDir), 'practiceMap2026_4credit.mat'));
    beaconLoc = S.beaconLoc;

    truePose = [0.5; 0.0; 0.2];
    muBad = truePose + [0.3; -0.2; 0.1];
    Sigma = diag([0.1, 0.1, 0.05]);

    sensorOrigin = [0 0.08];

    % Pick a couple of beacons and synthesize observations from truePose.
    obsRows = [];
    for b = 1:min(3, size(beaconLoc,1))
        tag = beaconLoc(b, 1);
        dx = beaconLoc(b,2) - truePose(1);
        dy = beaconLoc(b,3) - truePose(2);
        rng_m = sqrt(dx^2 + dy^2);
        brg = atan2(dy, dx) - truePose(3);
        obsRows = [obsRows; tag, rng_m + 0.02*randn, brg + 0.01*randn];
    end

    [muNew, SigmaNew] = ekfCorrectBeacon(muBad, Sigma, obsRows, beaconLoc, ...
                                         0.1, 0.05, sensorOrigin);

    errBefore = norm(muBad(1:2) - truePose(1:2));
    errAfter  = norm(muNew(1:2) - truePose(1:2));
    fprintf('Beacon test: err before = %.3f m, after = %.3f m\n', errBefore, errAfter);

    fig = figure('Color','w', 'Position',[100 100 700 600]);
    hold on; axis equal; grid on;
    set(gca,'Color','w','XColor','k','YColor','k');
    plot(beaconLoc(:,2), beaconLoc(:,3), 'bs','MarkerSize',10,'MarkerFaceColor','b','DisplayName','Beacons');
    plot(truePose(1), truePose(2), 'gp', 'MarkerSize',14,'MarkerFaceColor','g','DisplayName','Truth');
    plot(muBad(1), muBad(2), 'rx','MarkerSize',12,'LineWidth',2,'DisplayName','Prior');
    plot(muNew(1), muNew(2), 'mo','MarkerSize',12,'LineWidth',2,'DisplayName','Posterior');
    legend('Location','best','TextColor','k');
    title(sprintf('Beacon update: %.3f \\rightarrow %.3f m',errBefore,errAfter),'Color','k');
    xlabel('x (m)','Color','k'); ylabel('y (m)','Color','k');

    outDir = fullfile(codeDir, 'figures', 'tests');
    if ~exist(outDir,'dir'), mkdir(outDir); end
    exportgraphics(fig, fullfile(outDir,'test_beacon_update.png'), ...
        'BackgroundColor','white','Resolution',150);
    close(fig);

    if errAfter > errBefore * 0.6
        error('Beacon correction did not improve pose estimate');
    end
    fprintf('BEACON UPDATE TEST PASSED.\n');
end
