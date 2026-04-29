function [dataStore] = finalCompetition(Robot, maxTime, offset_x, offset_y)
% FINALCOMPETITION  AMR MAE 5180 Final Competition main entry.
%
%   [dataStore] = finalCompetition(Robot, maxTime, offset_x, offset_y)
%
%   Pipeline:
%     1. Load compMap.mat from the current working directory.
%     2. Initialize a global dataStore (crash-safe via global scope).
%     3. Phase 1 -- rotate in place and run a particle filter over the
%        k candidate waypoint x orientation grid to resolve start pose.
%     4. Phase 2 -- continuously particle-filter pose using odometry + depth +
%        beacon observations; classify optional walls via Bayesian
%        log-odds; plan RRT paths between waypoints; drive via
%        feedback-linearization.
%     5. Phase 3 -- when done (or out of time), stop the robot and draw
%        the final map.
%
%   INPUTS
%       Robot       robot handle (simulator CreateRobot object or real
%                   Robot struct provided by course staff)
%       maxTime     seconds before forcing a stop
%       offset_x    camera x offset in the robot body frame (m)
%       offset_y    camera y offset in the robot body frame (m)
%
%   OUTPUTS
%       dataStore   struct with trajectory / sensor / optional-wall
%                   classification data as required by the spec
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    % ---- Defaults ----
    if nargin < 2 || isempty(maxTime),  maxTime = 300;  end     % 5 min sim, 7 min real
    if nargin < 3 || isempty(offset_x), offset_x = 0;   end
    if nargin < 4 || isempty(offset_y), offset_y = 0.08;end

    % ---- Load the competition map ----
    S = load('compMap.mat');
    map         = S.map;
    optWalls    = S.optWalls;
    waypoints   = S.waypoints;
    ECwaypoints = S.ECwaypoints;
    beaconLoc   = S.beaconLoc;

    % Add the environment boundary if it wasn't baked into `map`
    map = ensureBoundary(map);

    % ---- Initialize global dataStore for Ctrl+C safety ----
    global dataStore;  %#ok<GVMIS>
    dataStore = initializeDataStore(map, optWalls, waypoints, ECwaypoints, beaconLoc);

    % ---- Sensor / controller parameters ----
    sensorOrigin = [offset_x, offset_y];
    numRays = 9;
    FOV = 54 * pi/180;
    sensorAngles = linspace(FOV/2, -FOV/2, numRays);
    maxRange = 10;

    % Measurement noises
    sigmaDepth         = 0.08;
    sigmaBeaconRange   = 0.08;
    sigmaBeaconBearing = 0.04;

    % Particle-filter process / resampling parameters
    pfParams = struct('distNoiseBase',0.004, 'distNoiseScale',0.05, ...
                      'angleNoiseBase',0.006, 'angleNoiseScale',0.05, ...
                      'rougheningXY',0.006, 'rougheningTheta',0.015, ...
                      'resampleThreshold',0.5, 'clusterRadius',0.35);

    ctrlParams = struct('epsilon',0.15, 'closeEnough',0.12, ...
                        'maxV',0.20, 'Kp',0.8, 'wheel2Center',0.13);
    wpTolerance = 0.15;     % beep when within this many meters
    covBeepThresh = 0.12;   % trace(Sigma(1:2,1:2)) must be below this

    % ---- Start timer ----
    tic;
    wallClockTic = tic;
    noRobotCount = 0;

    % =========================================================
    % PHASE 1 -- INITIAL LOCALIZATION (particle filter + rotation)
    % =========================================================
    % The robot may be physically placed at ANY listed waypoint --
    % regular OR extra-credit. Spawn PF particles across both sets so
    % an EC start is recoverable. (Fixes the second-run failure where
    % the robot was started at EC4 but the PF was only given the 4
    % regular waypoints as candidates and locked onto WP1.)
    startCandidates = [waypoints; ECwaypoints];
    [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);
    [initPose, Sigma] = initialLocalization(Robot, dataStore, startCandidates, map, ...
        beaconLoc, sensorOrigin, sensorAngles, maxRange, ...
        sigmaDepth, sigmaBeaconRange, sigmaBeaconBearing, 240, 0.60);

    mu = initPose;
    [particles, weights] = latestPFState(dataStore, mu, Sigma, 360);
    dataStore.robotPose = [dataStore.robotPose; toc, mu'];

    % =========================================================
    % PHASE 2 -- SETUP PLANNING
    % =========================================================
    boundary = deriveBoundary(map);
    robotRadius = 0.17;

    unvisitedWP = waypoints;
    unvisitedEC = ECwaypoints;
    visitedWP = [];
    visitedEC = [];

    activeMap = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'ekf');
    planMap   = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'plan');
    order = planWaypointOrder(mu(1:2)', unvisitedWP, unvisitedEC);
    [path, pathIdx] = planLeg(planMap, boundary, mu(1:2)', order(1,:), robotRadius);
    dataStore.plannedPaths{end+1} = path;

    % =========================================================
    % PHASE 3 -- MAIN CONTROL LOOP
    % =========================================================
    lastOdomRow = size(dataStore.odometry, 1);
    bumpStopCooldown = 0;
    classifyCooldown = 0;
    bumpHistory = [];   % recent bump times (for stuck detection)

    while toc < maxTime && (~isempty(unvisitedWP) || ~isempty(unvisitedEC))

        % --- read sensors ---
        [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);

        % --- bump recovery ---
        if ~isempty(dataStore.bump) && bumpStopCooldown <= 0
            bumpRow = dataStore.bump(end, 2:end);
            if any(bumpRow([1 2 6]))  % BumpRight, BumpLeft, BumpFront
                [mu, Sigma] = handleBump(Robot, mu, Sigma);
                particles = sampleParticlesAroundPose(mu, Sigma, size(particles, 1));
                weights = ones(size(particles, 1), 1) / size(particles, 1);
                dataStore.events{end+1} = {toc, 'bump'};
                bumpStopCooldown = 5;

                bumpHistory = [bumpHistory, toc];
                % Remove bumps older than 20 s
                bumpHistory(bumpHistory < toc - 20) = [];

                % If 4+ bumps happened recently, relocalize with a mini PF.
                % The PF rotates the robot for up to ~30-45 s and appends
                % the resulting odometry rows to dataStore.odometry. Those
                % rows are *already* consumed by the PF posterior, so we
                % must advance lastOdomRow so the run PF does NOT re-integrate
                % them on the next iteration (that was the cause of the
                % "trajectory drifts far off the map" bug in the first
                % headless run).
                if numel(bumpHistory) >= 4
                    dataStore.events{end+1} = {toc, 'relocalize'};
                    try
                        [muNew, SigmaNew, dataStore] = initialLocalization( ...
                            Robot, dataStore, startCandidates, map, beaconLoc, ...
                            sensorOrigin, sensorAngles, maxRange, sigmaDepth, ...
                            sigmaBeaconRange, sigmaBeaconBearing, 180, 0.5);
                        mu = muNew; Sigma = SigmaNew;
                        [particles, weights] = latestPFState(dataStore, mu, Sigma, 360);
                        lastOdomRow = size(dataStore.odometry, 1);
                    catch me
                        warning('Relocalization failed: %s', me.message);
                    end
                    bumpHistory = [];
                end

                % Replan from current estimate
                order = planWaypointOrder(mu(1:2)', unvisitedWP, unvisitedEC);
                if ~isempty(order)
                    planMap = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'plan');
                    [path, pathIdx] = planLeg(planMap, boundary, mu(1:2)', order(1,:), robotRadius);
                    dataStore.plannedPaths{end+1} = path;
                end
                continue;
            end
        end
        bumpStopCooldown = max(0, bumpStopCooldown - 1);

        % --- continuous particle-filter localization ---
        prevMu = mu;
        newRows = [];
        if size(dataStore.odometry, 1) > lastOdomRow
            newRows = dataStore.odometry(lastOdomRow+1:end, :);
            lastOdomRow = size(dataStore.odometry, 1);
        end

        actualDepth = [];
        if ~isempty(dataStore.rsdepth)
            depthRow = dataStore.rsdepth(end, :);
            actualDepth = depthRow(3:end)';  % skip [t, dt]
        end

        global USE_BEACONS;  %#ok<GVMIS>
        if isempty(USE_BEACONS), USE_BEACONS = true; end
        beaconObs = [];
        if USE_BEACONS
            beaconObs = latestBeacons(dataStore, sensorOrigin);
        end

        [particles, weights, mu, Sigma, pfStats] = pfPredictUpdate( ...
            particles, weights, newRows, actualDepth, activeMap, sensorOrigin, ...
            sensorAngles, sigmaDepth, beaconObs, beaconLoc, ...
            sigmaBeaconRange, sigmaBeaconBearing, pfParams);

        if pfStats.resampled || mod(size(dataStore.robotPose, 1), 20) == 0
            dataStore.PFparticles{end+1} = particles;
            dataStore.PFweights{end+1} = weights;
        end

        if ~isempty(order) && norm(mu(1:2) - prevMu(1:2)) > 0.35
            planMap = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'plan');
            [path, pathIdx] = planLeg(planMap, boundary, mu(1:2)', order(1,:), robotRadius);
            dataStore.plannedPaths{end+1} = path;
        end

        % Log estimated pose
        dataStore.robotPose = [dataStore.robotPose; toc, mu'];

        % --- Optional-wall classification (every few iterations) ---
        classifyCooldown = classifyCooldown + 1;
        if classifyCooldown >= 3 && ~isempty(dataStore.rsdepth)
            dataStore.logOdds = classifyOptionalWalls(mu, ...
                dataStore.rsdepth(end, 3:end)', map, optWalls, ...
                dataStore.logOdds, sensorOrigin, sensorAngles, maxRange);
            classifyCooldown = 0;
            newActive = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'ekf');
            newPlan   = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'plan');
            if size(newActive,1) ~= size(activeMap,1)
                activeMap = newActive;
                % Replan current leg with latest planMap
                if ~isempty(order)
                    [path, pathIdx] = planLeg(newPlan, boundary, mu(1:2)', order(1,:), robotRadius);
                    dataStore.plannedPaths{end+1} = path;
                end
            end
        end

        % --- Check for waypoint arrival ---
        [unvisitedWP, unvisitedEC, visitedWP, visitedEC, beeped] = ...
            checkWaypoints(Robot, mu, Sigma, unvisitedWP, unvisitedEC, ...
                           visitedWP, visitedEC, wpTolerance, covBeepThresh, toc);
        if beeped
            dataStore.visitedWaypoints   = visitedWP;
            dataStore.visitedECWaypoints = visitedEC;
            dataStore.events{end+1} = {toc, 'beep'};

            % Update order
            order = planWaypointOrder(mu(1:2)', unvisitedWP, unvisitedEC);
            if isempty(order)
                break;
            end
            planMap = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'plan');
            [path, pathIdx] = planLeg(planMap, boundary, mu(1:2)', order(1,:), robotRadius);
            dataStore.plannedPaths{end+1} = path;
        end

        if isempty(unvisitedWP) && isempty(unvisitedEC), break; end

        % --- advance to next order entry if the current goal was reached ---
        if ~isempty(order)
            goal = order(1, :);
            if norm(mu(1:2)' - goal) < wpTolerance * 0.6
                % shouldn't happen without beep, but be defensive
                order = planWaypointOrder(mu(1:2)', unvisitedWP, unvisitedEC);
                if ~isempty(order)
                    planMap = getActiveMap(map, optWalls, dataStore.logOdds, 2.0, 'plan');
                    [path, pathIdx] = planLeg(planMap, boundary, mu(1:2)', order(1,:), robotRadius);
                end
            end
        end

        % --- trajectory control ---
        if ~isempty(path) && size(path,1) >= 2
            [cmdV, cmdW, pathIdx] = trajectoryController(mu, path, pathIdx, ctrlParams);
        else
            cmdV = 0; cmdW = 0;
        end

        % Slow down near the final target to improve localization
        if ~isempty(order) && norm(mu(1:2)' - order(1,:)) < 0.4
            cmdV = min(cmdV, 0.12);
        end
        if trace(Sigma(1:2,1:2)) > covBeepThresh
            cmdV = min(cmdV, 0.08);
        end

        try
            SetFwdVelAngVelCreate(Robot, cmdV, cmdW);
        catch
        end

        pause(0.03);
    end

    % ---- Stop ----
    try
        SetFwdVelAngVelCreate(Robot, 0, 0);
    catch
    end

    % =========================================================
    % FINAL OUTPUT
    % =========================================================
    dataStore.runDurationSec = toc(wallClockTic);
    try
        runsDir = fullfile(pwd, 'figures', 'runs');
        if ~exist(runsDir, 'dir')
            mkdir(runsDir);
        end
        ts = datestr(now, 'yyyymmdd_HHMMSS');
        stampedPath = fullfile(runsDir, sprintf('map_run_%s.png', ts));
        latestPath = fullfile(pwd, 'figures', 'final_run.png');
        fig = plotFinalMap(dataStore, map, optWalls, dataStore.logOdds, 2.0, ...
            {latestPath, stampedPath});
        fprintf('Saved map figure: %s\n', latestPath);
        fprintf('Saved archived map figure: %s\n', stampedPath);
        fprintf('finalCompetition wall-clock duration: %.2f s (%.2f min)\n', ...
            dataStore.runDurationSec, dataStore.runDurationSec / 60);
    catch me
        warning('plotFinalMap failed: %s', me.message);
    end
end


% ---------------- helpers ----------------

function [path, pathIdx] = planLeg(map, boundary, startXY, goalXY, radius)
    try
        rng(sum(100*clock), 'twister');
        path = buildRRT(map, boundary, startXY, goalXY, radius);
    catch
        path = [];
    end
    if isempty(path) || size(path,1) < 2
        % Simple fallback: straight line
        path = [startXY; goalXY];
    end
    pathIdx = 1;
end


function beaconObs = latestBeacons(dataStore, sensorOrigin)
% Extract beacon observations with the latest timestamp (within 0.5 s) and
% convert from camera (X forward, Y left) to body-frame (range, bearing).
    beaconObs = [];
    if isempty(dataStore.beacon) || isempty(dataStore.rsdepth), return; end
    tLast = dataStore.rsdepth(end, 1);
    mask = abs(dataStore.beacon(:, 1) - tLast) < 0.5;
    rows = dataStore.beacon(mask, :);
    if isempty(rows), return; end

    tags = rows(:, 3);
    Xc   = rows(:, 4);
    Yc   = rows(:, 5);

    bx = Xc + sensorOrigin(1);
    by = Yc + sensorOrigin(2);
    rng_ = sqrt(bx.^2 + by.^2);
    brg = atan2(by, bx);
    beaconObs = [tags, rng_, brg];
end


function [particles, weights] = latestPFState(dataStore, mu, Sigma, nParticles)
% Use the latest initialization PF cloud when available; otherwise seed a
% compact cloud around the current pose estimate.
    if isfield(dataStore, 'PFparticles') && ~isempty(dataStore.PFparticles) && ...
            ~isempty(dataStore.PFparticles{end})
        particles = dataStore.PFparticles{end};
        if isfield(dataStore, 'PFweights') && numel(dataStore.PFweights) >= numel(dataStore.PFparticles) && ...
                ~isempty(dataStore.PFweights{end})
            weights = dataStore.PFweights{end};
        else
            weights = ones(size(particles, 1), 1) / size(particles, 1);
        end
        weights = weights(:) / sum(weights(:));
        return;
    end

    particles = sampleParticlesAroundPose(mu, Sigma, nParticles);
    weights = ones(size(particles, 1), 1) / size(particles, 1);
end


function particles = sampleParticlesAroundPose(mu, Sigma, nParticles)
    if nargin < 3 || isempty(nParticles), nParticles = 360; end
    Sigma = (Sigma + Sigma') / 2 + diag([0.01, 0.01, 0.03]);
    [V, D] = eig(Sigma);
    D = diag(max(diag(D), 1e-6));
    L = V * sqrt(D);
    particles = repmat(mu(:)', nParticles, 1) + randn(nParticles, 3) * L';
    particles(:, 3) = atan2(sin(particles(:, 3)), cos(particles(:, 3)));
end


function map = ensureBoundary(map)
% If the competition map does not include the outer boundary, add the
% standard 10 m x 8 m boundary (this is the lab practice environment).
    if isempty(map), return; end
    xs = [map(:,1); map(:,3)];
    ys = [map(:,2); map(:,4)];
    % Heuristic: if the extents are smaller than 6 m x 5 m, add a standard
    % boundary (practice map has inner rectangle at +/-3.048, +/-2.286)
    hasOuter = (min(xs) < -4.5) || (max(xs) > 4.5) || ...
               (min(ys) < -3.5) || (max(ys) > 3.5);
    if ~hasOuter
        boundary = [ -5 -4  5 -4;  5 -4  5  4;  5  4 -5  4; -5  4 -5 -4 ];
        map = [map; boundary];
    end
end


function bnd = deriveBoundary(map)
    xs = [map(:,1); map(:,3)];
    ys = [map(:,2); map(:,4)];
    bnd = [min(xs), min(ys), max(xs), max(ys)];
end
