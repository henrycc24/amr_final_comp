function [initPose, initSigma, dataStore] = initialLocalization( ...
        Robot, dataStore, waypoints, map, beaconLoc, ...
        sensorOrigin, sensorAngles, maxRange, sigmaDepth, ...
        sigmaBeaconRange, sigmaBeaconBearing, Nparticles, rotSpeed)
% INITIALLOCALIZATION  Rotate in place and use a particle filter to resolve
% the robot's starting pose among the k candidate waypoints.
%
%   [initPose, initSigma, dataStore] = initialLocalization(Robot, dataStore,
%       waypoints, map, beaconLoc, sensorOrigin, sensorAngles, maxRange,
%       sigmaDepth, sigmaBeaconRange, sigmaBeaconBearing, Nparticles,
%       rotSpeed)
%
%   Behavior
%     1. Spawn particles across (waypoints x orientations).
%     2. Rotate in place at rotSpeed (rad/s) for ~ 1.3 * full turn.
%     3. At each iteration read sensors, update weights with depth and any
%        beacon observations, resample, continue.
%     4. Stop rotating early if the particle cloud converges (tight cluster
%        around a single waypoint).
%
%   OUTPUTS
%       initPose    3-by-1 initial [x; y; theta] estimate
%       initSigma   3-by-3 initial covariance (for the EKF)
%       dataStore   updated (with appended sensor rows + robotPose entries)
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    global dataStore;  %#ok<GVMIS> % keep parity with the main function
    if isempty(dataStore) && nargout >= 3
        dataStore = struct;
    end

    if nargin < 12 || isempty(Nparticles),       Nparticles = 360;        end
    if nargin < 13 || isempty(rotSpeed),         rotSpeed   = 0.55;        end
    if nargin < 9  || isempty(sigmaDepth),       sigmaDepth = 0.20;        end
    if nargin < 10 || isempty(sigmaBeaconRange), sigmaBeaconRange = 0.15;  end
    if nargin < 11 || isempty(sigmaBeaconBearing), sigmaBeaconBearing=0.08;end

    orientationsPerWP = max(18, ceil(Nparticles / max(size(waypoints,1),1)));
    particles = initializeParticles(waypoints, Nparticles, orientationsPerWP);
    M = size(particles, 1);
    weights = ones(M, 1) / M;

    % record initial
    dataStore.PFparticles = {particles};
    dataStore.PFweights   = {weights};

    noRobotCount = 0;
    rotationBudget = 2 * pi * 1.25;       % up to ~1.25 turns (was 1.7)
    rotationDone   = 0;
    lastOdomRow    = size(dataStore.odometry, 1);

    SetFwdVelAngVelCreate(Robot, 0, rotSpeed);
    tStart = tic;
    maxWall = 30;  % seconds cap for the entire phase (was 45)

    converged = false;
    while rotationDone < rotationBudget && toc(tStart) < maxWall
        [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);

        % Accumulate rotation via odometry (deltaA)
        if size(dataStore.odometry, 1) > lastOdomRow
            newRows = dataStore.odometry(lastOdomRow+1:end, :);
            rotationDone = rotationDone + sum(abs(newRows(:, 3)));
            % Also propagate particles by the odometry delta (rotation only)
            for i = 1:size(newRows, 1)
                dA = newRows(i, 3);
                dD = newRows(i, 2);
                for m = 1:M
                    pNew = integrateOdom(particles(m,:)', dD, dA);
                    particles(m,:) = pNew(:,end)';
                end
                % small noise on rotation to avoid particle starvation
                particles(:,3) = particles(:,3) + 0.02 * randn(M,1);
            end
            lastOdomRow = size(dataStore.odometry, 1);
        end

        % Latest sensor readings
        if isempty(dataStore.rsdepth)
            pause(0.05); continue;
        end
        depthRow = dataStore.rsdepth(end, :);
        % Drop time fields: [t, dt, d1..d9]
        actualDepth = depthRow(3:end)';

        % Beacon observations from this iteration: last rows with t ~ now
        beaconObs = latestBeacons(dataStore, sensorOrigin);

        weights = updateParticleWeights(particles, weights, actualDepth, ...
                    map, sensorOrigin, sensorAngles, sigmaDepth, ...
                    beaconObs, beaconLoc, sigmaBeaconRange, sigmaBeaconBearing);

        % Effective sample size -> resample when low
        ess = 1 / sum(weights.^2);
        if ess < M/2
            [particles, weights] = resampleParticles(particles, weights);
        end

        % Keep only the most recent snapshot plus the initial to save memory
        if numel(dataStore.PFparticles) >= 2
            dataStore.PFparticles{end} = particles;
            dataStore.PFweights{end}   = weights;
        else
            dataStore.PFparticles{end+1} = particles;
            dataStore.PFweights{end+1}   = weights;
        end

        [~, ~, converged] = extractPoseFromParticles(particles, weights);
        if converged && rotationDone > pi*0.6
            break;  % already converged after at least ~third turn (was 0.8)
        end
        pause(0.02);
    end

    SetFwdVelAngVelCreate(Robot, 0, 0);
    pause(0.1);

    [pose, Sigma, converged] = extractPoseFromParticles(particles, weights);

    % If not converged, inflate Sigma so the EKF is appropriately uncertain.
    if ~converged
        Sigma = Sigma + diag([0.1 0.1 0.25]);
    end

    initPose  = pose;
    initSigma = Sigma;

    % Append as the first robotPose estimate
    dataStore.robotPose = [dataStore.robotPose; ...
                           toc(tStart), initPose'];
end


function beaconObs = latestBeacons(dataStore, sensorOrigin)
% Extract the most recent beacon detections and convert camera-frame
% observations [X_cam, Y_cam] to (range, bearing) in the robot body frame.
    beaconObs = [];
    if isempty(dataStore.beacon) || isempty(dataStore.rsdepth), return; end
    tLast = dataStore.rsdepth(end, 1);
    % Use any beacon row with timestamp within 0.5 s of the latest sensor
    % reading (covers jitter while avoiding stale detections).
    mask = abs(dataStore.beacon(:, 1) - tLast) < 0.5;
    rows = dataStore.beacon(mask, :);
    if isempty(rows), return; end

    % rows: [t, dt, tagNum, X_cam, Y_cam, rot]
    tags = rows(:, 3);
    Xc   = rows(:, 4);
    Yc   = rows(:, 5);

    % Convert camera-frame (X forward, Y left) to robot body frame
    % (sensorOrigin offset). For range/bearing we translate to body origin:
    %   body_x = Xc + sensorOrigin(1)
    %   body_y = Yc + sensorOrigin(2)
    bx = Xc + sensorOrigin(1);
    by = Yc + sensorOrigin(2);
    rng = sqrt(bx.^2 + by.^2);
    brg = atan2(by, bx);
    beaconObs = [tags, rng, brg];
end
