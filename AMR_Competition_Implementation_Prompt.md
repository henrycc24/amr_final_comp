# AMR Final Competition — Full MATLAB Implementation Prompt

## Your Task

You are helping me build the complete MATLAB codebase for my Autonomous Mobile Robots (AMR) final competition. The competition runs on an iRobot Create in a simulator environment. I need you to produce **all** the MATLAB files needed, organized as described below, with the main entry point being `finalCompetition.m`.

Read this entire document carefully before writing any code. Every section below specifies exactly what the code must do, what interfaces it must respect, and what algorithmic choices to make.

---

## 1. Competition Rules & Constraints

### 1.1 Environment
- The robot operates in a 2D walled environment.
- Walls are line segments. The map file `compMap.mat` is placed in the working directory and contains:
  - `map` — n×4 matrix of known wall segments `[x1, y1, x2, y2]`
  - `optWalls` — m×4 matrix of optional wall segments (may or may not physically exist)
  - `waypoints` — k×2 matrix of waypoint locations `[x, y]`. The robot starts at one of these.
  - `ECwaypoints` — j×2 matrix of extra-credit waypoints `[x, y]` (harder to reach, worth more points)
  - `beaconLoc` — b×3 matrix of AprilTag beacon locations `[tagNum, x, y]`
- Optional walls will NOT block off areas entirely. They do not appear or disappear during a run.
- No optional walls are visible from any starting position.
- Physical walls have ~0.1 m thickness; wall coordinates represent the center line.

### 1.2 Robot
- iRobot Create with differential drive.
- Sensors: bump sensors (left/right/front), Realsense depth camera, AprilTag beacon detector.
- Max speed: 0.2 m/s.
- Odometry is noisy (wheel encoders).
- No ground truth / overhead localization is available.

### 1.3 Starting Conditions
- Robot starts at one of the k waypoint positions with **unknown orientation**.
- It does NOT start at an EC waypoint.

### 1.4 Scoring (5-minute time limit for simulator)
- +10 points per correct waypoint visited
- +20 points per correct EC waypoint visited
- −5 points each time the robot incorrectly indicates it is at a waypoint (false beep)
- +10 points per optional wall correctly classified (present or absent)
- −10 points per optional wall incorrectly classified (no penalty if left undetermined)
- +10 × (time_limit_minutes − actual_time_minutes) bonus if ALL waypoints and EC waypoints are visited before time expires

### 1.5 Waypoint Rules
- Robot must beep (use `BeepRoomba(Robot)`) when it believes it has reached a waypoint.
- A waypoint is considered reached if the robot is within 0.2 m of it (assessed visually).
- False beeps cost −5 points, so only beep when confident.

### 1.6 Required Output
The code must output:
1. A `dataStore` struct containing: robot pose history, odometry, depth data, bump data, beacon data, list of visited waypoints.
2. A final plot showing: known walls (black), optional walls classified present (black), optional walls undetermined (red), optional walls classified absent (not drawn), robot trajectory, visited vs unvisited waypoints.

### 1.7 Code Constraints
- Main function signature: `[dataStore] = finalCompetition(Robot, maxTime, offset_x, offset_y)`
- `Robot` comes from course staff initialization.
- `offset_x`, `offset_y` are camera offsets provided by course staff.
- Must load `compMap.mat` from the current working directory.
- Must NOT include any simulator or Create toolbox files in the submission.
- Use a **global variable** for `dataStore` so data is preserved if the program is Ctrl+C killed.

---

## 2. Simulator API Reference

You must use the following simulator/toolbox functions. Do NOT invent function signatures — use exactly these:

### 2.1 Robot Control
```matlab
SetFwdVelAngVelCreate(Robot, forwardVel, angularVel)
% forwardVel in m/s (max 0.2), angularVel in rad/s

BeepRoomba(Robot)
% Makes the robot beep — use this to indicate waypoint reached

travelDist(Robot, vel, dist)
% Drive straight: vel in m/s, dist in meters

turnAngle(Robot, vel, angle)
% Turn in place: vel in rad/s, angle in degrees (positive = CCW)
```

### 2.2 Sensor Reading
```matlab
[noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore)
% Reads all sensors and appends to dataStore
% After calling this, the latest sensor data is in the last row of:
%   dataStore.truthPose     — [t, x, y, theta] (NOT available in competition, only for debugging)
%   dataStore.odometry      — [t, x, y, theta] from wheel encoders
%   dataStore.rsdepth       — [t, depth_1, depth_2, ..., depth_n] Realsense depth readings
%   dataStore.bump          — [t, left, right, front] bump sensor flags
%   dataStore.beacon        — [t, tagNum, range, bearing] AprilTag detections (may have multiple rows per timestep)
```

### 2.3 Data Store Initialization
```matlab
dataStore = struct;
dataStore.truthPose = [];
dataStore.odometry = [];
dataStore.rsdepth = [];
dataStore.bump = [];
dataStore.beacon = [];
dataStore.map = map;
dataStore.optWalls = optWalls;
dataStore.waypoints = waypoints;
dataStore.ECwaypoints = ECwaypoints;
dataStore.beaconLoc = beaconLoc;
dataStore.visitedWaypoints = [];
dataStore.visitedECWaypoints = [];
dataStore.robotPose = [];  % estimated pose from localization [t, x, y, theta]
```

### 2.4 Depth Sensor Details
- The Realsense returns a row of depth values.
- Each depth value corresponds to a ray at a specific angle relative to the robot's heading.
- The sensor has a known field of view and angular resolution (you can assume the angles are evenly spaced across the FOV).
- Depth values are in meters; a value of 0 or NaN means no return (out of range).
- The camera is offset from the robot center by `[offset_x, offset_y]`.

### 2.5 Beacon Sensor Details
- `dataStore.beacon` rows: `[t, tagNum, range, bearing]`
- `tagNum` matches entries in `beaconLoc(:,1)`
- `range` is distance in meters from robot to beacon
- `bearing` is angle in radians relative to robot heading (positive = left/CCW)

---

## 3. Algorithm Specifications

### 3.1 Phase 1: Initial Localization (Resolve Starting Pose)

**Goal**: Determine which of the k candidate waypoints the robot started at, and what orientation it's facing.

**Algorithm**: Particle Filter initialization.

**Implementation**:
1. Spawn N particles (N = 200–500). Distribute them equally across the k candidate waypoints. At each waypoint, distribute orientations uniformly in [0, 2π).
2. **Rotate in place** ~360° slowly, collecting depth and beacon data throughout.
3. At each sensor reading during rotation:
   a. For each particle, predict expected depth readings by ray-casting into the known wall map (do NOT include optional walls — they are not visible from starting positions).
   b. Compute particle weight as the likelihood of the actual depth reading given the predicted reading. Use a Gaussian sensor model: `w = prod(normpdf(actual_depth, predicted_depth, sigma_depth))`. Use log-likelihoods to avoid underflow.
   c. If beacon observations are available: for each particle, compute expected range and bearing to the detected beacon. Weight the particle by the likelihood of the observed range/bearing. Beacon observations should have high weight (low sigma) since they are very informative.
   d. Normalize weights, resample particles (systematic resampling).
4. After full rotation, the particles should have collapsed to a single cluster. Extract the mean (x, y, θ) as the initial pose estimate.
5. If particles haven't converged (variance is still high), do another rotation or short exploratory drive.

**Key functions to implement**:
- `raycast(x, y, theta, map, angles, maxRange)` — cast rays from pose into wall map, return expected depths
- `initializeParticles(waypoints, N)` — create initial particle set
- `updateParticleWeights(particles, actualDepth, map, sensorAngles, sigmaDepth)` — compute weights
- `resampleParticles(particles, weights)` — systematic resampling
- `extractPoseFromParticles(particles, weights)` — weighted mean pose

### 3.2 Phase 2: Continuous Localization (EKF)

**Goal**: Track robot pose continuously after initialization.

**Algorithm**: Extended Kalman Filter with state `[x, y, θ]`.

**Prediction step** (every control loop iteration):
1. Read odometry: compute Δx, Δy, Δθ from wheel encoder deltas.
2. Propagate state: `x_pred = x + Δx`, etc.
3. Propagate covariance: `P_pred = F * P * F' + Q`
   - F is the Jacobian of the motion model
   - Q is the process noise covariance (tune based on odometry noise characteristics)

**Correction step — Depth sensor**:
1. For each valid depth reading, ray-cast from the predicted pose to get the expected depth.
2. Innovation: `y = actual_depth - predicted_depth`
3. Compute measurement Jacobian H (partial derivatives of expected depth w.r.t. x, y, θ — use numerical differentiation if analytical is too complex).
4. Apply standard EKF update: `K = P * H' / (H * P * H' + R)`, `x = x + K * y`, `P = (I - K * H) * P`
5. Don't use every depth ray every iteration — subsample (e.g., every 5th ray) for speed.

**Correction step — Beacon observations**:
1. When a beacon is detected, look up its global position from `beaconLoc`.
2. Compute expected range and bearing from current pose estimate.
3. Innovation in range and bearing.
4. Measurement Jacobian for range-bearing model (standard derivation).
5. Apply EKF correction. Use low measurement noise (beacons are high-value observations).

**Correction step — Bump sensor**:
1. If a bump is detected, stop the robot immediately.
2. The bump indicates contact with a wall. Use this as a soft constraint — increase process noise temporarily and rely on next few depth/beacon corrections.
3. Back up slightly (e.g., 0.05 m), re-scan, and continue.

**Key functions to implement**:
- `ekfPredict(state, P, odometry, Q)` — prediction step
- `ekfCorrectDepth(state, P, depthData, map, sensorAngles, R_depth, offset)` — depth correction
- `ekfCorrectBeacon(state, P, beaconObs, beaconLoc, R_beacon)` — beacon correction
- `handleBump(Robot, state, dataStore)` — bump recovery behavior

### 3.3 Phase 3: Optional Wall Classification

**Goal**: Determine which optional walls exist and which don't.

**Algorithm**: Bayesian log-odds per wall.

**Implementation**:
1. Maintain a vector `logOdds` of length m (number of optional walls), initialized to 0.
2. On each iteration, for each optional wall:
   a. Check if the robot's current estimated pose has a clear line of sight to the wall's location.
   b. If yes, ray-cast toward the optional wall segment.
   c. Compare actual depth reading along that ray direction with:
      - Expected depth if wall IS present
      - Expected depth if wall is NOT present (i.e., depth to the next known wall behind it)
   d. If actual depth ≈ wall-present depth → increase logOdds[i] (e.g., +0.5)
   e. If actual depth ≈ wall-absent depth (sees through) → decrease logOdds[i] (e.g., −0.5)
3. Classification thresholds:
   - `logOdds[i] > 2.0` → classify as PRESENT, add to active map
   - `logOdds[i] < -2.0` → classify as ABSENT
   - Otherwise → UNDETERMINED (draw in red on final plot, no score penalty)
4. Once classified as present, include the wall in the map used by:
   - EKF depth correction (ray-cast against it)
   - Path planner (treat as obstacle)

**Key functions to implement**:
- `classifyOptionalWalls(state, depthData, map, optWalls, logOdds, sensorAngles)` — update log-odds
- `getActiveMap(map, optWalls, logOdds, threshold)` — return combined map of known + classified-present walls

### 3.4 Phase 4: Path Planning

**Goal**: Visit all waypoints (and EC waypoints if time allows) as quickly as possible.

**Algorithm**: A* on a discretized occupancy grid for point-to-point navigation, with a greedy nearest-neighbor heuristic for waypoint ordering.

**Waypoint ordering**:
1. Compute shortest-path distances between all pairs of waypoints (and EC waypoints) using A* on the grid.
2. Use greedy nearest-neighbor: from current position, go to the closest unvisited waypoint.
3. After all regular waypoints are visited, go for EC waypoints if time permits.
4. Recompute when optional walls are classified (the traversable space changes).

**Grid-based A***:
1. Discretize the map into a grid (resolution ~0.05 m).
2. Mark cells as occupied if they are within a robot-radius buffer of any wall (known + classified-present optional walls).
3. Run A* from current cell to goal cell. Heuristic: Euclidean distance.
4. Return a sequence of grid waypoints to follow.

**Trajectory following**:
1. Use a proportional controller (or pure pursuit):
   - Compute heading error to next path waypoint.
   - Compute distance to next path waypoint.
   - Set `angularVel = Kp_angle * heading_error`
   - Set `forwardVel = Kp_dist * distance` (capped at 0.2 m/s)
   - Reduce forward velocity when turning sharply.
2. Switch to next path waypoint when within ~0.1 m.

**Key functions to implement**:
- `buildOccupancyGrid(map, optWalls, logOdds, resolution, buffer)` — create grid
- `astar(grid, start, goal)` — A* search returning path
- `planWaypointOrder(currentPos, unvisitedWaypoints, unvisitedEC, grid)` — greedy ordering
- `trajectoryController(currentPose, pathWaypoints)` — compute velocity commands

### 3.5 Phase 5: Waypoint Detection & Indication

**Goal**: Beep when the robot is at a waypoint, without false positives.

**Implementation**:
1. On each iteration, compute distance from estimated pose to each unvisited waypoint and EC waypoint.
2. If distance < 0.15 m (conservative threshold, well within the 0.2 m tolerance):
   a. Call `BeepRoomba(Robot)`
   b. Add the waypoint to `dataStore.visitedWaypoints` or `dataStore.visitedECWaypoints`
   c. Remove from the unvisited list
3. Only beep once per waypoint. Never beep for the same waypoint twice.
4. The 0.15 m threshold is intentionally conservative. False beeps cost −5 points. Only beep when localization confidence is high (check EKF covariance — if diagonal elements of P are large, consider waiting).

---

## 4. Main Control Loop Structure

```matlab
function [dataStore] = finalCompetition(Robot, maxTime, offset_x, offset_y)
    % Load competition map
    load('compMap.mat');

    % Initialize dataStore (global for crash safety)
    global dataStore;
    dataStore = initializeDataStore(map, optWalls, waypoints, ECwaypoints, beaconLoc);

    % Sensor parameters (TUNE THESE)
    sensorAngles = linspace(-FOV/2, FOV/2, numRays);  % depth sensor ray angles
    maxRange = 3.0;          % max depth sensor range in meters
    sigmaDepth = 0.1;        % depth measurement noise std dev
    sigmaBeaconRange = 0.1;  % beacon range noise
    sigmaBeaconBearing = 0.05; % beacon bearing noise

    % EKF noise parameters (TUNE THESE)
    Q = diag([0.01, 0.01, 0.005]);   % process noise
    R_depth = 0.1^2;                  % depth measurement noise variance
    R_beacon = diag([0.1^2, 0.05^2]); % beacon measurement noise [range, bearing]

    % ============================================
    % PHASE 1: INITIAL LOCALIZATION
    % ============================================
    % Rotate in place, run particle filter to determine starting (x, y, θ)
    [initPose, dataStore] = initialLocalization(Robot, dataStore, waypoints, ...
        map, beaconLoc, sensorAngles, maxRange, sigmaDepth);

    % Initialize EKF state
    state = initPose;  % [x; y; theta]
    P = diag([0.05, 0.05, 0.1]);  % initial covariance (small, since PF converged)

    % ============================================
    % PHASE 2: SETUP PLANNING
    % ============================================
    logOdds = zeros(size(optWalls, 1), 1);  % optional wall log-odds
    wallThreshold = 2.0;
    unvisitedWP = waypoints;
    unvisitedEC = ECwaypoints;

    % Build initial occupancy grid and plan route
    activeMap = getActiveMap(map, optWalls, logOdds, wallThreshold);
    grid = buildOccupancyGrid(activeMap, resolution, buffer);
    targetList = planWaypointOrder(state(1:2), unvisitedWP, unvisitedEC, grid);
    currentTarget = targetList(1, :);
    path = astar(grid, state(1:2), currentTarget);
    pathIdx = 1;

    % ============================================
    % PHASE 3: MAIN LOOP
    % ============================================
    tic;
    noRobotCount = 0;
    while toc < maxTime && (~isempty(unvisitedWP) || ~isempty(unvisitedEC))
        % --- Read sensors ---
        [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);

        % --- Get latest sensor data ---
        odometry = dataStore.odometry(end, :);
        depthData = dataStore.rsdepth(end, 2:end);
        bumpData = dataStore.bump(end, 2:end);
        beaconData = [];  % extract beacon rows matching current timestamp

        % --- Handle bump ---
        if any(bumpData)
            handleBump(Robot, state, dataStore);
            continue;  % skip this iteration, re-read sensors
        end

        % --- EKF Predict ---
        [state, P] = ekfPredict(state, P, odometry, Q);

        % --- EKF Correct (depth) ---
        [state, P] = ekfCorrectDepth(state, P, depthData, activeMap, ...
            sensorAngles, R_depth, offset_x, offset_y);

        % --- EKF Correct (beacons) ---
        if ~isempty(beaconData)
            [state, P] = ekfCorrectBeacon(state, P, beaconData, beaconLoc, R_beacon);
        end

        % --- Log estimated pose ---
        dataStore.robotPose = [dataStore.robotPose; toc, state'];

        % --- Classify optional walls ---
        logOdds = classifyOptionalWalls(state, depthData, map, optWalls, ...
            logOdds, sensorAngles, maxRange);

        % --- Update active map if wall classification changed ---
        newActiveMap = getActiveMap(map, optWalls, logOdds, wallThreshold);
        if ~isequal(newActiveMap, activeMap)
            activeMap = newActiveMap;
            grid = buildOccupancyGrid(activeMap, resolution, buffer);
            % Replan path
            path = astar(grid, state(1:2), currentTarget);
            pathIdx = 1;
        end

        % --- Check waypoint arrival ---
        [unvisitedWP, unvisitedEC, dataStore] = checkWaypoints(Robot, state, P, ...
            unvisitedWP, unvisitedEC, dataStore, 0.15);

        % --- Advance target if current waypoint reached ---
        if isempty(unvisitedWP) && isempty(unvisitedEC)
            SetFwdVelAngVelCreate(Robot, 0, 0);
            break;
        end
        if waypointReached(state, currentTarget, 0.15)
            targetList = planWaypointOrder(state(1:2), unvisitedWP, unvisitedEC, grid);
            if ~isempty(targetList)
                currentTarget = targetList(1, :);
                path = astar(grid, state(1:2), currentTarget);
                pathIdx = 1;
            end
        end

        % --- Trajectory control ---
        [fwdVel, angVel, pathIdx] = trajectoryController(state, path, pathIdx);
        SetFwdVelAngVelCreate(Robot, fwdVel, angVel);

        pause(0.05);  % control loop rate
    end

    % Stop robot
    SetFwdVelAngVelCreate(Robot, 0, 0);

    % ============================================
    % PHASE 4: FINAL OUTPUT
    % ============================================
    plotFinalMap(dataStore, map, optWalls, logOdds, wallThreshold);
end
```

---

## 5. Files to Produce

Create each of these as a separate `.m` file. Every function must be fully implemented — no stubs, no TODOs, no placeholders.

| File | Purpose |
|---|---|
| `finalCompetition.m` | Main entry point (structure above) |
| `initializeDataStore.m` | Create and return the dataStore struct |
| `initialLocalization.m` | Phase 1: particle filter startup, rotate in place, return initial pose |
| `raycast.m` | Cast rays from a pose into a wall map, return expected depths |
| `initializeParticles.m` | Create particle set distributed across candidate waypoints |
| `updateParticleWeights.m` | Compute particle weights from depth/beacon observations |
| `resampleParticles.m` | Systematic resampling of weighted particles |
| `extractPoseFromParticles.m` | Weighted mean pose from particle set |
| `ekfPredict.m` | EKF prediction step using odometry |
| `ekfCorrectDepth.m` | EKF correction using depth sensor |
| `ekfCorrectBeacon.m` | EKF correction using beacon observations |
| `handleBump.m` | Bump recovery: stop, back up, re-orient |
| `classifyOptionalWalls.m` | Bayesian log-odds update for optional walls |
| `getActiveMap.m` | Combine known walls + classified-present optional walls |
| `buildOccupancyGrid.m` | Discretize map into occupancy grid with buffer |
| `astar.m` | A* pathfinding on occupancy grid |
| `planWaypointOrder.m` | Greedy nearest-neighbor waypoint ordering |
| `trajectoryController.m` | Proportional/pure-pursuit path follower |
| `checkWaypoints.m` | Check if robot is near a waypoint, beep if so |
| `plotFinalMap.m` | Generate required final visualization |

---

## 6. Important Implementation Notes

### 6.1 Ray Casting
- Iterate over each wall segment in the map.
- For each ray (defined by robot pose + ray angle), compute intersection with each wall segment using line-segment intersection.
- Return the minimum positive distance across all walls for each ray.
- If no intersection within maxRange, return maxRange (or NaN).
- This function is called VERY frequently (every EKF correction, every particle weight update), so optimize it. Vectorize where possible.

### 6.2 Angle Wrapping
- Always wrap angle differences to [−π, π] using `atan2(sin(diff), cos(diff))`.
- This is critical for the EKF bearing corrections and heading error computation.

### 6.3 Numerical Stability
- Use log-likelihoods in the particle filter to avoid floating-point underflow.
- Clip EKF innovations to avoid divergence from outlier measurements (e.g., cap depth innovation at ±1.0 m).

### 6.4 Occupancy Grid
- Resolution of ~0.05 m is a good balance between accuracy and A* performance.
- Buffer walls by the robot radius (~0.17 m for the iRobot Create) so the planner treats the robot as a point.
- The grid should cover the full map extents plus a small margin.

### 6.5 Timing
- The control loop should run at ~20 Hz (pause 0.05 s per iteration).
- Phase 1 (initial localization) should complete in ≤ 30 seconds.
- Budget remaining ~4.5 minutes for navigation.

### 6.6 Sensor FOV and Angles
- The Realsense depth camera has a horizontal FOV. Define the sensor angles array based on the number of depth columns returned. A typical setup might be ~60° FOV with ~50-100 rays.
- You may need to determine the exact FOV from the data. For now, assume FOV = 60° (i.e., ±30° from center) and that `sensorAngles = linspace(-pi/6, pi/6, numRays)` where `numRays = size(depthData, 2)`.

---

## 7. What NOT to Do

- Do NOT include simulator files (`CreateSimulator.m`, etc.) in the output.
- Do NOT use `dataStore.truthPose` anywhere in the competition code — it's only for debugging. The competition provides no ground truth.
- Do NOT use any external toolboxes beyond basic MATLAB (no Robotics Toolbox, no optimization toolbox).
- Do NOT implement full SLAM — it's overkill for this problem. The map is given; only optional wall existence is unknown.
- Do NOT make the robot drive fast during initial localization — it should rotate in place only.
- Do NOT beep unless distance to waypoint is < 0.15 m AND EKF covariance is reasonable.

---

## 8. Deliverable

Produce all 20 `.m` files listed in Section 5 with complete, runnable implementations. Each function should have:
- A clear function signature matching the descriptions above
- Input/output documentation in comments
- Reasonable default parameter values
- No TODO/placeholder/stub code

Start with `finalCompetition.m` and work through each helper function. Make sure all function calls in `finalCompetition.m` match the signatures of the helper functions you write.
