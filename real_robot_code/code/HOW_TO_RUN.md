# AMR Final Competition — Real-Robot Quick Start

This is the real-robot port of `final_competition/code/`. It runs the same
`finalCompetition.m` pipeline (PF initial localization, EKF/PF continuous
localization, optional-wall classification, RRT planning, waypoint beeping)
but talks to a physical iRobot Create instead of the simulator.

> **Entry point:** `run_real_robot(remoteHost, maxTime, offset_x, offset_y)`
>
> **Required map file in `code/`:** `compMap.mat`
> (must contain `map`, `optWalls`, `waypoints`, `ECwaypoints`, `beaconLoc`).

---

## 1. Prerequisites

1. A lab Windows PC with:
   - MATLAB R2025a (or R2024b)
   - PuTTY installed at `C:\Program Files\PuTTY\plink.exe`
     (used by `MatlabToolbox/MatlabCreateRaspPiRealSense/InitSSH_Connection.m`).
2. Optitrack Motive server running on the lab Optitrack PC and streaming
   the rigid-body asset that matches your robot name (e.g. `eve`).
3. The Raspberry Pi on the iRobot Create reachable on the network and
   running the `./robot` listener (started automatically by SSH).
4. The two MatlabToolbox folders and the NatNet SDK live next to this
   `code/` directory; `addRealRobotPaths()` wires them up.

```
final_competition/real_robot_code/
  MatlabToolbox/
    MatlabiRobotCreate/             <- DistanceSensorRoomba etc.
    MatlabCreateRaspPiRealSense/    <- CreatePiInit, CreatePiShutdown, ...
  NatNet_SDK_3.1/
    NatNetSDK/                      <- natnet class
  code/                             <- THIS FOLDER
```

---

## 2. Running on the physical robot

### Option A — one-liner (recommended)

```matlab
cd('final_competition/real_robot_code/code');
addRealRobotPaths();
dataStore = run_real_robot('eve');     % default: 7 minutes, offset (0, 0.08)
```

Or with explicit parameters:

```matlab
dataStore = run_real_robot('eve', 420, 0, 0.08);
```

`run_real_robot` does:

1. `addRealRobotPaths()` — adds the toolbox and NatNet SDK to the path.
2. `Robot = CreatePiInit(remoteHost)` — opens TCP/UDP/SSH and the
   Optitrack NatNet client.
3. Installs an `onCleanup` guard that stops the wheels and tears down
   `Robot` even if the run is Ctrl+C'd or errors out.
4. `dataStore = finalCompetition(Robot, maxTime, offset_x, offset_y)`.
5. Saves `dataStore` to `figures/dataStore_real.mat` and prints a
   summary (waypoints visited, optional-wall classifications, etc.).

### Option B — manual (if you want fine-grained control)

```matlab
addRealRobotPaths();
Robot = CreatePiInit('eve');

% Optional sanity check on the physical robot:
TestCreate(Robot);

% Run the competition. compMap.mat must already be in pwd.
dataStore = finalCompetition(Robot, 420, 0, 0.08);

CreatePiShutdown(Robot);
```

`finalCompetition` produces `figures/final_run.png` (final map +
trajectory + classifications) automatically.

---

## 3. Offline software validation (no robot needed)

The whole algorithm stack can be re-validated on any machine with MATLAB:

```matlab
cd('final_competition/real_robot_code/code');
results = runAllTests();
```

`runAllTests` runs every module unit test (raycast, PF init, PF tracking,
EKF, beacon EKF correction, optional-wall classifier, RRT planner +
trajectory controller). Each test writes a PNG to `figures/tests/<test>.png`
and prints a PASS/FAIL line. A summary block lists the figure paths and
elapsed times.

Latest run on this machine produced **7/7 PASS** — see
[EXECUTION_LOG.md](EXECUTION_LOG.md) for the full transcript.

---

## 4. Sensor / data conventions

The real-robot port consumes exactly the same `dataStore` columns as the
simulator port — `readStoreSensorData.m` already dispatches transparently
between sim and real:

| Field                      | Layout                             | Source                                  |
|----------------------------|------------------------------------|-----------------------------------------|
| `dataStore.odometry`       | `[t, deltaD, deltaA]`              | `DistanceSensorRoomba` + `AngleSensorRoomba` |
| `dataStore.rsdepth`        | `[t, dt, d1, d2, ..., d9]`         | `RealSenseDist` (9-point depth scan)    |
| `dataStore.bump`           | `[t, BR, BL, DR, DL, DC, BF]`      | `BumpsWheelDropsSensorsRoomba`          |
| `dataStore.beacon`         | `[t, dt, tagNum, X_cam, Y_cam, rot]`| `RealSenseTag`                         |
| `dataStore.truthPose`      | `[t, x, y, theta]` (debug only)    | `OverheadLocalizationCreate` (Optitrack)|

The depth camera offset in the body frame defaults to `(0, 0.08)` m. If
your particular robot has a different offset, pass it to `run_real_robot`.

---

## 5. Files in this folder

| File                          | Purpose |
|-------------------------------|---------|
| `finalCompetition.m`          | Main orchestrator (entry point on competition day) |
| `run_real_robot.m`            | Real-robot launcher (CreatePiInit -> ... -> CreatePiShutdown) |
| `addRealRobotPaths.m`         | Wires MatlabToolbox + NatNet SDK onto the MATLAB path |
| `runAllTests.m`               | Offline test driver, runs all 7 unit tests |
| `initializeDataStore.m`       | Builds the global `dataStore` struct |
| `initialLocalization.m`       | Phase 1 — particle filter over (waypoint x heading) |
| `initializeParticles.m`       | Spawn N particles across candidate waypoints |
| `updateParticleWeights.m`     | Depth + beacon log-likelihood update |
| `resampleParticles.m`         | Systematic resampling |
| `extractPoseFromParticles.m`  | Weighted mean / dominant-cluster pose |
| `pfPredictUpdate.m`           | Continuous PF predict + update + resample |
| `ekfPredict.m`                | EKF prediction step using odometry |
| `ekfCorrectDepth.m`           | EKF correction from depth camera |
| `ekfCorrectBeacon.m`          | EKF correction from a known beacon |
| `EKF.m`, `PF.m`               | Lab-3 reference implementations (referenced by tests) |
| `GjacDiffDrive.m`, `HjacDepth.m` | Motion / depth Jacobians |
| `handleBump.m`                | Non-blocking bump recovery |
| `raycast.m`, `depthPredict.m` | Predict expected depths from a pose into a wall map |
| `intersectPoint.m`, `lineSegIntersect.m` | Geometry primitives |
| `classifyOptionalWalls.m`     | Bayesian log-odds per optional wall |
| `getActiveMap.m`              | EKF map vs planning map (PRESENT vs not-ABSENT) |
| `buildOccupancyGrid.m`, `astar.m` | Grid + A* fallback planner |
| `buildRRT.m`                  | RRT path planner with robot-radius inflation |
| `planWaypointOrder.m`         | Greedy nearest-neighbour waypoint tour |
| `trajectoryController.m`      | Feedback-linearization path follower |
| `feedbackLin.m`, `limitCmds.m`| Unicycle->differential + saturation helpers |
| `integrateOdom.m`             | Odometry integration (straight + arcs) |
| `readStoreSensorData.m`       | Single-call sensor read (sim/real transparent) |
| `checkWaypoints.m`            | Beep + mark visited when in tolerance (sim/real transparent) |
| `plotFinalMap.m`              | Final map + trajectory + classification plot |
| `compMap.mat`                 | Default map used by `finalCompetition` |

The unit tests live in `tests/`:

```
tests/test_raycast.m            -> figures/tests/test_raycast.png
tests/test_pf_init.m            -> figures/tests/test_pf_init.png
tests/test_pf_tracking.m        -> figures/tests/test_pf_tracking.png
tests/test_ekf.m                -> figures/tests/test_ekf.png
tests/test_beacon_update.m      -> figures/tests/test_beacon_update.png
tests/test_optwall_classify.m   -> figures/tests/test_optwall_classify.png
tests/test_rrt_plan.m           -> figures/tests/test_rrt_plan.png
```

---

## 6. Differences from the simulator port (`final_competition/code/`)

The real-robot pipeline is **bit-for-bit identical** at the algorithm
level. Only the harness differs:

| Behavior                              | Simulator port        | Real-robot port              |
|---------------------------------------|-----------------------|------------------------------|
| Robot init                            | `CreateRobot()` + `setMap` | `CreatePiInit('eve')`   |
| Robot shutdown                        | `stop(timer)`         | `CreatePiShutdown(Robot)`    |
| Default `maxTime`                     | 300 s (5 min sim)     | 420 s (7 min real budget)    |
| `BeepRoomba(Robot)` in `checkWaypoints.m` | takes sim handle  | dispatches to `Robot.CreatePort` first, falls back to handle for sim parity |
| Headless harness                      | `run_headless.m`      | `run_real_robot.m`           |

The patched `checkWaypoints.m` works against both flavours, so the same
file is checked into both folders.

---

## 7. Outputs

After a real-robot run:

| File                                          | Purpose                                          |
|-----------------------------------------------|--------------------------------------------------|
| `figures/final_run.png`                       | Final map + trajectory + opt-wall classifications |
| `figures/runs/map_run_<TIMESTAMP>.png`        | Timestamped archive of the same plot             |
| `figures/dataStore_real.mat`                  | Full `dataStore` struct (all required fields)    |
| `figures/tests/test_*.png`                    | Per-module evidence (only when `runAllTests` was run) |

`dataStore` contents (per spec):

- `truthPose`, `odometry`, `rsdepth`, `bump`, `beacon` — raw sensor logs
- `robotPose` — pose-estimate history `[t x y theta]`
- `visitedWaypoints`, `visitedECWaypoints`
- `logOdds` — final Bayesian log-odds per optional wall
- `PFparticles`, `PFweights` — first and last PF snapshots
- `plannedPaths` — every RRT path executed
- `events` — timestamped `bump` / `beep` / `relocalize` events
- `map`, `optWalls`, `waypoints`, `ECwaypoints`, `beaconLoc`

---

## 8. Tuning knobs

All performance-relevant tuning lives in `finalCompetition.m` (top of the
function):

```matlab
sensorOrigin = [offset_x, offset_y];     % Realsense in body frame
sigmaDepth         = 0.08;                % depth measurement std
sigmaBeaconRange   = 0.08;
sigmaBeaconBearing = 0.04;
wpTolerance        = 0.15;                % beep radius (m)
covBeepThresh      = 0.12;                % only beep when tr(Sigma_xy) < this
ctrlParams.maxV    = 0.20;                % capped well below the 0.5 m/s limit
```

PF defaults are at the top of `initialLocalization.m` (~360 particles,
~0.55 rad/s rotation, up to 1.25 turns).

Log-odds threshold for classifying an optional wall is `|logOdds| > 2.0`,
set inside `getActiveMap.m`.

---

## 9. Platform note

The lab `InitSSH_Connection.m` uses Windows-only `plink.exe` from PuTTY.
On macOS / Linux the SSH step has to be replaced (or done out-of-band).
Algorithmic verification (`runAllTests`) works cross-platform — that is
how the evidence in `EXECUTION_LOG.md` was generated on macOS.
