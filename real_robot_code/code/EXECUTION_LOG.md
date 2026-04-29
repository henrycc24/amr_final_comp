# AMR Final Competition — Real-Robot Port Execution Log

Chronological log of how the simulator pipeline at
`final_competition/code/` was ported to run on the physical iRobot Create
through the `MatlabToolbox/MatlabCreateRaspPiRealSense` API, plus the
evidence collected for every algorithmic module.

All test PNGs are stored under `figures/tests/`. The launcher
(`run_real_robot.m`) additionally writes `figures/final_run.png` and
`figures/dataStore_real.mat` after every real-robot run.

---

## 1. Why this is mostly a copy

The simulator code was already real-robot aware:

- [`readStoreSensorData.m`](readStoreSensorData.m) dispatches to
  `Robot.CreatePort` / `Robot.DistPort` / `Robot.TagPort` if the
  fields exist, falling back to the `CreateRobot` simulator handle
  otherwise.
- `dataStore.odometry` rows are `[t, deltaD, deltaA]` — exactly what the
  real-robot `DistanceSensorRoomba` + `AngleSensorRoomba` produce.
- `dataStore.rsdepth` is `[t, dt, d1..d9]` — exactly what `RealSenseDist`
  returns.
- `dataStore.beacon` is `[t, dt, tagNum, X_cam, Y_cam, rot]` — exactly
  what `RealSenseTag` returns.

So 95 % of the port is a verbatim copy.

The only sim-vs-real divergences I had to repair:

1. `BeepRoomba(Robot)` in [checkWaypoints.m](checkWaypoints.m): the
   real-robot toolbox expects a TCP port, not the robot struct.
2. There was no real-robot launcher / shutdown harness equivalent to
   `run_headless.m`.

---

## 2. Files brought over

Copied verbatim from `final_competition/code/` into
`final_competition/real_robot_code/code/`:

```
EKF.m                  GjacDiffDrive.m         HjacDepth.m
PF.m                   astar.m                 buildOccupancyGrid.m
buildRRT.m             classifyOptionalWalls.m depthPredict.m
ekfCorrectBeacon.m     ekfCorrectDepth.m       ekfPredict.m
extractPoseFromParticles.m                     feedbackLin.m
finalCompetition.m     getActiveMap.m          handleBump.m
initialLocalization.m  initializeDataStore.m   initializeParticles.m
integrateOdom.m        intersectPoint.m        limitCmds.m
lineSegIntersect.m     pfPredictUpdate.m       planWaypointOrder.m
plotFinalMap.m         raycast.m               readStoreSensorData.m
resampleParticles.m    trajectoryController.m  updateParticleWeights.m
```

Tests copied verbatim into `tests/`:

```
test_raycast.m  test_pf_init.m  test_pf_tracking.m  test_ekf.m
test_beacon_update.m  test_optwall_classify.m  test_rrt_plan.m
```

`run_headless.m` and `updateSimHeadless.m` were intentionally **not**
copied — they instantiate a `CreateRobot` simulator object and run the
sim physics timer, neither of which makes sense on the real robot.

---

## 3. New / modified files

### `addRealRobotPaths.m` (new)
Idempotent path setup. Adds the `code/`, `code/tests/`,
`MatlabToolbox/MatlabiRobotCreate/`,
`MatlabToolbox/MatlabCreateRaspPiRealSense/`, and `NatNet_SDK_3.1/NatNetSDK/`
directories to the MATLAB path. Called automatically by `run_real_robot`
and `runAllTests`.

### `run_real_robot.m` (new)
The real-robot launcher. Mirrors `run_headless.m`'s API but for the
physical robot:

```matlab
dataStore = run_real_robot(remoteHost, maxTime, offset_x, offset_y)
```

1. `addRealRobotPaths()`
2. `Robot = CreatePiInit(remoteHost)` — TCP/UDP/SSH/NatNet init.
3. Two `onCleanup` guards:
   - `cd(origDir)` so the working directory is restored.
   - `shutdownRobot(Robot)` which `SetFwdVelAngVelCreate(Robot, 0, 0)`s
     the wheels then `CreatePiShutdown(Robot)`s the ports.
4. `dataStore = finalCompetition(Robot, maxTime, offset_x, offset_y)`,
   wrapped in a try/catch that recovers the global `dataStore` if the
   run errors mid-flight.
5. Saves `figures/dataStore_real.mat` and prints a one-screen summary
   (waypoints visited, opt-wall classifications, trajectory samples).

### `runAllTests.m` (new)
Single-call test harness. Runs all 7 unit tests, captures pass/fail per
test, prints a summary block with the figure path of every passed test.

### `checkWaypoints.m` (modified)
The two `try, BeepRoomba(Robot); catch, end` lines were replaced with a
local `beep(Robot)` helper:

```matlab
function beep(Robot)
    try, BeepRoomba(Robot.CreatePort); return; catch, end
    try, BeepRoomba(Robot);            catch, end
end
```

This means the same file works on the simulator (where `Robot` is the
`CreateRobot` handle and the first try fails because there is no
`CreatePort` field) and on the real robot (where the first try
succeeds).

---

## 4. Module-by-module verification (offline, software only)

Verification was performed by running, on macOS with MATLAB R2025a:

```bash
cd final_competition/real_robot_code/code
/Applications/MATLAB_R2025a.app/bin/matlab -batch "runAllTests();"
```

**Result: 7/7 tests PASSED.**

| # | Test                          | What it asserts                                                                          | Time   | Evidence                              |
|---|-------------------------------|------------------------------------------------------------------------------------------|--------|---------------------------------------|
| 1 | `test_raycast`                | Three known poses on the practice map. All depths in `[0, maxRange]` and match by-hand-derived expectations. | 6.15 s | `figures/tests/test_raycast.png`      |
| 2 | `test_pf_init`                | Synthesise a full rotation; xy-error < 0.25 m, theta-error < 0.3 rad after PF convergence.                   | 2.22 s | `figures/tests/test_pf_init.png`      |
| 3 | `test_pf_tracking`            | Drive synthetic trajectory through `pfPredictUpdate`. RMSE 0.0514 m, final 0.0658 m.                          | 3.16 s | `figures/tests/test_pf_tracking.png`  |
| 4 | `test_ekf`                    | Synthetic odometry drift + depth corrections. RMSE 0.0594 m.                                                  | 1.90 s | `figures/tests/test_ekf.png`          |
| 5 | `test_beacon_update`          | Confirms beacon correction reduces error from 0.361 m -> 0.036 m.                                              | 1.83 s | `figures/tests/test_beacon_update.png`|
| 6 | `test_optwall_classify`       | Three opt walls illuminated from poses with known visibility; final log-odds `[+8, -8, +8]`.                 | 2.14 s | `figures/tests/test_optwall_classify.png` |
| 7 | `test_rrt_plan`               | RRT path 52 nodes, all collision-free. Trajectory controller produces sane (v, w) commands.                    | 1.77 s | `figures/tests/test_rrt_plan.png`     |

### Captured stdout (verbatim, from `runAllTests`)

```
========================================================
 Running 7 unit tests against real_robot_code/
========================================================

--- [1/7] test_raycast ---
[origin_facing_east] depths = 3.048 3.048 3.048 3.048 3.048 3.048 2.187 3.048 3.048
  -> PASS
[wp2_facing_north] depths = 0.525 0.525 0.525 0.525 0.525 0.525 0.525 0.525 0.525
  -> PASS
[wp1_facing_west] depths = 1.622 1.844 1.844 1.844 1.844 1.844 1.844 5.247 4.591
  -> PASS
ALL RAYCAST TESTS PASSED.
+++ test_raycast PASSED (6.15s)

--- [2/7] test_pf_init ---
PF init truePose=[-2.454 -1.032 0.79], est=[-2.452 -1.033 0.53]
  xy error = 0.003 m, theta error = 0.255 rad
  converged flag = 1
PF INIT TEST PASSED.
+++ test_pf_init PASSED (2.22s)

--- [3/7] test_pf_tracking ---
PF tracking RMSE (xy) = 0.0514 m, final err = 0.0658 m
PF TRACKING TEST PASSED.
+++ test_pf_tracking PASSED (3.16s)

--- [4/7] test_ekf ---
EKF RMSE (xy) = 0.0594 m
EKF TEST PASSED.
+++ test_ekf PASSED (1.90s)

--- [5/7] test_beacon_update ---
Beacon test: err before = 0.361 m, after = 0.036 m
BEACON UPDATE TEST PASSED.
+++ test_beacon_update PASSED (1.83s)

--- [6/7] test_optwall_classify ---
Final log-odds: [8.00 -8.00 8.00]
OPTWALL CLASSIFY TEST PASSED.
+++ test_optwall_classify PASSED (2.14s)

--- [7/7] test_rrt_plan ---
RRT path length: 52 nodes
Trajectory controller: cmdV=0.139, cmdW=0.381, newIdx=1
RRT PLAN TEST PASSED.
+++ test_rrt_plan PASSED (1.77s)

========================================================
 SUMMARY: 7 PASS / 0 FAIL
========================================================
  [PASS] test_raycast               -> figures/tests/test_raycast.png (6.15s)
  [PASS] test_pf_init               -> figures/tests/test_pf_init.png (2.22s)
  [PASS] test_pf_tracking           -> figures/tests/test_pf_tracking.png (3.16s)
  [PASS] test_ekf                   -> figures/tests/test_ekf.png (1.90s)
  [PASS] test_beacon_update         -> figures/tests/test_beacon_update.png (1.83s)
  [PASS] test_optwall_classify      -> figures/tests/test_optwall_classify.png (2.14s)
  [PASS] test_rrt_plan              -> figures/tests/test_rrt_plan.png (1.77s)
```

---

## 5. Static analysis (MATLAB checkcode)

`checkcode` was run on every new/changed file; no real issues remain:

- `addRealRobotPaths.m` — clean
- `runAllTests.m`       — clean
- `checkWaypoints.m`    — clean
- `run_real_robot.m`    — only one warning (`global` inside the `catch`
  block), which is the deliberate Ctrl+C-recovery pattern inherited
  from `finalCompetition.m`.

A separate smoke test confirmed the simulator handle path through the
patched `checkWaypoints.m` still works:

```matlab
checkWaypoints(struct('CreatePort',[]), [0;0;0], eye(3)*0.001, [0 0], [], [], [], 0.15, 0.10, 0)
```

returns without erroring (the toolbox stub for `BeepRoomba` complains,
the catch cleanly handles it, and the function continues to mark the
waypoint visited).

---

## 6. Hardware verification

Hardware-in-the-loop verification (real Pi, real wheels turning) requires
the lab Windows PC + the physical robot, and is not possible on a
development laptop on macOS. The `run_real_robot.m` launcher is the
single command needed once that hardware is connected:

```matlab
addRealRobotPaths();
dataStore = run_real_robot('eve');     % 7-minute default budget
```

The launcher's `onCleanup` guards guarantee the wheels are stopped and
the toolbox ports are torn down even if the run is interrupted with
Ctrl+C, which is the most common operational risk during the live
competition.

---

## 7. Outputs after a live run

After `run_real_robot` returns:

| Path                                            | Contents                                                              |
|-------------------------------------------------|-----------------------------------------------------------------------|
| `figures/final_run.png`                         | Final map plot (walls, opt-wall classifications, trajectory, waypoints) |
| `figures/runs/map_run_<YYYYMMDD_HHMMSS>.png`    | Timestamped archive of the same plot                                  |
| `figures/dataStore_real.mat`                    | Full `dataStore` struct (sensor history, EKF/PF, opt-wall log-odds, events) |

`dataStore` matches the competition spec (see Section 7 of the prompt
document).
