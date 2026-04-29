# AMR Final Competition — How To Run

This guide explains how to run the full competition in the simulator,
what each file does, and how the pieces fit together.

> **Entry point:** `finalCompetition(Robot, maxTime, offset_x, offset_y)`
>
> **Required map file in CWD:** `compMap.mat` (a map with `map`,
> `optWalls`, `waypoints`, `ECwaypoints`, and `beaconLoc`).

---

## 1. Running in the simulator

You can run this code either through the course's simulator GUI or
through the included headless harness.

### Option A — Simulator GUI (what you would use on competition day)

1. Launch MATLAB and `cd` to `final_competition/code/`.
2. Add the simulator toolbox to your path, e.g.

   ```matlab
   addpath(genpath('../../CreateToolbox/iRobotCreateSimulatorToolbox-master'));
   ```
3. Open the simulator GUI:

   ```matlab
   SimulatorGUI;
   ```
4. In the GUI, load the competition map (`practiceMap2026_4credit.txt`
   for practice, or the real competition map on the day). Drop the robot
   on any of the `waypoints` with whatever heading you like — the
   particle filter resolves both.
5. Copy the matching `.mat` version of the map to `compMap.mat` in the
   working directory (so `finalCompetition` can load it):

   ```matlab
   copyfile('../practiceMap2026_4credit.mat','compMap.mat');
   ```
6. Kick off the competition run from the GUI or the MATLAB console:

   ```matlab
   dataStore = finalCompetition(CreateRobot, 300, 0, 0.08);
   ```

   Where `CreateRobot` is whatever robot handle the simulator GUI exposes
   (the pre-course examples use `obj`).

7. When `finalCompetition` returns the final plot (`figures/final_run.png`)
   is written to disk and also shown on screen.

### Option B — Headless harness (what I use for automated testing)

I built `run_headless.m` so the entire pipeline can be tested without any
GUI. This is what I used to generate the evidence in `EXECUTION_LOG.md`.

From a terminal:

```bash
/Applications/MATLAB_R2025a.app/bin/matlab -batch "cd('final_competition/code'); \
    ds = run_headless('practiceMap2026_4credit', 300, 1, pi/4);"
```

Arguments:

| name       | meaning                                     | default |
|------------|---------------------------------------------|---------|
| mapName    | basename (no extension) of map in `../`     | practiceMap2026_4credit |
| simTime    | max wall-clock seconds inside the main loop | 300     |
| startIdx   | which `waypoints` row to spawn on           | 1       |
| startTheta | starting heading, radians                   | pi/4    |

After the run finishes the results are saved to:

- `figures/final_run.png`   — final map & trajectory plot
- `figures/dataStore_headless.mat` — full dataStore struct

A "HEADLESS SUMMARY" block is also printed to stdout with number of
waypoints visited, optional-wall classifications, etc.

---

## 2. How the code is organized

```
final_competition/code/
├── finalCompetition.m          <- main orchestrator (the entry point)
├── initializeDataStore.m       <- builds the global dataStore
├── run_headless.m              <- simulator + finalCompetition harness
│
│ # PHASE 1 -- initial localization
├── initialLocalization.m
├── initializeParticles.m
├── updateParticleWeights.m
├── resampleParticles.m
├── extractPoseFromParticles.m
│
│ # PHASE 2 -- continuous localization
├── ekfPredict.m
├── ekfCorrectDepth.m
├── ekfCorrectBeacon.m
├── handleBump.m
│
│ # Maps, sensors, sensor prediction
├── raycast.m
├── depthPredict.m
├── HjacDepth.m
├── GjacDiffDrive.m
├── intersectPoint.m
├── lineSegIntersect.m
├── classifyOptionalWalls.m
├── getActiveMap.m
│
│ # Planning / control
├── buildRRT.m
├── buildOccupancyGrid.m
├── astar.m
├── planWaypointOrder.m
├── trajectoryController.m
├── feedbackLin.m
├── limitCmds.m
├── integrateOdom.m
├── readStoreSensorData.m
├── updateSimHeadless.m
├── checkWaypoints.m
├── plotFinalMap.m
│
│ # Unit tests (each produces a PNG under figures/tests/)
└── tests/
    ├── test_raycast.m
    ├── test_pf_init.m
    ├── test_ekf.m
    ├── test_beacon_update.m
    ├── test_optwall_classify.m
    └── test_rrt_plan.m
```

Every unit test saves a PNG in `figures/tests/` so the behaviour of each
module is verifiable in isolation. See `EXECUTION_LOG.md` for the
summary of what each test checks.

---

## 3. How the whole system fits together

The diagram below shows the top-level data flow during a run. Edges are
labelled with the key data type flowing along that edge.

```
          (compMap.mat)
               │
               ▼
 ┌─────────────────────────────┐
 │      finalCompetition       │
 │  (loads map, initialises    │
 │   global dataStore)         │
 └─────────────┬───────────────┘
               │
               ▼
 ┌─────────────────────────────┐
 │ PHASE 1 — initialLocalization│
 │ Robot rotates in place and   │
 │ the particle filter collapses│
 │ to one waypoint + heading.   │
 └─────────────┬───────────────┘
               │ (initPose, Sigma)
               ▼
 ┌───────────────────────────────────────────────────────────┐
 │ PHASE 3 — main loop (while waypoints remain)              │
 │                                                           │
 │  1. readStoreSensorData(Robot, dataStore)                 │
 │     fills odometry, rsdepth, bump, beacon                 │
 │                                                           │
 │  2. if bumped -> handleBump + replan + (maybe) re-PF      │
 │                                                           │
 │  3. ekfPredict over every new odometry row                │
 │                                                           │
 │  4. ekfCorrectDepth(activeMap)                            │
 │     ekfCorrectBeacon(beaconLoc)                           │
 │                                                           │
 │  5. classifyOptionalWalls (every few iters)               │
 │     -> updates dataStore.logOdds                          │
 │     -> if classification changed, rebuild activeMap and   │
 │        planMap, then replan current leg                    │
 │                                                           │
 │  6. checkWaypoints                                        │
 │     -> beep + mark visited when in tolerance and the      │
 │        covariance is small                                │
 │                                                           │
 │  7. trajectoryController(mu, path)                        │
 │     -> SetFwdVelAngVelCreate(Robot, v, w)                 │
 │                                                           │
 │  8. log dataStore.robotPose (estimate history)            │
 └───────────────────────────────────────────────────────────┘
               │
               ▼
 ┌─────────────────────────────┐
 │ plotFinalMap(dataStore,...) │
 │  final_run.png + return ds  │
 └─────────────────────────────┘
```

### Key invariants that keep the system safe

1. `dataStore` is **global** inside `finalCompetition` so a Ctrl+C or a
   MATLAB crash still leaves the partial run inspectable in the base
   workspace.
2. `run_headless.m` saves `dataStore` to `figures/dataStore_headless.mat`
   at the very end of every run, even if the main loop threw an error.
3. **Two map views**: `activeMap` (only `PRESENT` opt walls) is used for
   EKF corrections so we don't fight against walls that aren't really
   there; `planMap` (excluding only `ABSENT` opt walls) is used for RRT
   so we never plan a path through a wall whose existence we haven't
   ruled out.
4. Waypoint beeps only fire when the 2D covariance trace is below a
   threshold — this avoids issuing a beep while we're in a diverged
   state (which would incur penalty points per spec).
5. `handleBump` is non-blocking — it streams velocity commands with
   short pauses and lets the main loop keep integrating odometry/depth.
6. EKF depth corrections drop rays with pathological numerical Jacobians
   (`|H_ij| > 8`) and Huber-clamp the remaining innovations, which keeps
   the filter stable near wall edges.

---

## 4. Outputs produced at the end of a run

| File                                     | Purpose                                    |
|------------------------------------------|--------------------------------------------|
| `figures/final_run.png`                  | Final map + trajectory + classifications   |
| `figures/dataStore_headless.mat`         | Full dataStore struct (all required fields)|
| `figures/tests/test_*.png`               | Unit-test evidence (one PNG per module)    |

`dataStore` contains (as required by the spec):

- `truthPose`, `odometry`, `rsdepth`, `bump`, `beacon` — raw sensor logs
- `robotPose` — EKF estimate history (time, x, y, theta)
- `visitedWaypoints`, `visitedECWaypoints`
- `logOdds` — final Bayesian log-odds per optional wall
- `PFparticles`, `PFweights` — first and last PF snapshots
- `plannedPaths` — cell array of every RRT path executed
- `events` — timestamped `bump`, `beep`, `relocalize` events
- `map`, `optWalls`, `waypoints`, `ECwaypoints`, `beaconLoc` — copy of
  the map metadata the robot was given

---

## 5. Tuning knobs worth knowing

All of these live near the top of `finalCompetition.m`:

```matlab
sensorOrigin = [offset_x, offset_y];     % Realsense position in body frame
sigmaDepth         = 0.08;                % EKF depth sigma
sigmaBeaconRange   = 0.08;
sigmaBeaconBearing = 0.04;
Rproc = diag([0.003, 0.003, 0.006]);      % base EKF process noise
wpTolerance        = 0.15;                % beep radius
covBeepThresh      = 0.12;                % beep only when tr(Sigma_xy) < this
robotRadius        = 0.17;                % RRT inflation radius
ctrlParams.maxV    = 0.20;                % saturate below sim max
```

Default PF parameters live at the top of `initialLocalization.m`:

```matlab
Nparticles        = 360;   % total particles
orientationsPerWP = 18;    % headings per candidate start waypoint
rotSpeed          = 0.45;  % rad/s
rotationBudget    = 1.7*2*pi;  % up to 1.7 full turns
```

Log-odds threshold for classifying a wall is `|logOdds| > 2.0`, set in
`getActiveMap.m`.
