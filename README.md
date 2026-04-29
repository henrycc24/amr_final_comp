# amr_final_comp

MAE 5180 / AMR final competition implementation: particle-filter localization, optional-wall classification, RRT planning, and feedback-linearization control. Two parallel ports of the same algorithm stack:

- `code/` -- **simulator port**. Main entry: `code/finalCompetition.m`. Headless harness: `code/run_headless.m`.
- `real_robot_code/` -- **real-robot port** (iRobot Create + Optitrack + RealSense). Main entry: `real_robot_code/code/run_real_robot.m`. See [`real_robot_code/code/HOW_TO_RUN.md`](real_robot_code/code/HOW_TO_RUN.md) for the full lab-PC workflow.

The two ports share an identical algorithm stack -- only the harness differs (sim physics vs. `CreatePiInit` + Optitrack).

## Quick start (offline software validation, no robot)

```matlab
cd('real_robot_code/code');
addRealRobotPaths();
runAllTests();          % expect 8/8 PASS
```

## External dependencies (not in this repo)

`real_robot_code/MatlabToolbox/` and `real_robot_code/NatNet_SDK_3.1/` are course-provided third-party SDKs. They must be placed next to `real_robot_code/code/` for the real-robot pipeline to load. They are gitignored to keep this repo small and license-clean.

## Branches

- `main` -- working set including a particle-filter init experiment that adds EC waypoints to the start-pose candidate set, plus a regression test (`tests/test_init_replay.m`) that replays the saved `datastore_second_run.mat` log.
- `revert/waypoints-only-init` -- spec-compliant version where `initialLocalization` only considers the regular waypoints as start candidates (per the rule that the robot starts at one of the listed regular waypoints).
