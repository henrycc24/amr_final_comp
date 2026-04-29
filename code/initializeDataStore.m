function dataStore = initializeDataStore(map, optWalls, waypoints, ECwaypoints, beaconLoc)
% INITIALIZEDATASTORE  Build the dataStore struct with all required fields.
%
%   Required output fields (per FinalCompetition2026_4Credit.md Section 6):
%     - truthPose, odometry, rsdepth, bump, beacon
%     - robotPose  (estimated pose [t x y theta])
%     - visitedWaypoints, visitedECWaypoints
%
%   Additional fields are kept as metadata for plotting + introspection.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    dataStore = struct;

    dataStore.truthPose = [];
    dataStore.odometry  = [];
    dataStore.rsdepth   = [];
    dataStore.bump      = [];
    dataStore.beacon    = [];

    dataStore.map         = map;
    dataStore.optWalls    = optWalls;
    dataStore.waypoints   = waypoints;
    dataStore.ECwaypoints = ECwaypoints;
    dataStore.beaconLoc   = beaconLoc;

    dataStore.robotPose            = [];
    dataStore.visitedWaypoints     = [];  % rows: [t x y]
    dataStore.visitedECWaypoints   = [];  % rows: [t x y]
    dataStore.logOdds              = zeros(size(optWalls, 1), 1);
    dataStore.PFparticles          = {};
    dataStore.PFweights            = {};
    dataStore.plannedPaths         = {};
    dataStore.events               = {};  % {t, str} log
end
