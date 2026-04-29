function addRealRobotPaths()
% ADDREALROBOTPATHS  Wire the MatlabCreate / NatNet toolboxes onto the path.
%
%   Adds:
%     - this code/ directory (so finalCompetition.m, helpers, are visible)
%     - this code/tests/ directory (for the unit tests)
%     - the MatlabToolbox/MatlabiRobotCreate (DistanceSensorRoomba,
%       AngleSensorRoomba, BumpsWheelDropsSensorsRoomba, BeepRoomba,
%       SetFwdVelAngVelRoomba, travelDist, turnAngle, ...)
%     - the MatlabToolbox/MatlabCreateRaspPiRealSense (CreatePiInit,
%       CreatePiShutdown, RealSenseDist, RealSenseTag, BeepCreate,
%       SetFwdVelAngVelCreate, OverheadLocalizationCreate, ...)
%     - the NatNet_SDK_3.1/NatNetSDK (Init_OverheadLocClient depends on the
%       natnet class living on the path).
%
%   Idempotent: calling it multiple times is a no-op.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    here = fileparts(mfilename('fullpath'));
    realRoot = fileparts(here);

    paths = { ...
        here, ...
        fullfile(here, 'tests'), ...
        fullfile(realRoot, 'MatlabToolbox', 'MatlabiRobotCreate'), ...
        fullfile(realRoot, 'MatlabToolbox', 'MatlabCreateRaspPiRealSense'), ...
        fullfile(realRoot, 'NatNet_SDK_3.1', 'NatNetSDK')};

    current = strsplit(path, pathsep);
    for i = 1:numel(paths)
        p = paths{i};
        if exist(p, 'dir') && ~any(strcmp(current, p))
            addpath(p);
        end
    end
end
