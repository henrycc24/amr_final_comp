function dataStore = run_real_robot(remoteHost, maxTime, offset_x, offset_y)
% RUN_REAL_ROBOT  Launch finalCompetition on the physical iRobot Create.
%
%   dataStore = run_real_robot()                                % defaults
%   dataStore = run_real_robot('eve', 420, 0, 0.08)             % full form
%
%   Behavior:
%     1. Add the MatlabCreate / NatNet toolboxes to the path.
%     2. Initialize the physical Create via CreatePiInit(remoteHost). This
%        opens TCP (Create), UDP (RealSense distance & tag) and the NatNet
%        Optitrack client.
%     3. Call finalCompetition(Robot, maxTime, offset_x, offset_y). The
%        global dataStore inside finalCompetition is preserved if the user
%        Ctrl+C's; we still try to recover it.
%     4. onCleanup guarantees we (a) stop the wheels and (b) tear down the
%        ports/SSH session even if the run errored or was interrupted.
%     5. Save the resulting dataStore to figures/dataStore_real.mat.
%
%   INPUTS
%       remoteHost  hostname (or IP) of the Pi: e.g. 'eve' or '192.168.1.41'
%                   default: 'eve'
%       maxTime     wall-clock seconds before we stop the loop
%                   default: 420 (the real-robot 7-minute budget)
%       offset_x    sensor offset in robot body x (m). default: 0
%       offset_y    sensor offset in robot body y (m). default: 0.08
%
%   OUTPUTS
%       dataStore   struct with all logged sensor / pose / planning data
%
%   See also FINALCOMPETITION, CREATEPIINIT, CREATEPISHUTDOWN.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 1 || isempty(remoteHost), remoteHost = 'eve';   end
    if nargin < 2 || isempty(maxTime),    maxTime    = 420;     end
    if nargin < 3 || isempty(offset_x),   offset_x   = 0;       end
    if nargin < 4 || isempty(offset_y),   offset_y   = 0.08;    end

    addRealRobotPaths();

    codeDir = fileparts(mfilename('fullpath'));
    figDir  = fullfile(codeDir, 'figures');
    if ~exist(figDir, 'dir'), mkdir(figDir); end

    % cd into codeDir so finalCompetition finds compMap.mat
    origDir = pwd;
    cd(codeDir);
    cdGuard = onCleanup(@() cd(origDir));

    fprintf('Initializing iRobot Create on host "%s"...\n', remoteHost);
    Robot = CreatePiInit(remoteHost);
    if isempty(Robot) || ~isstruct(Robot)
        error('CreatePiInit returned empty -- check the Pi connection.');
    end
    shutdownGuard = onCleanup(@() shutdownRobot(Robot));

    fprintf('Robot initialized. Calling finalCompetition for up to %d s...\n', ...
        maxTime);
    tStart = tic;
    dataStore = [];
    try
        dataStore = finalCompetition(Robot, maxTime, offset_x, offset_y);
    catch me
        warning('runRealRobot:finalCompetitionThrew', '%s', me.message);
        try
            dataStore = evalin('base', 'dataStore');
        catch
            try
                global dataStore; %#ok<GVMIS,TLEV>
            catch
            end
        end
    end
    wallTime = toc(tStart);
    fprintf('finalCompetition wall-clock duration: %.2f s (%.2f min)\n', ...
        wallTime, wallTime / 60);

    if ~isempty(dataStore)
        try
            save(fullfile(figDir, 'dataStore_real.mat'), 'dataStore');
            fprintf('Saved dataStore to figures/dataStore_real.mat\n');
        catch saveErr
            warning('runRealRobot:saveFailed', '%s', saveErr.message);
        end

        try
            nWP  = size(dataStore.visitedWaypoints, 1);
            nEC  = size(dataStore.visitedECWaypoints, 1);
            lo   = dataStore.logOdds;
            nPresent = sum(lo > 2);
            nAbsent  = sum(lo < -2);
            fprintf('\n=== REAL-ROBOT SUMMARY ===\n');
            fprintf('  waypoints visited    : %d / %d\n', nWP, ...
                size(dataStore.waypoints, 1));
            fprintf('  EC waypoints visited : %d / %d\n', nEC, ...
                size(dataStore.ECwaypoints, 1));
            fprintf('  optional walls       : present=%d, absent=%d, undet=%d\n', ...
                nPresent, nAbsent, numel(lo) - nPresent - nAbsent);
            fprintf('  trajectory samples   : %d\n', size(dataStore.robotPose, 1));
        catch
        end
    end
end


function shutdownRobot(Robot)
% SHUTDOWNROBOT  Stop the wheels then tear down the toolbox ports/SSH.
    try
        SetFwdVelAngVelCreate(Robot, 0, 0);
    catch
    end
    pause(0.1);
    try
        CreatePiShutdown(Robot);
    catch shutErr
        warning('runRealRobot:shutdownFailed', '%s', shutErr.message);
    end
end
