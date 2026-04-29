function dataStore = run_headless(mapName, simTime, startIdx, startTheta)
% RUN_HEADLESS  Launch finalCompetition inside the simulator without a GUI.
%
%   dataStore = run_headless()
%   dataStore = run_headless('practiceMap2026_4credit', 300, 2, pi/3)
%
%   Uses the same headless pattern as HW5's hw5_runSim:
%     1. Instantiate a CreateRobot
%     2. Parse the text map and install walls + beacons
%     3. Copy the .mat map to compMap.mat in the working directory
%     4. Start the physics timer (updateSimHeadless)
%     5. Call finalCompetition(obj, simTime, 0, 0.08)
%     6. Stop the timer, save dataStore to figures/
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 1 || isempty(mapName),   mapName = 'practiceMap2026_4credit'; end
    if nargin < 2 || isempty(simTime),   simTime = 300;                        end
    if nargin < 3 || isempty(startIdx),  startIdx = 1;                         end
    if nargin < 4 || isempty(startTheta),startTheta = pi/4;                    end

    codeDir = fileparts(mfilename('fullpath'));
    addpath(codeDir);

    % Simulator toolbox path
    simRoot = fullfile(fileparts(fileparts(codeDir)), ...
        'CreateToolbox', 'iRobotCreateSimulatorToolbox-master');
    addpath(simRoot);
    exFiles = fullfile(simRoot, 'Example Files');
    if exist(exFiles, 'dir'), addpath(exFiles); end

    compDir = fileparts(codeDir);  % ... final_competition/
    txtMap = fullfile(compDir, [mapName '.txt']);
    matMap = fullfile(compDir, [mapName '.mat']);

    % Copy map to working directory as compMap.mat (what finalCompetition loads)
    copyfile(matMap, fullfile(codeDir, 'compMap.mat'));

    % Parse walls + beacons from the text map
    [walls, beacsCell] = parseMapFile(txtMap);

    % CreateRobot setup. setMap(obj, walls, lines, beacs, vwalls).
    obj = CreateRobot();
    setMap(obj, walls, [], beacsCell, []);

    % Choose a starting waypoint (not an EC waypoint)
    S = load(matMap);
    wp = S.waypoints(startIdx, :);
    fprintf('Placing robot at waypoint %d = (%.3f, %.3f), theta=%.3f rad\n', ...
        startIdx, wp(1), wp(2), startTheta);
    setMapStart(obj, [wp(1), wp(2), startTheta]);

    % Load a noise config if available
    cfg = fullfile(fileparts(codeDir), '..', 'lab3_AMR', 'hw5_config.txt'); %#ok<NASGU>
    cfgCandidates = { ...
        fullfile(fileparts(codeDir), 'lab3_AMR_config.txt'), ...
        fullfile(fileparts(fileparts(codeDir)), 'HW5files', 'hw4_config.txt'), ...
        fullfile(fileparts(fileparts(codeDir)), 'lab3_AMR', 'hw4_config.txt')};
    for i = 1:numel(cfgCandidates)
        if exist(cfgCandidates{i}, 'file')
            setNoise(obj, parseConfigFile(cfgCandidates{i}));
            fprintf('Noise config: %s\n', cfgCandidates{i});
            break;
        end
    end

    % Start headless timer
    timerSim = timer;
    timerSim.BusyMode = 'drop';
    timerSim.ExecutionMode = 'fixedSpacing';
    timerSim.Name = 'FinalCompSimHeadless';
    timerSim.Period = 0.1;
    timerSim.TasksToExecute = inf;
    timerSim.TimerFcn = {@updateSimHeadless, obj};
    start(timerSim);

    setAutoEnable(obj, true);
    startTimeElap(obj);
    updateOutput(obj);
    genOdomAng(obj);
    genOdomDist(obj);

    % Ensure the working directory is the code dir so compMap.mat is found
    origDir = pwd;
    cd(codeDir);
    cleanup = onCleanup(@() cd(origDir));

    % Ensure figures dir
    if ~exist(fullfile(codeDir,'figures'),'dir')
        mkdir(fullfile(codeDir,'figures'));
    end

    fprintf('Running finalCompetition for %d s...\n', simTime);
    dataStore = [];
    tWallAll = tic;
    try
        dataStore = finalCompetition(obj, simTime, 0, 0.08);
    catch me
        fprintf('finalCompetition error: %s\n', me.message);
        try
            dataStore = evalin('base', 'dataStore');
        catch
            % also accessible as global
            global dataStore; %#ok<GVMIS,TLEV>
        end
    end

    % Stop timer
    try, stop(timerSim); catch, end
    try, delete(timerSim); catch, end

    wallAll = toc(tWallAll);
    if ~isempty(dataStore) && isstruct(dataStore)
        dataStore.runWallClockSec = wallAll;
    end

    % Persist results
    save(fullfile(codeDir,'figures','dataStore_headless.mat'),'dataStore');

    fprintf('\nWall-clock duration (run_headless, full harness): %.2f s (%.2f min)\n', ...
        wallAll, wallAll / 60);

    % Summary
    if ~isempty(dataStore)
        nWP  = size(dataStore.visitedWaypoints, 1);
        nEC  = size(dataStore.visitedECWaypoints, 1);
        lo   = dataStore.logOdds;
        nPresent = sum(lo > 2);
        nAbsent  = sum(lo < -2);
        fprintf('\n=== HEADLESS SUMMARY ===\n');
        fprintf('  waypoints visited    : %d / %d\n', nWP, size(dataStore.waypoints,1));
        fprintf('  EC waypoints visited : %d / %d\n', nEC, size(dataStore.ECwaypoints,1));
        fprintf('  optional walls:      : present=%d, absent=%d, undetermined=%d\n', ...
                nPresent, nAbsent, numel(lo) - nPresent - nAbsent);
        fprintf('  trajectory samples   : %d\n', size(dataStore.robotPose,1));
    end
end


function [walls, beacs] = parseMapFile(filename)
% Parse a simulator-format map file. Returns walls (Nx4 matrix) and beacs
% (Nx6 cell array in the format {x, y, r, g, b, idString} expected by
% CreateRobot/setMap).
    walls = [];
    beacs = {};
    fid = fopen(filename);
    while ~feof(fid)
        fline = fgetl(fid);
        if ~ischar(fline), break; end
        lineWords = {};
        line = lower(strtrim(fline));
        while ~isempty(line) && line(1) ~= '%'
            [word, line] = strtok(line);
            line = strtrim(line);
            lineWords = [lineWords, word]; %#ok<AGROW>
        end
        if isempty(lineWords), continue; end
        if numel(lineWords) == 5 && strcmp(lineWords{1}, 'wall')
            walls = [walls; str2double(lineWords{2}), str2double(lineWords{3}), ...
                     str2double(lineWords{4}), str2double(lineWords{5})]; %#ok<AGROW>
        elseif numel(lineWords) == 7 && strcmp(lineWords{1}, 'beacon') && ...
               ~isnan(str2double(lineWords{2})) && ~isnan(str2double(lineWords{3}))
            rStr = lineWords{4};
            bStr = lineWords{6};
            if rStr(1) == '[' && bStr(end) == ']'
                beacs = [beacs; { ...
                    str2double(lineWords{2}), ...
                    str2double(lineWords{3}), ...
                    str2double(rStr(2:end)), ...
                    str2double(lineWords{5}), ...
                    str2double(bStr(1:end-1)), ...
                    lineWords{7} }]; %#ok<AGROW>
            end
        end
    end
    fclose(fid);
end


function noise = parseConfigFile(filename)
    noise = struct();
    fid = fopen(filename);
    while ~feof(fid)
        raw = fgetl(fid);
        line = lower(strtrim(raw));
        hashIdx = find(line == '%', 1);
        if ~isempty(hashIdx), line = strtrim(line(1:hashIdx-1)); end
        if isempty(line), continue; end
        words = strsplit(line);
        sensors = {'wall','cliff','odometry','sonar','lidar','camera','imu','rsdepth'};
        if numel(words) == 3 && any(strcmp(words{1}, sensors))
            noise.(words{1}) = [str2double(words{2}), str2double(words{3})];
        end
    end
    fclose(fid);
end
