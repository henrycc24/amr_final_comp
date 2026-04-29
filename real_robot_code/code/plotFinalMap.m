function fig = plotFinalMap(dataStore, map, optWalls, logOdds, threshold, savePath)
% PLOTFINALMAP  Render the competition deliverable figure.
%
%   fig = plotFinalMap(dataStore, map, optWalls, logOdds, threshold, savePath)
%
%   - Known walls: black (solid, thick).
%   - Optional walls classified present (logOdds > +threshold): green solid
%     ("found" as a real wall).
%   - Optional walls classified absent (logOdds < -threshold): light gray
%     dotted ("found" as open / no wall).
%   - Optional walls still unknown (|logOdds| <= threshold): red dashed.
%   - Robot trajectory (estimated pose from dataStore.robotPose) is blue.
%   - Truth trajectory, if available, is drawn in light gray.
%   - Waypoints / EC waypoints: green checkmark for visited, red X unvisited.
%
%   savePath may be a char (one file) or a cell array of char paths; each
%   gets an exportgraphics copy. Figures are not closed by this function.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 5 || isempty(threshold), threshold = 2.0; end

    nOpt = size(optWalls, 1);
    if nargin < 4 || isempty(logOdds)
        logOdds = zeros(nOpt, 1);
    end
    logOdds = logOdds(:);
    nPresent = sum(logOdds > threshold);
    nAbsent  = sum(logOdds < -threshold);
    nUnknown = nOpt - nPresent - nAbsent;

    fig = figure('Color','w', 'Position',[100 100 1100 820]);
    ax = axes('Parent', fig);
    hold(ax,'on'); axis(ax,'equal'); grid(ax,'on');
    set(ax, 'Color','w', 'XColor','k', 'YColor','k', 'GridColor',[0.7 0.7 0.7]);

    % Known walls (black)
    for w = 1:size(map,1)
        plot(ax, map(w,[1 3]), map(w,[2 4]), 'k-', 'LineWidth', 2);
    end

    % Optional walls: present / absent (resolved) / still unknown
    for w = 1:nOpt
        lo = logOdds(w);
        segX = optWalls(w,[1 3]);
        segY = optWalls(w,[2 4]);
        if lo > threshold
            plot(ax, segX, segY, '-', 'Color', [0 0.55 0], 'LineWidth', 2.8);
        elseif lo < -threshold
            plot(ax, segX, segY, ':', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.8);
        else
            plot(ax, segX, segY, '--', 'Color', [0.85 0.15 0.15], 'LineWidth', 2.2);
        end
    end

    % Truth trajectory (if simulator provided it)
    if isfield(dataStore,'truthPose') && ~isempty(dataStore.truthPose)
        plot(ax, dataStore.truthPose(:,2), dataStore.truthPose(:,3), ...
             '-', 'Color',[0.65 0.65 0.65], 'LineWidth', 1);
    end

    % Estimated trajectory
    if isfield(dataStore,'robotPose') && ~isempty(dataStore.robotPose)
        plot(ax, dataStore.robotPose(:,2), dataStore.robotPose(:,3), ...
             'b-', 'LineWidth', 2);
        plot(ax, dataStore.robotPose(1,2), dataStore.robotPose(1,3), ...
             'ko', 'MarkerFaceColor','g', 'MarkerSize', 10);
        plot(ax, dataStore.robotPose(end,2), dataStore.robotPose(end,3), ...
             'ks', 'MarkerFaceColor','b', 'MarkerSize', 10);
    end

    % Waypoints
    wp = dataStore.waypoints;
    ec = dataStore.ECwaypoints;
    visitedWP = [];
    visitedEC = [];
    if isfield(dataStore,'visitedWaypoints') && ~isempty(dataStore.visitedWaypoints)
        visitedWP = dataStore.visitedWaypoints(:, 2:3);
    end
    if isfield(dataStore,'visitedECWaypoints') && ~isempty(dataStore.visitedECWaypoints)
        visitedEC = dataStore.visitedECWaypoints(:, 2:3);
    end

    plotWaypoints(ax, wp, visitedWP, [0.1 0.7 0.1], 'o');
    plotWaypoints(ax, ec, visitedEC, [0.85 0.5 0.0], 'd');

    title(ax, sprintf(['Final Competition Map / Trajectory  |  ' ...
        'Optional walls: %d found present, %d found absent, %d still unknown ' ...
        '(of %d)'], nPresent, nAbsent, nUnknown, nOpt), 'Color','k');
    xlabel(ax, 'x (m)', 'Color','k');
    ylabel(ax, 'y (m)', 'Color','k');

    hKnown = plot(ax, nan, nan, 'k-', 'LineWidth', 2);
    hOptPres = plot(ax, nan, nan, '-', 'Color', [0 0.55 0], 'LineWidth', 2.8);
    hOptAbs = plot(ax, nan, nan, ':', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.8);
    hOptUnk = plot(ax, nan, nan, '--', 'Color', [0.85 0.15 0.15], 'LineWidth', 2.2);
    hTruth = plot(ax, nan, nan, '-', 'Color', [0.65 0.65 0.65], 'LineWidth', 1);
    hEst = plot(ax, nan, nan, 'b-', 'LineWidth', 2);
    hVis = plot(ax, nan, nan, 'go', 'MarkerFaceColor','g');
    hUnv = plot(ax, nan, nan, 'rx', 'LineWidth', 2);

    legItems = [hKnown, hOptPres, hOptAbs, hOptUnk, hTruth, hEst, hVis, hUnv];
    legStr = {'Known walls', ...
              'Opt. found present', ...
              'Opt. found absent', ...
              'Opt. still unknown', ...
              'Truth trajectory', ...
              'Estimated trajectory', ...
              'Visited waypoint', ...
              'Unvisited waypoint'};
    lgd = legend(ax, legItems, legStr, 'TextColor','k', 'Location','best');
    lgd.Color = 'w';
    lgd.EdgeColor = 'k';

    if nargin >= 6 && ~isempty(savePath)
        if ischar(savePath) || isstring(savePath)
            savePath = {char(savePath)};
        end
        for k = 1:numel(savePath)
            p = savePath{k};
            if isempty(p), continue; end
            [dname, ~, ~] = fileparts(p);
            if ~isempty(dname) && ~exist(dname, 'dir')
                mkdir(dname);
            end
            exportgraphics(fig, p, 'BackgroundColor','white', 'Resolution',150);
        end
    end
end


function plotWaypoints(ax, all, visited, visitedColor, visitedMarker)
    for i = 1:size(all,1)
        wp = all(i, :);
        isVisited = false;
        if ~isempty(visited)
            d = sqrt(sum((visited - wp).^2, 2));
            if any(d < 1e-2), isVisited = true; end
        end
        if isVisited
            plot(ax, wp(1), wp(2), visitedMarker, 'MarkerFaceColor', visitedColor, ...
                 'MarkerEdgeColor','k', 'MarkerSize', 11, 'LineWidth', 1.2);
        else
            plot(ax, wp(1), wp(2), 'rx', 'MarkerSize', 11, 'LineWidth', 2);
        end
    end
end
