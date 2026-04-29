function activeMap = getActiveMap(knownMap, optWalls, logOdds, threshold, mode)
% GETACTIVEMAP  Combine known walls + optional walls.
%
%   activeMap = getActiveMap(knownMap, optWalls, logOdds, threshold, mode)
%
%   INPUTS
%       knownMap    N0x4 known walls
%       optWalls    Mx4 optional walls
%       logOdds     Mx1 current log-odds per optional wall
%       threshold   scalar; used with `mode` to decide which optional
%                   walls to include (default 2.0).
%       mode        'ekf' (default) -- only include walls classified
%                                     PRESENT (logOdds > threshold)
%                   'plan'          -- include PRESENT + UNDETERMINED
%                                     walls (exclude only those classified
%                                     absent). Safer for RRT planning.
%
%   OUTPUTS
%       activeMap   combined map
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 4 || isempty(threshold), threshold = 2.0; end
    if nargin < 5 || isempty(mode),      mode = 'ekf';    end

    if isempty(optWalls)
        activeMap = knownMap;
        return;
    end

    switch lower(mode)
        case 'plan'
            keep = logOdds > -threshold;  % include present + undetermined
        otherwise
            keep = logOdds > threshold;   % only confidently present
    end
    activeMap = [knownMap; optWalls(keep, :)];
end
