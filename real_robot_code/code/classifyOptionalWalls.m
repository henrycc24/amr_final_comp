function logOdds = classifyOptionalWalls(pose, actualDepth, knownMap, ...
                                         optWalls, logOdds, sensorOrigin, ...
                                         sensorAngles, maxRange)
% CLASSIFYOPTIONALWALLS  Bayesian log-odds update for optional walls.
%
%   logOdds = classifyOptionalWalls(pose, actualDepth, knownMap, optWalls,
%                                   logOdds, sensorOrigin, sensorAngles,
%                                   maxRange)
%
%   For each optional wall we:
%     1. Build two candidate maps: "with wall" (knownMap + this wall) and
%        "without wall" (knownMap only).
%     2. Ray-cast from the current pose under both maps.
%     3. For each ray that actually hits the optional wall in the
%        "with wall" model (i.e. the two predictions differ by more than
%        epsilon), compare the measured depth to each prediction and
%        nudge log-odds toward whichever matches better.
%
%   INPUTS
%       pose             3x1 [x; y; theta]
%       actualDepth      Kx1 measured depths (m)
%       knownMap         N0x4 known-wall segments
%       optWalls         Mx4 optional-wall segments
%       logOdds          Mx1 current log-odds (positive = more likely present)
%       sensorOrigin     1x2 sensor body-frame offset
%       sensorAngles     Kx1 ray angles (rad)
%       maxRange         sensor max range (m)
%
%   OUTPUTS
%       logOdds          Mx1 updated log-odds (clipped to +/- 8)
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if isempty(optWalls)
        return;
    end
    if nargin < 8 || isempty(maxRange), maxRange = 10; end

    z = actualDepth(:);
    K = numel(z);

    sigmaDepth = 0.2;
    deltaEps = 0.10;       % rays whose prediction differs by less than this are ignored
    updatePresent = 0.6;   % log-odds bump toward present
    updateAbsent  = -0.6;  % log-odds bump toward absent

    zWithoutAny = raycast(pose, knownMap, sensorOrigin, sensorAngles, maxRange);

    for w = 1:size(optWalls, 1)
        mapWith = [knownMap; optWalls(w, :)];
        zWith = raycast(pose, mapWith, sensorOrigin, sensorAngles, maxRange);

        % Rays where the optional wall changes the prediction
        diffMask = abs(zWith - zWithoutAny) > deltaEps;
        % Only use rays with a valid measurement
        validMeas = ~isnan(z) & z > 0.15 & z < maxRange - 0.1;
        useMask = diffMask & validMeas;

        if ~any(useMask)
            continue;
        end

        % Likelihood ratio using Gaussian model
        %   p(z|present) / p(z|absent) = exp(-(z-zWith)^2/(2s^2) + (z-zWithout)^2/(2s^2))
        dPresent = (z(useMask) - zWith(useMask)) / sigmaDepth;
        dAbsent  = (z(useMask) - zWithoutAny(useMask)) / sigmaDepth;

        % Sum of log-likelihood ratio across rays -> single log-odds update
        deltaLogOdds = sum(-0.5 * (dPresent.^2 - dAbsent.^2));

        % Soft-cap each update per iteration
        deltaLogOdds = max(min(deltaLogOdds, updatePresent * nnz(useMask)), ...
                                            updateAbsent  * nnz(useMask));

        logOdds(w) = logOdds(w) + deltaLogOdds;
    end

    logOdds = max(min(logOdds, 8), -8);
end
