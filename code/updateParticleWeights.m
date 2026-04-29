function weights = updateParticleWeights(particles, weights_prev, actualDepth, ...
                                         map, sensorOrigin, sensorAngles, ...
                                         sigmaDepth, beaconObs, beaconLoc, ...
                                         sigmaBeaconRange, sigmaBeaconBearing)
% UPDATEPARTICLEWEIGHTS  Compute particle weights from depth + beacon obs.
%
%   weights = updateParticleWeights(particles, weights_prev, actualDepth,
%             map, sensorOrigin, sensorAngles, sigmaDepth,
%             beaconObs, beaconLoc, sigmaBeaconRange, sigmaBeaconBearing)
%
%   Uses log-likelihoods for numerical stability, then exponentiates after
%   shifting to the max log-weight.
%
%   INPUTS
%       particles             M-by-3 current particles [x y theta]
%       weights_prev          M-by-1 previous (normalized) weights
%       actualDepth           K-by-1 vector of actual depth readings (NaN
%                             / 0 treated as invalid)
%       map                   N-by-4 walls
%       sensorOrigin          1-by-2 sensor body-frame offset
%       sensorAngles          K-by-1 ray angles in sensor frame (rad)
%       sigmaDepth            depth measurement std (m)
%       beaconObs             B-by-3 matrix of beacon observations
%                             [tagNum, range, bearing] (rad); may be []
%       beaconLoc             b-by-3 [tagNum x y]
%       sigmaBeaconRange      beacon range std (m)
%       sigmaBeaconBearing    beacon bearing std (rad)
%
%   OUTPUTS
%       weights               M-by-1 normalized new weights
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    M = size(particles, 1);
    logW = log(max(weights_prev(:), 1e-300));

    % ---- Depth likelihood ----
    if ~isempty(actualDepth)
        z = actualDepth(:);
        valid = ~isnan(z) & z > 0;
        if any(valid)
            for m = 1:M
                zPred = raycast(particles(m,:)', map, sensorOrigin, sensorAngles, 10);
                zPred = zPred(:);
                dz = z(valid) - zPred(valid);
                % clip outliers to keep updates numerically tame
                dz = max(min(dz, 3*sigmaDepth*5), -3*sigmaDepth*5);
                logW(m) = logW(m) - 0.5 * sum((dz / sigmaDepth).^2);
            end
        end
    end

    % ---- Beacon likelihood ----
    if nargin >= 11 && ~isempty(beaconObs) && ~isempty(beaconLoc)
        for b = 1:size(beaconObs, 1)
            tagNum = beaconObs(b, 1);
            zRange = beaconObs(b, 2);
            zBear  = beaconObs(b, 3);

            idx = find(beaconLoc(:,1) == tagNum, 1);
            if isempty(idx), continue; end
            bx = beaconLoc(idx, 2);
            by = beaconLoc(idx, 3);

            for m = 1:M
                dx = bx - particles(m, 1);
                dy = by - particles(m, 2);
                rPred = sqrt(dx^2 + dy^2);
                bPred = atan2(dy, dx) - particles(m, 3);
                bPred = atan2(sin(bPred), cos(bPred));

                dR = zRange - rPred;
                dB = atan2(sin(zBear - bPred), cos(zBear - bPred));

                logW(m) = logW(m) ...
                        - 0.5 * (dR / sigmaBeaconRange)^2 ...
                        - 0.5 * (dB / sigmaBeaconBearing)^2;
            end
        end
    end

    % ---- Normalize ----
    logW = logW - max(logW);
    w = exp(logW);
    s = sum(w);
    if s <= 0 || ~isfinite(s)
        weights = ones(M, 1) / M;
    else
        weights = w / s;
    end
end
