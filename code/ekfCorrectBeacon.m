function [mu, Sigma] = ekfCorrectBeacon(mu_pred, Sigma_pred, beaconObs, ...
                                        beaconLoc, sigmaRange, sigmaBearing, ...
                                        sensorOrigin)
% EKFCORRECTBEACON  EKF correction step using AprilTag beacon observations.
%
%   [mu, Sigma] = ekfCorrectBeacon(mu_pred, Sigma_pred, beaconObs,
%                                  beaconLoc, sigmaRange, sigmaBearing,
%                                  sensorOrigin)
%
%   beaconObs rows: [tagNum, range, bearing] measured in the robot body
%   frame (range in meters, bearing in rad, 0 = straight ahead, positive
%   = CCW/left). Unknown tags and stale readings are filtered out.
%
%   INPUTS
%       mu_pred       3x1 predicted mean
%       Sigma_pred    3x3 predicted covariance
%       beaconObs     B-by-3 [tag, range, bearing] rows
%       beaconLoc     b-by-3 [tag, x, y]
%       sigmaRange    scalar range noise std
%       sigmaBearing  scalar bearing noise std (rad)
%       sensorOrigin  1x2 sensor body-frame offset (used to lift the
%                     beacon observation back to the body-origin frame)
%
%   OUTPUTS
%       mu, Sigma     updated mean + covariance
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 7 || isempty(sensorOrigin), sensorOrigin = [0 0]; end
    if isempty(beaconObs), mu = mu_pred; Sigma = Sigma_pred; return; end

    mu = mu_pred;
    Sigma = Sigma_pred;

    for b = 1:size(beaconObs, 1)
        tagNum = beaconObs(b, 1);
        zR = beaconObs(b, 2);
        zB = atan2(sin(beaconObs(b,3)), cos(beaconObs(b,3)));

        idx = find(beaconLoc(:,1) == tagNum, 1);
        if isempty(idx), continue; end
        bx = beaconLoc(idx, 2);
        by = beaconLoc(idx, 3);

        % Body-origin position: the range/bearing passed in should already
        % be referenced to body origin (caller converted from camera frame).
        dx = bx - mu(1);
        dy = by - mu(2);
        q = dx^2 + dy^2;
        if q < 1e-6, continue; end
        r = sqrt(q);
        bPred = atan2(dy, dx) - mu(3);
        bPred = atan2(sin(bPred), cos(bPred));

        % Jacobian (range, bearing) wrt (x, y, theta)
        H = [ -dx/r,  -dy/r,  0;
               dy/q,  -dx/q, -1 ];

        zPred = [r; bPred];
        innov = [zR - zPred(1);
                 atan2(sin(zB - zPred(2)), cos(zB - zPred(2)))];

        % Robust gate
        if abs(innov(1)) > 1.5 || abs(innov(2)) > 1.0
            continue;
        end

        Q = diag([sigmaRange^2, sigmaBearing^2]);
        S = H * Sigma * H' + Q;
        K = Sigma * H' / S;

        mu = mu + K * innov;
        mu(3) = atan2(sin(mu(3)), cos(mu(3)));
        Sigma = (eye(3) - K * H) * Sigma;
        Sigma = (Sigma + Sigma') / 2;
    end
end
