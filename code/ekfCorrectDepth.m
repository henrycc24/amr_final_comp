function [mu, Sigma] = ekfCorrectDepth(mu_pred, Sigma_pred, z, map, ...
                                       sensorOrigin, sensorAngles, ...
                                       sigmaDepth, maxInnov)
% EKFCORRECTDEPTH  EKF correction step using Realsense depth readings.
%
%   [mu, Sigma] = ekfCorrectDepth(mu_pred, Sigma_pred, z, map,
%                                 sensorOrigin, sensorAngles, sigmaDepth,
%                                 maxInnov)
%
%   Rejects outlier rays (|innovation| > maxInnov, or NaN, or zero/max
%   saturation) before applying a standard linearized EKF update with a
%   block-diagonal Gaussian observation model.
%
%   INPUTS
%       mu_pred         3x1 predicted mean
%       Sigma_pred      3x3 predicted covariance
%       z               Kx1 actual depth readings (m)
%       map             Nx4 walls (active map, including classified opts)
%       sensorOrigin    1x2 sensor body-frame offset
%       sensorAngles    Kx1 ray angles (rad)
%       sigmaDepth      scalar depth std (m)
%       maxInnov        scalar innovation clip (m). Default 1.0.
%
%   OUTPUTS
%       mu              3x1 corrected mean
%       Sigma           3x3 corrected covariance
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 8 || isempty(maxInnov), maxInnov = 2.0; end

    z = z(:);
    K = numel(z);
    zPred = raycast(mu_pred(:), map, sensorOrigin, sensorAngles, 10);

    % Reject invalid rays
    valid = ~isnan(z) & z > 0.1 & z < 9.9 & abs(z - zPred) <= maxInnov;
    % If fewer than 2 rays survived, relax the gate (helps recovery from
    % heading errors rather than letting the EKF drift unchecked).
    if sum(valid) < 2
        valid = ~isnan(z) & z > 0.1 & z < 9.9 & abs(z - zPred) <= maxInnov * 2;
    end
    if ~any(valid)
        mu = mu_pred;
        Sigma = Sigma_pred;
        return;
    end

    H = HjacDepth(mu_pred(:), map, sensorOrigin, sensorAngles);

    % Drop rays whose numerical Jacobian is pathological (near a wall edge
    % or corner the finite-difference derivative can blow up).
    jacBad = any(abs(H) > 8, 2);
    valid(jacBad) = false;

    if sum(valid) < 1
        mu = mu_pred;
        Sigma = Sigma_pred;
        return;
    end

    H = H(valid, :);
    zPred = zPred(valid);
    z = z(valid);

    Q = (sigmaDepth^2) * eye(sum(valid));
    S = H * Sigma_pred * H' + Q;
    Kgain = Sigma_pred * H' / S;

    innov = z - zPred;
    % Huber-style clamp to keep single bad rays from pulling the mean far.
    innov = max(min(innov, 5*sigmaDepth), -5*sigmaDepth);

    mu = mu_pred + Kgain * innov;
    mu(3) = atan2(sin(mu(3)), cos(mu(3)));

    Sigma = (eye(3) - Kgain * H) * Sigma_pred;
    Sigma = (Sigma + Sigma') / 2;
end
