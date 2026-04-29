function [particles, weights, mu, Sigma, stats] = pfPredictUpdate( ...
        particles, weights, odomRows, actualDepth, map, sensorOrigin, ...
        sensorAngles, sigmaDepth, beaconObs, beaconLoc, ...
        sigmaBeaconRange, sigmaBeaconBearing, params)
% PFPREDICTUPDATE  Continuous particle-filter localization step.
%
%   Propagates particles through any new odometry rows, corrects the weights
%   with depth and beacon observations, resamples when the effective sample
%   size is low, and returns the weighted pose mean/covariance.

    if nargin < 13 || isempty(params)
        params = struct();
    end

    M = size(particles, 1);
    weights = normalizeWeights(weights, M);

    distBase = getParam(params, 'distNoiseBase', 0.004);
    distScale = getParam(params, 'distNoiseScale', 0.05);
    angleBase = getParam(params, 'angleNoiseBase', 0.006);
    angleScale = getParam(params, 'angleNoiseScale', 0.05);
    roughXY = getParam(params, 'rougheningXY', 0.006);
    roughTheta = getParam(params, 'rougheningTheta', 0.015);
    resampleFrac = getParam(params, 'resampleThreshold', 0.5);
    clusterRadius = getParam(params, 'clusterRadius', 0.35);

    % Prediction: sample noisy odometry for each particle.
    if ~isempty(odomRows)
        for i = 1:size(odomRows, 1)
            d = odomRows(i, 2);
            phi = odomRows(i, 3);
            dNoise = (distBase + distScale * abs(d)) * randn(M, 1);
            phiNoise = (angleBase + angleScale * abs(phi)) * randn(M, 1);

            for m = 1:M
                p = integrateOdom(particles(m, :)', d + dNoise(m), phi + phiNoise(m));
                particles(m, :) = p(:, end)';
            end
            particles(:, 3) = wrapAngle(particles(:, 3));
        end
    end

    hasDepth = ~isempty(actualDepth);
    hasBeacon = ~isempty(beaconObs);
    if hasDepth || hasBeacon
        weights = updateParticleWeights(particles, weights, actualDepth, ...
            map, sensorOrigin, sensorAngles, sigmaDepth, beaconObs, beaconLoc, ...
            sigmaBeaconRange, sigmaBeaconBearing);
    end

    ess = 1 / sum(weights.^2);
    resampled = false;
    if ess < resampleFrac * M
        [particles, weights] = resampleParticles(particles, weights);
        particles(:, 1:2) = particles(:, 1:2) + roughXY * randn(M, 2);
        particles(:, 3) = wrapAngle(particles(:, 3) + roughTheta * randn(M, 1));
        resampled = true;
        ess = M;
    end

    [mu, Sigma, converged, clusterFrac] = dominantClusterPose( ...
        particles, weights, clusterRadius);

    stats = struct();
    stats.ess = ess;
    stats.essFrac = ess / M;
    stats.resampled = resampled;
    stats.converged = converged;
    stats.clusterFrac = clusterFrac;
    stats.numParticles = M;
end


function weights = normalizeWeights(weights, M)
    weights = weights(:);
    if numel(weights) ~= M || sum(weights) <= 0 || any(~isfinite(weights))
        weights = ones(M, 1) / M;
    else
        weights = weights / sum(weights);
    end
end


function val = getParam(params, name, defaultVal)
    if isfield(params, name) && ~isempty(params.(name))
        val = params.(name);
    else
        val = defaultVal;
    end
end


function [pose, Sigma, converged, clusterFrac] = dominantClusterPose(particles, weights, radius)
% Use the densest local particle cluster as the pose estimate. This avoids
% steering toward the mean of two separated hypotheses after relocalization.
    M = size(particles, 1);
    weights = normalizeWeights(weights, M);
    r2 = radius^2;
    scores = zeros(M, 1);

    for i = 1:M
        dx = particles(:, 1) - particles(i, 1);
        dy = particles(:, 2) - particles(i, 2);
        mask = (dx.^2 + dy.^2) <= r2;
        scores(i) = sum(weights(mask));
    end

    [~, idx] = max(scores);
    dx = particles(:, 1) - particles(idx, 1);
    dy = particles(:, 2) - particles(idx, 2);
    mask = (dx.^2 + dy.^2) <= r2;
    clusterFrac = sum(weights(mask));

    if nnz(mask) < max(8, round(0.03 * M))
        mask = true(M, 1);
        clusterFrac = 1;
    end

    clusterWeights = weights(mask);
    clusterWeights = clusterWeights / sum(clusterWeights);
    [pose, Sigma, converged] = extractPoseFromParticles(particles(mask, :), clusterWeights);
end


function theta = wrapAngle(theta)
    theta = atan2(sin(theta), cos(theta));
end
