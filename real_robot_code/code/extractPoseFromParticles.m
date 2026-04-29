function [pose, Sigma, cluster] = extractPoseFromParticles(particles, weights)
% EXTRACTPOSEFROMPARTICLES  Weighted mean pose (with circular-mean heading).
%
%   [pose, Sigma, cluster] = extractPoseFromParticles(particles, weights)
%
%   INPUTS
%       particles   M-by-3 [x y theta]
%       weights     M-by-1 (if empty, assumed uniform)
%
%   OUTPUTS
%       pose        3-by-1 [x; y; theta] weighted mean pose
%       Sigma       3-by-3 sample covariance (theta via unwrapped residuals)
%       cluster     logical, true if particles appear converged
%                   (std(x) < 0.2 m AND std(y) < 0.2 m AND circ_std < 0.4 rad)
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    if nargin < 2 || isempty(weights)
        weights = ones(size(particles,1), 1) / size(particles,1);
    end
    w = weights(:) / sum(weights(:));

    mx = sum(w .* particles(:,1));
    my = sum(w .* particles(:,2));

    % circular mean of theta
    cs = sum(w .* cos(particles(:,3)));
    sn = sum(w .* sin(particles(:,3)));
    mth = atan2(sn, cs);

    pose = [mx; my; mth];

    dx = particles(:,1) - mx;
    dy = particles(:,2) - my;
    dth = atan2(sin(particles(:,3) - mth), cos(particles(:,3) - mth));

    M = size(particles,1);
    % weighted sample covariance
    D = [dx dy dth];
    Sigma = (D' * (D .* w)) * M / max(M-1, 1);

    stdx = sqrt(max(Sigma(1,1), 0));
    stdy = sqrt(max(Sigma(2,2), 0));
    R = sqrt(cs^2 + sn^2);  % mean resultant length
    circStd = sqrt(-2 * log(max(R, 1e-6)));

    cluster = (stdx < 0.2) && (stdy < 0.2) && (circStd < 0.4);
end
