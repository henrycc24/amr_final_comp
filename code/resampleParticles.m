function [particles, weights] = resampleParticles(particles_in, weights_in)
% RESAMPLEPARTICLES  Systematic (low-variance) resampling of a weighted set.
%
%   [particles, weights] = resampleParticles(particles_in, weights_in)
%
%   INPUTS
%       particles_in   M-by-3 particle matrix
%       weights_in     M-by-1 normalized weights (sum to 1)
%
%   OUTPUTS
%       particles      M-by-3 resampled particles (with replacement)
%       weights        M-by-1 uniform weights 1/M
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    M = size(particles_in, 1);
    w = weights_in(:);
    if sum(w) <= 0 || any(~isfinite(w))
        w = ones(M,1) / M;
    else
        w = w / sum(w);
    end

    cdf = cumsum(w);
    r = rand / M;
    idx = 1;
    particles = zeros(M, 3);
    for m = 1:M
        u = r + (m - 1) / M;
        while u > cdf(idx) && idx < M
            idx = idx + 1;
        end
        particles(m, :) = particles_in(idx, :);
    end
    weights = ones(M, 1) / M;
end
