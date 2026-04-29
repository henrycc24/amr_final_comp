function particles = initializeParticles(waypoints, N, orientationsPerWP)
% INITIALIZEPARTICLES  Distribute N particles over candidate start waypoints.
%
%   particles = initializeParticles(waypoints, N)
%   particles = initializeParticles(waypoints, N, orientationsPerWP)
%
%   Every particle is placed exactly at one of the k candidate waypoints
%   (with a tiny isotropic jitter of +/-1 cm to break symmetry). At each
%   waypoint the orientations are distributed uniformly in [0, 2*pi).
%
%   INPUTS
%       waypoints           k-by-2 matrix of candidate [x y] start locations
%       N                   desired total number of particles
%       orientationsPerWP   (optional) orientations per waypoint; default
%                           ceil(N/k)
%
%   OUTPUTS
%       particles           M-by-3 matrix of [x y theta] particles
%                           (M = k * orientationsPerWP may differ slightly
%                           from N so every waypoint gets equal coverage)
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    k = size(waypoints, 1);
    if nargin < 3 || isempty(orientationsPerWP)
        orientationsPerWP = max(8, ceil(N / k));
    end

    M = k * orientationsPerWP;
    particles = zeros(M, 3);
    idx = 1;
    for i = 1:k
        thetas = linspace(0, 2*pi, orientationsPerWP + 1);
        thetas = thetas(1:end-1);
        for j = 1:orientationsPerWP
            jitter = 0.01 * (rand(1,2) - 0.5);
            particles(idx, :) = [waypoints(i,:) + jitter, thetas(j)];
            idx = idx + 1;
        end
    end
end
