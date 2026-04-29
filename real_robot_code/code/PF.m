function [particles, weights] = PF(particles_prev, weights_prev, u, z, g, h, R, Q)
% PF: one iteration of the Particle Filter
%
% INPUTS
%   particles_prev  M x 3 matrix of previous particles [x, y, theta]
%   weights_prev    M x 1 vector of previous weights (normalized)
%   u               control input [d; phi] (odometry)
%   z               K x 1 measurement vector (depth readings)
%   g               dynamics function handle: @(x, u) -> 3 x 1 predicted state
%   h               measurement function handle: @(x) -> K x 1 predicted measurement
%   R               3 x 3 process noise covariance (for sampling dynamics)
%   Q               K x K measurement noise covariance
%
% OUTPUTS
%   particles       M x 3 matrix of new particles [x, y, theta]
%   weights         M x 1 vector of new weights (normalized)
%
% Cornell University
% Autonomous Mobile Robots
% Homework 5
% Jordan, Alexander


M = size(particles_prev, 1);  % number of particles
K = length(z);                 % number of measurements
particles_bar = zeros(M, 3);
weights_bar = zeros(M, 1);

% process noise std dev
sigma_R = sqrt(diag(R));

% measurement noise for likelihood computation
if ~isempty(Q)
    sigma_Q = sqrt(diag(Q));
else
    sigma_Q = 0.1 * ones(K, 1);  % default if Q not provided
end

% step 1: dynamics update (prediction) with noise
for m = 1:M
    x_prev = particles_prev(m, :)';
    
    % add process noise to control inputs or state
    % sample x_bar from p(x_t | x_{t-1}, u_t)
    noise = sigma_R .* randn(3, 1);
    x_bar = g(x_prev, u);
    x_bar = x_bar(:) + noise;
    
    particles_bar(m, :) = x_bar';
end

% step 2: measurement update (compute weights)
for m = 1:M
    x_bar = particles_bar(m, :)';
    
    % predicted measurement
    z_pred = h(x_bar);
    z_pred = z_pred(:);
    
    % assume independent Gaussian noise on each measurement
    % p(z|x) = prod_k N(z_k; z_pred_k, sigma_Q_k^2)
    
    % handle NaN 
    valid_idx = ~isnan(z) & ~isnan(z_pred);
    
    if sum(valid_idx) == 0
        % no valid measurements, use uniform weight
        weights_bar(m) = 1;
    else
        % compute log-likelihood to avoid numerical underflow
        z_valid = z(valid_idx);
        z_pred_valid = z_pred(valid_idx);
        sigma_valid = sigma_Q(valid_idx);
        
        log_likelihood = -0.5 * sum(((z_valid - z_pred_valid) ./ sigma_valid).^2);
        weights_bar(m) = exp(log_likelihood);
    end
end

% normalize weights
weight_sum = sum(weights_bar);
if weight_sum > 0
    weights_bar = weights_bar / weight_sum;
else
    % if all weights are zero, use uniform
    weights_bar = ones(M, 1) / M;
end

% step 3: resampling (with replacement, proportional to weights)
% low variance resampling for better performance
particles = zeros(M, 3);
weights = ones(M, 1) / M;  % after resampling, weights are uniform

% compute cumulative distribution
cdf = cumsum(weights_bar);

% low-variance resampling
r = rand / M;
idx = 1;
for m = 1:M
    u_resample = r + (m - 1) / M;
    while u_resample > cdf(idx) && idx < M
        idx = idx + 1;
    end
    particles(m, :) = particles_bar(idx, :);
end

end