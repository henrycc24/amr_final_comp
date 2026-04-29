function [mu, Sigma] = EKF(mu_prev, Sigma_prev, ut, zt, g, h, G_func, H_func, R, Q)
% EKF: one prediction + correction step of the Extended Kalman Filter
%
%   INPUTS
%       mu_prev     n-by-1 previous mean
%       Sigma_prev  n-by-n previous covariance
%       ut           current command [d; phi]
%       z           k-by-1 measurement vector
%       g           dynamics function handle:     @(x, u) -> n-by-1
%       h           measurement function handle:  @(x)    -> k-by-1
%       G_func      Jacobian of g handle:         @(x, u) -> n-by-n
%       H_func      Jacobian of h handle:         @(x)    -> k-by-n
%       R           n-by-n process noise covariance
%       Q           k-by-k measurement noise covariance
%
%   OUTPUTS
%       mu          n-by-1 updated mean
%       Sigma       n-by-n updated covariance
%
%   Cornell University
%   Autonomous Mobile Robots
%   Homework 4
%   Jordan, Alexander

mu_prev = mu_prev(:);
zt = zt(:);
n = length(mu_prev);

% PREDICTION STEP
muBar = g(mu_prev, ut);
muBar = muBar(:); % ensure column vector
Gt = G_func(mu_prev, ut); % n-by-n Jacobian at mu_{t-1}
SigmaBar = Gt * Sigma_prev * Gt' + R;

% CORRECTION STEP
Ht = H_func(muBar); % k-by-n Jacobian at mu_bar
S = Ht * SigmaBar * Ht' + Q; % k-by-k innovation covariance
K = SigmaBar * Ht' / S; % n-by-k Kalman gain
zPred = h(muBar);
zPred = zPred(:);

mu = muBar + K * (zt - zPred);
Sigma = (eye(n) - K * Ht) * SigmaBar;

end

