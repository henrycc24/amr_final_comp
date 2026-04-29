function [mu, Sigma] = ekfPredict(mu_prev, Sigma_prev, d, phi, R)
% EKFPREDICT  EKF prediction step using differential-drive odometry.
%
%   [mu, Sigma] = ekfPredict(mu_prev, Sigma_prev, d, phi, R)
%
%   INPUTS
%       mu_prev     3x1 previous mean [x; y; theta]
%       Sigma_prev  3x3 previous covariance
%       d           scalar distance delta from DistanceSensorRoomba (m)
%       phi         scalar heading delta from AngleSensorRoomba (rad)
%       R           3x3 process noise covariance
%
%   OUTPUTS
%       mu          3x1 predicted mean
%       Sigma       3x3 predicted covariance
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    u = [d; phi];
    mu = integrateOdom(mu_prev(:), d, phi);
    mu = mu(:, end);
    mu(3) = atan2(sin(mu(3)), cos(mu(3)));

    G = GjacDiffDrive(mu_prev, u);
    % Motion-magnitude-scaled process noise: larger moves -> more noise
    alpha = 0.15;   % std per meter / per radian scaling
    Rscaled = R + diag([ (alpha*abs(d))^2, (alpha*abs(d))^2, (0.5*alpha*abs(phi))^2 ]);
    Sigma = G * Sigma_prev * G' + Rscaled;
    Sigma = (Sigma + Sigma') / 2;  % keep symmetric
end
