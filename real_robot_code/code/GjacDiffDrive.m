function [G] = GjacDiffDrive(x, u)
% GjacDiffDrive: Jacobian of dynamics function g(x,u) for diff drive
% G = dg/dx evaluated at (pose, d, phi)
%
%   INPUTS
%       pose    3-by-1 robot pose [x; y; theta]
%       d       distance traveled (odometry)
%       phi     angle turned (odometry)
%    OUTPUTS
%       G       3-by-3 Jacobian matrix
%
%   Cornell University
%   Autonomous Mobile Robots
%   Homework 4
%   Jordan, Alexander

theta = x(3);
d = u(1);
phi = u(2);

if abs(phi) < 1e-6
    % straight line
    G = [1, 0, -d * sin(theta);
         0, 1,  d * cos(theta);
         0, 0,  1];
else
    % arc motion
    r = d / phi;
    G = [1, 0, r * (cos(theta + phi) - cos(theta));
         0, 1, r * (sin(theta + phi) - sin(theta));
         0, 0, 1];
end

end