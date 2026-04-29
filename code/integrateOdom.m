function [finalPose] = integrateOdom(initPose,d,phi)
% integrateOdom: Calculate the robot pose in the initial frame based on the
% odometry
% 
% [finalPose] = integrateOdom(initPose,dis,phi) returns a 3-by-N matrix of the
% robot pose in the initial frame, consisting of x, y, and theta.
%   INPUTS
%       initPose    robot's initial pose [x y theta]  (3-by-1)
%       d     distance vectors returned by DistanceSensorRoomba (1-by-N)
%       phi     angle vectors returned by AngleSensorRoomba (1-by-N)
% 
%   OUTPUTS
%       finalPose     The final pose of the robot in the initial frame
%       (3-by-N)
%   Cornell University
%   MAE 4180/5180 CS 3758: Autonomous Mobile Robots
%   Homework #2
%   Jordan, Alexander 

% debug 
% initPose = [0; 0; 0]; % origin 
% initPose = [1; 1; 0]; % position offset
% initPose = [1; 1; 1]; % full offset
% d = [1 1 1]; % 
% phi = [0 0 0]; % straight line motion 
% phi = [pi/8 pi/8 pi/8]; % arc moiton 
%d = 1; % debug scalars 
%phi = 1;

% scalar --> vector 
d = d(:);
phi = phi(:);

% initialize 
n = length(d);
x = zeros(n,1);
y = zeros(n,1);
theta = zeros(n,1);

% store previous
x_prev = initPose(1);
y_prev = initPose(2);
theta_prev = initPose(3);

for i = 1:n
    d_i = d(i);
    phi_i = phi(i);
    rotate = [cos(phi_i), -sin(phi_i); sin(phi_i), cos(phi_i)]; % rotate by phi matrix 
    if abs(phi_i) < 1e-6 % psuedo-straight line motion 
        x(i) = x_prev + d_i * cos(theta_prev);
        y(i) = y_prev + d_i * sin(theta_prev);
        theta(i) = theta_prev;
    else % arc motion 
        r_i = d_i/phi_i;
        % assume constant wheel velocity
         x_icc = x_prev - r_i * sin(theta_prev);
        y_icc = y_prev + r_i * cos(theta_prev);
        posRobotRelICC = [x_prev - x_icc; y_prev - y_icc];
        rotatedposRobotRelICC = rotate*posRobotRelICC; % rotate by phi around pos_icc
        x(i) = rotatedposRobotRelICC(1) + x_icc; % translate back to global coordinates
        y(i) = rotatedposRobotRelICC(2) + y_icc;
        theta(i) = theta_prev + phi_i;
    end 
    % update for i + 1
    x_prev = x(i);
    y_prev = y(i);
    theta_prev = theta(i);
end
finalPose = [x'; y'; theta';];
% disp(finalPose)
end
