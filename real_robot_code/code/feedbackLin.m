function [cmdV, cmdW] = feedbackLin(cmdVx,cmdVy,theta,epsilon)
% FEEDBACKLIN Transforms Vx and Vy commands into V and omega commands using
% feedback linearization techniques
% Inputs:
%  cmdVx: input velocity in x direction wrt inertial frame
%  cmdVy: input velocity in y direction wrt inertial frame
%  theta: orientation of the robot
%  epsilon: turn radius
% Outputs:
%  cmdV: fwd velocity
%  cmdW: angular velocity
%
% Last, First Name
% Calderon, Henry 

    c = cos(theta);
    s = sin(theta); 
    
    cmdV = cmdVx * c + (cmdVy * s); 
    cmdW = ((cmdVx * -s) + (cmdVy * c)) / epsilon; 
