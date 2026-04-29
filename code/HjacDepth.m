function H = HjacDepth(x, map, sensor_pos, angles)
% HjacDepth: output the jacobian of the depth measurement. Returns the H matrix
%
%   INPUTS
%       x            3-by-1 vector of pose
%       map          of environment, n x [x1 y1 x2 y2] walls
%       sensor_pos   sensor position in the body frame [1x2]
%       angles       K-by-1 vector of ray angles in radians
%
%   OUTPUTS
%       H            Kx3 jacobian matrix
%
%   Cornell University
%   Autonomous Mobile Robots
%   Homework 4
%   Jordan, Alexander

delta = 1e-4;
K = length(angles);
n = 3;
H = zeros(K, n);

for j = 1:n
    posePlus = x(:);
    posePlus(j) = posePlus(j) + delta;
    poseMinus = x(:);
    poseMinus(j) = poseMinus(j) - delta;
    
    zPlus = depthPredict(posePlus, map, sensor_pos, angles);
    zMinus = depthPredict(poseMinus, map, sensor_pos, angles);
    
    H(:, j) = (zPlus - zMinus) / (2 * delta);
end

end