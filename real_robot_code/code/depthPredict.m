function[depth] = depthPredict(robotPose,map,sensorOrigin,angles)
% DEPTHPREDICT: predict the depth measurements for a robot given its pose
% and the map
%
%   DEPTH = DEPTHPREDICT(ROBOTPOSE,MAP,SENSORORIGIN,ANGLES) returns
%   the expected depth measurements for a robot 
%
%   INPUTS
%       robotPose   	3-by-1 pose vector in global coordinates (x,y,theta)
%       map         	N-by-4 matrix containing the coordinates of walls in
%                   	the environment: [x1, y1, x2, y2]
%       sensorOrigin	origin of the sensor-fixed frame in the robot frame: [x y]
%       angles      	K-by-1 vector of the angular orientation of the range
%                   	sensor(s) in the sensor-fixed frame, where 0 points
%                   	forward. All sensors are located at the origin of
%                   	the sensor-fixed frame.
%
%   OUTPUTS
%       depth       	K-by-1 vector of depths (meters)
%
%
%   Cornell University
%   Autonomous Mobile Robots
%   Jordan, Alexander 

% debug 
% robotPose = [1 -1 pi/2];
% map = [0 2 2 0;
%     0 2 -2 0;
%     0 -2 2 0;
%     0 -2 -2 0];
% sensorOrigin = [0.1 0];
% angles = [-1 0 1];

depth = zeros(length(angles), 1);
beta = zeros(length(angles), 1);
maxD = 10;
theta = robotPose(3);
R_IB = [cos(theta), -sin(theta);
        sin(theta),  cos(theta)];

% Sensor global coordinates [robot pose + sensor origin]
sensorGlobal = robotPose(1:2) + R_IB*sensorOrigin.';

% Iterate through rays 
for i = 1:length(angles)

    % Ray directionality [theta + angle offset)
    beta(i) = theta + angles(i);
    x1 = sensorGlobal(1);
    y1 = sensorGlobal(2);
    x2 = sensorGlobal(1) + maxD*cos(beta(i));  
    y2 = sensorGlobal(2) + maxD*sin(beta(i));

    minD = maxD; % initialize to max range
   
    % Iterate through map elements 
    for j = 1:size(map, 1)
        x3 = map(j, 1);
        y3 = map(j, 2);
        x4 = map(j, 3);
        y4 = map(j, 4);
        
        % Check for intersection
        [isIntersect, xi, yi] = intersectPoint(x1, y1, x2, y2, x3, y3, x4, y4);
        
        if isIntersect
            % Calculate range (distance from sensor to intersection)
            range = sqrt((xi - x1)^2 + (yi - y1)^2);
            
            % Keep the closest intersection
            if range < minD
                minD = range;
            end
        end

    end
    % Convert range to depth (perpendicular distance to camera plane)
    depth(i) = minD * cos(angles(i));

end

end
