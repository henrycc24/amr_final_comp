function [mu, Sigma] = handleBump(Robot, mu, Sigma)
% HANDLEBUMP  Non-blocking recovery after a bump sensor trigger.
%
%   [mu, Sigma] = handleBump(Robot, mu, Sigma)
%
%   Stops the robot, commands a slow reverse for ~1.5 s, then a slow turn
%   for ~1.5 s. Uses SetFwdVelAngVelCreate so the main loop continues to
%   read sensors and run EKF predict/correct during the maneuver.
%
%   Cornell University - MAE 5180 Final Competition
%   Calderon, Henry

    try
        SetFwdVelAngVelCreate(Robot, 0, 0);
    catch
    end
    pause(0.05);

    % Back up at 0.10 m/s for ~0.8 s (~-0.08 m). Short and fast so we spend
    % minimal time on recovery.
    try
        SetFwdVelAngVelCreate(Robot, -0.10, 0);
    catch
    end
    pause(0.8);

    % Turn at -0.5 rad/s for 0.5 s (~-0.25 rad).
    try
        SetFwdVelAngVelCreate(Robot, 0, -0.5);
    catch
    end
    pause(0.5);

    try
        SetFwdVelAngVelCreate(Robot, 0, 0);
    catch
    end
    pause(0.05);

    % Inflate covariance so post-bump sensor corrections can pull us back
    Sigma = Sigma + diag([0.05, 0.05, 0.15]);
    Sigma = (Sigma + Sigma') / 2;
end
