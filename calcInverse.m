function [theta1,theta2,theta3] =calcInverse( x0,  y0,  z0,e, m, lower, upper) 
%inverse kinematics (x0, y0, z0) -> (theta1, theta2, theta3)
% returned in degrees

 theta1 = calcAngleYZ(x0, y0, z0,e, m, lower, upper); %theta 1
 theta2 = calcAngleYZ(x0*cosd(120) + y0*sind(120), y0*cosd(120)-x0*sind(120), z0,e, m, lower, upper);  %theta 2 rotate coords to +120 deg
 theta3 = calcAngleYZ(x0*cosd(-120) + y0*sind(-120), y0*cosd(-120)-x0*sind(-120), z0,e, m, lower, upper);  % theta 3 rotate coords to -120 deg
 if ~isreal(theta1)||~isreal(theta2)||~isreal(theta3)
     fprintf('no valid sol')
    
 end
end

% helper functions, calculates angle theta1 (for YZ-pane)
function theta=calcAngleYZ( x0,  y0,  z0,e, m, lower, upper) 

 y1 = -0.5 * 0.57735 * m; % f/2 * tg 30
 y0 = y0-(0.5 * 0.57735 * e);    % shift center to edge
 % z = a + b*y
  a = (x0*x0 + y0*y0 + z0*z0 +upper*upper - lower*lower - y1*y1)/(2*z0);
  b = (y1-y0)/z0;
 % discriminant
 d = -(a+b*y1)*(a+b*y1)+upper*(b*b*upper+upper); 
 if (d < 0)% non-existing point
     fprintf('no real sol')
     theta=1i;
     return

 end 
 yj = (y1 - a*b - sqrt(d))/(b*b + 1); % choosing outer point
 zj = a + b*yj;
 theta = 180.0/pi*atan2(-zj,(y1 - yj));
 
 end
