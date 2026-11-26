
clear;
close all;


% robot geometry 

endbase = 100;     % end effector triangle base length
motorbase = 450;     % motor base triangle length
lowerarm = 250;    %lower arm length
upperarm = 100;    %upper arm length(driven arm)

%x,y,z are defined from the center of the motor base in whatever units used
%for robot geometry
%angles will be in degrees

%forward kinematics function input is motor angles, followed by robot
%geometry (endbase,motorbase,lowerarm,upperarm)

%forward kinematics function input is x,y,z position of end effector defined from center of motor base, followed by robot
%geometry (endbase,motorbase,lowerarm,upperarm)

%% verification of functions (only needed for testing)

%end effector position testing angle recovery
[x, y, z]=calcForward(30,10,20,endbase, motorbase, lowerarm, upperarm);
    
[theta1,theta2,theta3]=calcInverse(x,y,z,endbase, motorbase, lowerarm, upperarm);
 
[x2,y2,z2]=calcForward(theta1,theta2,theta3,endbase, motorbase, lowerarm, upperarm);

[theta1_rec,theta2_rec,theta3_rec]=calcInverse(x2,y2,z2,endbase, motorbase, lowerarm, upperarm);


%position recovery
x_test = 40; 
y_test = -30; 
z_test = -300;


[th1, th2, th3] = calcInverse(x_test, y_test, z_test,endbase, motorbase, lowerarm, upperarm);

[x_rec, y_rec, z_rec] = calcForward(th1, th2, th3,endbase, motorbase, lowerarm, upperarm);












