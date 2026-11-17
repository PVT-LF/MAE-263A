% MAE C163A/C263A Project
% Team 1

clear;close all;
%Initialize
DEVICENAME = 'COM3';         %%%5% Check which port is being used on your controller this needs to be modified!!!!!!!
                                            % ex) Windows: 'COM1'   Linux: '/dev/ttyUSB0' Mac: '/dev/tty.usbserial-*'
initialize();
input('Press any key to continue!');
%intial values to move motors to after setup
theta1 = 30; % joint angle defiend from horizontal
theta2 = 30;
theta3 = 30;
theta4 = 0;


% Move MX28_ID(1) to Theta1 angle
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta1)), 'uint32'));
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta2)), 'uint32'));
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta3)), 'uint32'));
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta4)), 'uint32'));

% Main
run=1;
while run
    while true
        thetainput=input('Input all 4 angles as a vector or a string with the file name (with full path if not in same folder) of a file containg time-stamped joint angles.\nIf input is left blank it will default to UCLA writing demonstration\nEnter 0 to break\n');
        %default val
        
        if isempty(thetainput)
            thetainput='Delta_UCLA_Joint_Trajectory_v3_0.csv';
            fprintf('Default Selected\n')
        end
        %validate input
        if thetainput == 0
            run=0;
            break
        elseif all(size(thetainput)==[1 4])||all(size(thetainput)==[4 1])
            theta1=thetainput(1);
            theta2=thetainput(2);% joint angle defiend from horizontal
            theta3=thetainput(3);
            theta4=thetainput(4);
            break
        elseif isstring(thetainput)||ischar(thetainput)
            temp=readmatrix(thetainput);
            timestamp=temp(:,1);
            theta1=temp(:,2);
            theta2=temp(:,3);
            theta3=temp(:,4);
            theta4=temp(:,5);
            clear temp
            if all(size(theta4)==size(theta3))&&all(size(theta2)==size(theta1))&&all(size(theta1)==size(theta3))&&all(size(theta2)==size(theta4))&&all(size(theta1)==size(theta4))&&all(size(theta2)==size(theta3))
                %equal amount of all joint angles
                break
            else
                fprintf('Non-equal amount of joint angles provided, restarting input process.\n')
            end
        end
    end
    if run==0
        break %stop midway if condition is met
    end
    if isscalar(theta1)||isscalar(theta2)||isscalar(theta3)||isscalar(theta4)
        % Move MX28_ID(1) to Theta1 angle
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta1)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta2)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta3)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta4)), 'uint32'));
    else
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta1(1))), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta2(1))), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta3(1))), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta4(1))), 'uint32'));
        tic %get start time of loop
        for ii=2:1:length(timestamp)
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta1(ii))), 'uint32'));
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta2(ii))), 'uint32'));
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta3(ii))), 'uint32'));
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot(theta4(ii))), 'uint32'));
            
            while toc<=timestamp(ii)
                %hold function until planned time for given motor position,
                %then allow function to move onto next position
            end

        end
        
    end
    fprintf('Finsihed Execution\n')


end

% Terminate
input('Press any key to terminate!');
terminate();






function [Thetamot] = ang2mot(theta)
    theta=theta+180;
    Thetamot=round(theta/360*4096);% Motor angle 0-4095 convert angle to motor val
    if Thetamot == 4096
        Thetamot=4095; %for real accuracy 360 should be at 0 but then it would need to move all the way back and could lead to issues, better to just stop slighly before 360
                        
    elseif Thetamot<0||Thetamot>4096
        fprintf('%f has returned invalid motor position, please validate angle\n',theta)
    end
end