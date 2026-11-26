% MAE C163A/C263A Project
% Team 1
%https://www.youtube.com/watch?v=1VWksgPqyDs
clear;close all;
%Initialize
MX28_ID  = [2 3 5 6];  % Dynamixel ID: 1 2 3 4 5 6 %put ids for motorts 1 2 3 4 got rid of 5 and 6
             %off.set1 corresponds to motr id on index 1 etc
motor2.offset=1825-202; %motor 2 offset
motor3.offset=2200-202; %offset of mtor 3
motor5.offset=2250-202; %offset of motor 5
motor1.offset=2150-202;%offsetof motor 6

off.set1=motor2.offset;    %offset of motor 2 at index 1
off.set2=motor3.offset; %offset of motor 3 at index 2
off.set3=motor5.offset; %offset of motor 5 at index 3
off.set4=motor1.offset; %offset of end effecot rat index 4
DEVICENAME = 'COM5';         %%%5% Check which port is being used on your controller this needs to be modified!!!!!!!
                                            % ex) Windows: 'COM1'   Linux: '/dev/ttyUSB0' Mac: '/dev/tty.usbserial-*'
initialize();
MX28_PRESENT_POSITION     = 132;
input('Press any key to continue!');
%intial values to move motors to after setup
theta1 = 30; % joint angle defiend from horizontal
theta2 = 30;
theta3 = 30;
theta4 = 0;

%geomatry
e = 155.9;             % moving platform triangle SIDE LENGTH
m = 225.2;             % fixed platform triangle SIDE LENGTH
lower = 200;           % lower parallel rod length
upper = 80;           % upper motor arm length

maxdata=100000;
position.m1=zeros(100000,1);
position.m2=zeros(100000,1);
position.m3=zeros(100000,1);
position.m4=zeros(100000,1);
jj=0;


% Move MX28_ID(1) to Theta1 angle
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot1(theta1,off.set1)), 'uint32'));
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot2(theta2,off.set2)), 'uint32'));
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot3(theta3,off.set3)), 'uint32'));
write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot4(theta4,off.set4)), 'uint32'));

% Main
run=1;
while run
    while true
        userinput=input('Input all 4 angles as a vector or x,y,z position of end effector center or a string with the file name (with full path if not in same folder) of a file containg time-stamped joint angles.\nIf input is left blank it will default to UCLA writing demonstration\nEnter 0 to break\n');
        %default val
        
        if isempty(userinput)
            userinput='C:\Users\bob\Documents\MATLAB\263A\Delta_UCLA_Joint_Trajectory_v3_0.csv';
            fprintf('Default Selected\n')
        end
        %validate input
        if isnumeric(userinput) && isscalar(userinput) && userinput == 0
            run=0;
            break
        elseif all(size(userinput)==[1 3])||all(size(userinput)==[3 1])
            [theta1, theta2, theta3]=calcInverse(userinput(1),userinput(2),userinput(3),e,m,lower,upper);
 
            theta4=input('Input end effector joint angle in degree');
            if isreal(theta1)&&isreal(theta2)&&isreal(theta3)&&isscalar(theta4)
                break
            else
                fprintf('Invalid Points (outside workspace), pls try again\n')
            end
        elseif all(size(userinput)==[1 4])||all(size(userinput)==[4 1])
            theta1=userinput(1);
            theta2=userinput(2);% joint angle defiend from horizontal
            theta3=userinput(3);
            theta4=userinput(4);
            break
        elseif isstring(userinput)||ischar(userinput)
            temp=readmatrix(userinput);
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
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot1(theta1,off.set1)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot2(theta2,off.set2)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot3(theta3,off.set3)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot4(theta4,off.set4)), 'uint32'));
    else
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot1(theta1(1),off.set1)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot2(theta2(1),off.set2)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot3(theta3(1),off.set3)), 'uint32'));
        write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot4(theta4(1),off.set4)), 'uint32'));
        tic %get start time of loop
        for ii=2:1:length(timestamp)
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_GOAL_POSITION, typecast(int32(ang2mot1(theta1(ii),off.set1)), 'uint32'));
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_GOAL_POSITION, typecast(int32(ang2mot2(theta2(ii),off.set2)), 'uint32'));
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_GOAL_POSITION, typecast(int32(ang2mot3(theta3(ii),off.set3)), 'uint32'));
            write4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_GOAL_POSITION, typecast(int32(ang2mot4(theta4(ii),off.set4)), 'uint32'));
            

            while toc<=timestamp(ii)
                % Read present position
                jj=jj+1;
                position.m1(jj) = read4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(1), MX28_PRESENT_POSITION);
                position.m2(jj) = read4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(2), MX28_PRESENT_POSITION);
                position.m3(jj) = read4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(3), MX28_PRESENT_POSITION);
                position.m4(jj) = read4ByteTxRx(port_num, PROTOCOL_VERSION, MX28_ID(4), MX28_PRESENT_POSITION);

            
                % if (typecast(uint32(position.m1), 'int32') == ang2mot1(theta1(ii),off.set1))&&(typecast(uint32(position.m2), 'int32') == ang2mot2(theta2(ii),off.set2))&&(typecast(uint32(position.m3), 'int32') == ang2mot3(theta3(ii),off.set3))&&(typecast(uint32(position.m4), 'int32') == ang2mot4(theta4(ii),off.set4))
                %     fprintf('Motors Reached Postion before  planned time\n')
                %     break;
                % end
             end
            
        end
        
    end
    fprintf('Finsihed Execution\n')


end

% Terminate
input('Press any key to terminate!');
terminate();






function [Thetamot] = ang2mot1(theta,offset)
    %theta=theta+180;
    Thetamot=round(theta/360*4096)+offset;% Motor angle 0-4095 convert angle to motor val
    if Thetamot == 4096
        Thetamot=4095; %for real accuracy 360 should be at 0 but then it would need to move all the way back and could lead to issues, better to just stop slighly before 360
                        
    elseif Thetamot<0||Thetamot>4096
        fprintf('%f has returned invalid motor position, please validate angle\n',theta)
        Thetamot=2048;
    end
end

function [Thetamot] = ang2mot2(theta,offset)
    %theta=theta+180;
    Thetamot=round(theta/360*4096)+offset;% Motor angle 0-4095 convert angle to motor val
    if Thetamot == 4096
        Thetamot=4095; %for real accuracy 360 should be at 0 but then it would need to move all the way back and could lead to issues, better to just stop slighly before 360
                        
    elseif Thetamot<0||Thetamot>4096
        fprintf('%f has returned invalid motor position, please validate angle\n',theta)
        Thetamot=2048;
    end
end

function [Thetamot] = ang2mot3(theta,offset)
    %theta=theta+180;
    Thetamot=round(theta/360*4096)+offset;% Motor angle 0-4095 convert angle to motor val
    if Thetamot == 4096
        Thetamot=4095; %for real accuracy 360 should be at 0 but then it would need to move all the way back and could lead to issues, better to just stop slighly before 360
                        
    elseif Thetamot<0||Thetamot>4096
        fprintf('%f has returned invalid motor position, please validate angle\n',theta)
        Thetamot=2048;
    end
end

function [Thetamot] = ang2mot4(theta,offset)
    %theta=theta+180;
    Thetamot=round(theta/360*4096)+offset;% Motor angle 0-4095 convert angle to motor val

    if Thetamot == 4096
        Thetamot=4095; %for real accuracy 360 should be at 0 but then it would need to move all the way back and could lead to issues, better to just stop slighly before 360
                        
    elseif Thetamot<0||Thetamot>4096
        fprintf('%f has returned invalid motor position, please validate angle\n',theta)
        Thetamot=2048;
    end
end