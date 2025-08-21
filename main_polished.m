clear
close all
clc
run("imported_files\sollevatore\sollevatore_DataFile.m")
% run("imported_files\remover\remover_DataFile.m")
run("imported_files\prova_remover\remover_DataFile.m")
%% --- Time parameters ---
t00 = 2;         % time to raise lid
t0 = 0 + t00;    % rest position
t1 = t0 + 2;    % above knob, gripper open
t2 = t1 + 0.5;        % above knob, gripper closed
t3 = t2 + 1;          % knob unscrewed
t4 = t3 + 0.5;        % open gripper
t4_half = t4 + 0.3;   % above build plate
t5 = t4_half + 0.2;   % close gripper
t6 = t5 + 1;          % move plate out of support
t7 = t6 + 2.5;        % mpve plate over washer
t8 = t7 + 0.5;        % move plate inside washer
t9 = t8 + 1;          % wait for washer             increase back to 4
t10 = t9 + 0.5;       % move plate outside washer
t11 = t10 + 1.5;      % move plate in front of remover
t12 = t11 + 0.3;
t13 = t12 + 0.5;      % move gripper up and open it
t14 = t13 + 0.2;      % close gripper on manopola
t15 = t14 + 1;        % screw manopola
t16 = t15 + 0.3;      % open gripper
t17 = t16 + 1.5;        % move robot in front of aligner
t18 = t17 + 0.3;      % position gripper correctly to grab aligner
t19 = t18 + 0.3;      % grab aligner
t20 = t19 + 0.2;      % detach aligner from supports  
t21 = t20 + 1.5;      % put aligner in black box
t22 = t21 + 0.2;      % open gripper
t23 = t22 + 1.5;      % move robot over manopola
t24 = t23 + 0.2;      % close gripper
t25 = t24 + 1;        % unscrew manopola
t26 = t25 + 0.2;      % open gripper
t26_half = t26 + 0.3; % above build plate
t27 = t26_half + 0.2; % close gripper
t28 = t27 + 0.5;      % hoerizontal move with plate   
t29 = t28 + 1;        % move in position of blade
t30 = t29 + 0.7;      % cut supports
t31 = t30 + 1.5;      % move in front of printer
t32 = t31 + 0.3;      % horizontal move

tf = t32;
dt = 0.01; 
timeVec = 0+dt:dt:tf;
% halveTimes('tf')

%% --- Robot and IK initialization ---
[robot, ik, weights, endEffector] = initRobotUR3();
qInit = [-pi/2,-pi/2,0,0,0,0]; % initial configuration
h_cube = 130; % height of the robot's platform (mm)

%% --- Segment 01: Move from rest position to above knob ---
% Action: raise the lid
wp00 = [
   -0.0853;
   -0.3385;
    0.6088];
R00 = [
   -0.0000    0.0000   -0.0000;
    0.0000    1.0000    0.0000;
   -1.0000   -0.0000    1.0000];

wp0 = [
   -0.0853;
   -0.3385;
    0.6088];
R0 = [
   -0.0000    1.0000   -0.0000;
    0.0000   -0.0000   -1.0000;
   -1.0000   -0.0000   -0.0000];

T00  = makePose(R00, wp00);
T0  = makePose(R0, wp0);

time = 0+dt:dt:t0/2;
moveLid1 = linspace(0.5815-0.088701,-0.25,length(time))';
moveLid2 = holdPosition(t0/2,tf,dt,moveLid1(end));
moveLid = [moveLid1; moveLid2];

qSol00 = holdPosition(0,t0,dt,qInit);
qSol00(:,1) = linspace(-pi/2,-pi,length(qSol00));
cfg00  = gripperMotion(0, t0, 0, 0, timeVec);
qInit = qSol00(end,:);
%% --- Segment 01: Move from rest position to above knob ---
% Action: Robot moves from the initial rest pose to a position above the knob,
% with the gripper open.

% wp0 = [
%     0.3384;
%    -0.0853;
%     0.6088];
% 
% R0 = [
%    -0.0000    0.0000    1.0000;
%    -0.0000    1.0000   -0.0000;
%    -1.0000   -0.0000   -0.0000];

wp1 = [
   -0.2190;
   -0.4105;
    0.2889 - h_cube/1000];
R1 = [
   -1.0000    0.0000    0.0000;
    0.0000   -1.0000    0.0000;
    0.0000   -0.0000   -1.0000];
T1  = makePose(R1, wp1);

qSol01 = moveRobot(t0, t1, dt, T0, T1, ik, endEffector, weights, qInit);
cfg01  = gripperMotion(t0, t1, 0, 0, timeVec);
qInit = qSol01(end,:);

%% --- Segment 12: Hold position, close gripper ---
% Action: Robot stays in place above knob and closes the gripper to grip it.
qSol12 = holdPosition(t1, t2, dt, qInit);
cfg12  = gripperMotion(t1, t2, 0, pi/5, timeVec);

%% --- Segment 23: Vertical lift and joint 6 rotation ---
% Action: Robot lifts the knob slightly and rotates joint 6 to unscrew it.
R2 = R1; wp2 = wp1;
T2  = makePose(R2, wp2);

R3 = R2; wp3 = wp2; wp3(3) = wp2(3) + 0.02;
T3  = makePose(R3, wp3);

t2_3 = t2+dt:dt:t3;
q6vec = linspace(qInit(6), 6*pi + qInit(6), length(t2_3));
qSol23 = moveRobot(t2, t3, dt, T2, T3, ik, endEffector, weights, qInit, q6vec);
cfg23  = gripperMotion(t2, t3, pi/5, pi/5, timeVec);
qInit = qSol23(end,:);

% rotation matrix to attach gripper to manopola
Rgrip_man = [
   -0.3079    0.9514   -0.0000;
   -0.9514   -0.3079    0.0000;
    0.0000    0.0000    1.0000];

%% --- Segment 34: Hold position, open gripper ---
% Action: Robot holds knob in position, then opens gripper to release it.
qSol34 = holdPosition(t3, t4, dt, qInit);
cfg34  = gripperMotion(t3, t4, pi/5, 0, timeVec);

%% --- Segment 45: Lower onto build plate, close gripper ---
% Action: Robot moves down to the build plate and closes gripper to grasp it.
R4 = R3; wp4 = wp3;
T4 = makePose(R4, wp4);

R4_half = R3; wp4_half = wp3; wp4_half(3) = wp3(3) - 0.04;
T4_half = makePose(R4_half, wp4_half);

qSol44_half = moveRobot(t4, t4_half, dt, T4, T4_half, ik, endEffector, weights, qInit);
qSol4_half5 = holdPosition(t4_half, t5, dt, qSol44_half(end,:));
qSol45 = [qSol44_half; qSol4_half5];

cfg45 = gripperMotion(t4, t5, 0, pi/6.5, timeVec);
qInit = qSol45(end,:);

% trasform to attach manopola to holder
Rhold_man = [
    0.9998    0.0189    0.0000;
   -0.0189    0.9998    0.0000;
   -0.0000   -0.0000    1.0000];
wphold_man = [
   -0.0000;
   -0.0020;
    0.0004];

%% --- Segment 56: Horizontal move with build plate ---
% Action: Robot moves build plate horizontally out of its support.
R5 = R4_half; wp5 = wp4_half;
T5 = makePose(R5, wp5);

R6 = R5; wp6 = wp5; wp6(1) = wp5(1) + 0.1;
T6 = makePose(R6, wp6);

qSol56 = moveRobot(t5, t6, dt, T5, T6, ik, endEffector, weights, qInit);
cfg56  = gripperMotion(t5, t6, pi/6.5, pi/6.5, timeVec);
qInit = qSol56(end,:);

% transform to attach grip point to plate
wpgrip_plate = [
   -0.0210;
    0.0295;
    0.3069];

Rgrip_plate = [
   -0.0000    0.0000   -1.0000;
    1.0000   -0.0000   -0.0000;
   -0.0000   -1.0000   -0.0000];

%% --- Segment 67: move over washer---
% Action: Robot moves over washer.

R7 = R6; 

wp7 = [
   -0.385;
    0.085;
    0.4000 - h_cube/1000];
T7 = makePose(R7, wp7);

qSol67 = moveRobot(t6, t7, dt, T6, T7, ik, endEffector, weights, qInit);
cfg67  = gripperMotion(t6, t7, pi/6.5, pi/6.5, timeVec);
qInit = qSol67(end,:);

%% --- Segment 78: vertical move with build plate ---
% Action: Robot moves build plate vertically inside washer.

R8 = R7; 

wp8 = wp7;  wp8(3) = wp7(3) - 0.11;
T8 = makePose(R8, wp8);

qSol78 = moveRobot(t7, t8, dt, T7, T8, ik, endEffector, weights, qInit);
cfg78  = gripperMotion(t7, t8, pi/6.5, pi/6.5, timeVec);
qInit = qSol78(end,:);

%% --- Segment 89: wait for washing ---
% Action: Robot waits still for the washing

R9 = R8; 

wp9 = wp8; 
T9 = makePose(R9, wp9);

qSol89 = holdPosition(t8,t9,dt,qInit);
cfg89  = gripperMotion(t8, t9, pi/6.5, pi/6.5, timeVec);
qInit = qSol89(end,:);

t89 = t8+dt:dt:t9;
fan_act1 = holdPosition(0,t8,dt,0);
fan_act2 = linspace(0,20*pi,length(t89))';
fan_act3 = holdPosition(t9,tf,dt,0);
fan_act = [fan_act1;fan_act2;fan_act3];

%% --- Segment 910: vertical move with build plate ---
% Action: Robot moves build plate vertically up outside washer.

R10 = R9; 

wp10 = wp9;  wp10(3) = wp9(3) + 0.11;
T10 = makePose(R10, wp10);

qSol910 = moveRobot(t9, t10, dt, T9, T10, ik, endEffector, weights, qInit);
cfg910  = gripperMotion(t9, t10, pi/6.5, pi/6.5, timeVec);
qInit = qSol910(end,:);

%% --- Segment 1011: move in front of remover ---
% Action: Robot moves build plate in front of remover.

R11 = [
    0.0000   -1.0000    0.0000;
   -1.0000    0.0000    0.0000;
    0.0000   -0.0000   -1.0000]; 

wp11 = [
    0;
    0.4500 - 0.0110 - 0.06;  % 0.0110 is distance betw origin of remover and hole center
    0.270 - 0.007026-h_cube/1000];  % 0-007026 is distance between grip point and surface of plate1
T11 = makePose(R11, wp11);

qSol1011 = moveRobot(t10, t11, dt, T10, T11, ik, endEffector, weights, qInit);
cfg1011  = gripperMotion(t10, t11, pi/6.5, pi/6.5, timeVec);
qInit = qSol1011(end,:);

%% --- Segment 1112: Horizontal move with build plate ---
% Action: Robot moves build plate horizontally inside remover support.
R12 = R11; wp12 = wp11; wp12(2) = wp11(2) + 0.06;
T12 = makePose(R12, wp12);

qSol1112 = moveRobot(t11, t12, dt, T11, T12, ik, endEffector, weights, qInit);
cfg1112  = gripperMotion(t11, t12, pi/6.5, pi/6.5, timeVec);
qInit = qSol1112(end,:);

% transform to attach remover platform to plate
wppl_platf = [
    0.0265;
    0.2754;
   -0.0658];  

Rpl_platf = [
   -1.0000   -0.0000   -0.0000;
    0.0000   -1.0000   -0.0005;
   -0.0000   -0.0005    1.0000];

%% --- Segment 1213: go up to manopola, open gripper ---
% Action: Robot move up to manopola and opens the gripper

R13 = R12; wp13 = wp12; wp13(3) = wp12(3) + 0.04;
T13 = makePose(R13, wp13);

qSol1213_half1 = holdPosition(t12,t12+0.2,dt,qInit);
qSol1213_half2 = moveRobot(t12+0.2, t13, dt, T12, T13, ik, endEffector, weights, qInit);
qSol1213 = [qSol1213_half1;qSol1213_half2];

cfg1213 = gripperMotion(t12, t13, pi/6.5, 0, timeVec);
qInit = qSol1213(end,:);

%% --- Segment 1314: Hold position, close gripper ---
% Action: Robot stays in place above knob and closes the gripper to grip it.
qSol1314 = holdPosition(t13, t14, dt, qInit);
cfg1314  = gripperMotion(t13, t14, 0, pi/5, timeVec);

% trasform to attach manopola to gripper
Rgrip_manr = [
    1.0000    0.0000   -0.0000
   -0.0000    1.0000   -0.0000
    0.0000    0.0000    1.0000];
wpgrip_manr = [
    0.0000;
    0.0000;
    0.0000];

%% --- Segment 1415: Vertical lift and joint 6 rotation ---
% Action: Robot lifts the knob slightly and rotates joint 6 to screw it.
R14=R13; wp14 = wp13;
T14 = makePose(R14,wp14);

R15 = R14; wp15 = wp14; wp15(3) = wp14(3) - 0.02;
T15  = makePose(R15, wp15);

t1415 = t14+dt:dt:t15;
q6vec1 = linspace(qInit(6), qInit(6)-6*pi, length(t1415));
qSol1415 = moveRobot(t14, t15, dt, T14, T15, ik, endEffector, weights, qInit, q6vec1);
cfg1415  = gripperMotion(t14, t15, pi/5, pi/5, timeVec);
qInit = qSol1415(end,:);

%% --- Segment 1516: Hold position, open gripper ---
% Action: Robot holds knob in position, then opens gripper to release it.
R16=R15; wp16 = wp15;
T16 = makePose(R16,wp16);

qSol1516 = holdPosition(t15, t16, dt, qInit);
cfg1516  = gripperMotion(t15, t16, pi/5, 0, timeVec);
%% --- Segment 1617: lift plate and move robot in front of aligner ---
% Action: while the build plate is lifted the Robot is positioned in front 
% of the aligner.

% lift plate of z_plate 
z_plate = - 0.280; %m
t1617 = t16+dt:dt:t17;

z_lift1 = holdPosition(0,t16,dt,0);
z_lift2 = linspace(0,z_plate,length(t1617))';
z_lift3 = holdPosition(t17,tf,dt,z_plate);
z_lift = [z_lift1;z_lift2;z_lift3];

R17 = [
    0    -1    0;
    0     0    1;
   -1     0    0]; 

wp17 = [
    0.0000;
    0.3678;
    0.270 - z_plate - 0.0752 - h_cube/1000];  % 0.0752 is overall height of build plate assembly
T17  = makePose(R17, wp17);

qSol1617 = moveRobot(t16, t17, dt, T16, T17, ik, endEffector, weights, qInit);
cfg1617  = gripperMotion(t16, t17, 0, 0, timeVec);
qInit = qSol1617(end,:);


%% --- Segment 1718: rotate gripper to grab aligner ---
% Action: 

R18 = [
   -1     0    0;
    0     0    1;
    0     1    0]; 

wp18 = wp17; wp18(1) = wp17(1) + 30.8/1000; wp18(2) = wp17(2) - 5.33/1000; wp18(3) = wp17(3) - 44/1000;
T18  = makePose(R18, wp18);

qSol1718 = moveRobot(t17, t18, dt, T17, T18, ik, endEffector, weights, qInit);
cfg1718  = gripperMotion(t17, t18, pi/4.3, pi/4.3, timeVec);
qInit = qSol1718(end,:);

%% --- Segment 1819: Horizontal move with build plate ---
% Action: Robot moves build plate horizontally inside remover support.
R19 = R18; wp19 = wp18; wp19(2) = wp18(2) + 0.008;
T19 = makePose(R19, wp19);

qSol1819 = moveRobot(t18, t19, dt, T18, T19, ik, endEffector, weights, qInit);
cfg1819  = gripperMotion(t18, t19, pi/4.3, pi/4.2, timeVec);
qInit = qSol1819(end,:);

% transform to attach gripper to aligner
wpgr_alig = [
    0.0301;
    0.0470;
    0.0259];  

Rgr_alig = [
   -0.9999    0.0000    0.0105;
   -0.0105   -0.0005   -0.9999;
   -0.0000   -1.0000    0.0005];

%% --- Segment 1920: remove aligner from supports ---
% Action: gripper is flicked by 15 degrees
theta = deg2rad(-15);
rho = 0.150; %m
Rx = [
    1      0           0;
    0 cos(theta) -sin(theta);
    0 sin(theta)  cos(theta)];
R20 = Rx*R19;
wp20 = wp19; wp20(2) = wp19(2) - rho*(1-cos(theta)); wp20(3) = wp19(3) + rho*sin(theta); 
T20 = makePose(R20, wp20);

qSol1920 = moveRobot(t19, t20, dt, T19, T20, ik, endEffector, weights, qInit);
cfg1920  = gripperMotion(t19, t20, pi/4.1, pi/4.1, timeVec);
qInit = qSol1920(end,:);

%% --- Segment 2021: position aligner over balckbox ---
% Action: robot moves in position of aligner_pos in blackbox
% meanwhile remover lowers build plate

R21 = [
    0.0000    1.0000   -0.0000
    1.0000   -0.0000   -0.0000
    0.0000    0.0000   -1.0000];

wp21 = [
    0.400;
    0.000;
    0.100+0.028-h_cube/1000];  % 0.020 is distance from grip point to aligner


T21 = makePose(R21, wp21);

qSol2021 = moveRobot(t20, t21, dt, T20, T21, ik, endEffector, weights, qInit);
cfg2021  = gripperMotion(t20, t21, pi/4.1, pi/4.1, timeVec);
qInit = qSol2021(end,:);

% lower plate of remover to pos 0 
t020 = 0+dt:dt:t20;
t2021 = t20+dt:dt:t21;

z_lift(length(t020)+1:length(t020)+length(t2021)) = linspace(z_plate,0,length(t2021))';
z_lift(length(t020)+length(t2021)+1:end) = zeros(length(timeVec)-(length(t020)+length(t2021)),1);

%% --- Segment 2122: Hold position, open gripper ---
% Action: Robot holds aligner in position, then opens gripper to release it.
T22 = T21;
qSol2122 = holdPosition(t21, t22, dt, qInit);
cfg2122  = gripperMotion(t21, t22, pi/4.1, 0, timeVec);

Ralig_conv = [
   -0.0087   -1.0000   -0.0014;
   -0.0018   -0.0014    1.0000;
   -1.0000    0.0087   -0.0018];

wpalig_conv = [
    0.0311;
   -0.0025;
    0.0464];

%% --- Segment 2223: move over remover ---
% Action: Robot moves over build plate in remover
% meanwhile conveyor moves to go inside blackbox

R23 = [
    0.0000   -1.0000    0.0000;
   -1.0000    0.0000    0.0000;
    0.0000   -0.0000   -1.0000]; 

wp23 = [
    0;
    0.4500 - 0.0110;  % 0.0110 is distance betw origin of remover and hole center
    0.270 - 0.007026-h_cube/1000+0.04-0.02];  % 0-007026 is distance between grip point and surface of plate1
T23 = makePose(R23, wp23);


qSol2223 = moveRobot(t22, t23, dt, T22, T23, ik, endEffector, weights, qInit);
cfg2223  = gripperMotion(t22, t23, 0, 0, timeVec);
qInit = qSol2223(end,:);

% actuate conveyor, move of x_conv
x_move = 0.350; %m
t_in = t22+3;
t_out = t_in+3;
time_in = t22+dt:dt:t_in;
time_out = t_in+dt:dt:t_out;

x_conv1 = holdPosition(0,t22,dt,0);
x_conv2 = linspace(0,x_move,length(time_in))';
x_conv3 = linspace(x_move,2*x_move,length(time_out))';

if tf > t_out
    x_conv4 = holdPosition(t_out,tf,dt,2*x_move);
    x_conv = [x_conv1;x_conv2;x_conv3;x_conv4];
    x_conv_config = [timeVec',x_conv];
else
    x_conv = [x_conv1;x_conv2;x_conv3];
    time = 0+dt:dt:t_out;
    x_conv_config = [time',x_conv];
end

%% --- Segment 2324: Hold position, close gripper ---
R24 = R23; wp24 = wp23; T24 = T23;
% Action: Robot stays in place above knob and closes the gripper to grip it.
qSol2324 = holdPosition(t23, t24, dt, qInit);
cfg2324  = gripperMotion(t23, t24, 0, pi/5, timeVec);

% trasform to attach manopola to gripper
Rgrip_manr1 = [
    0.9998    0.0212    0.0000;
   -0.0212    0.9998   -0.0000;
   -0.0000    0.0000    1.0000];
% wphold_man = [
%    -0.0000;
%    -0.0000;
%     0.0000];

%% --- Segment 2425: Vertical lift and joint 6 rotation ---
% Action: Robot lifts the knob slightly and rotates joint 6 to unscrew it.

R25 = R24; wp25 = wp24; wp25(3) = wp24(3) + 0.02;
T25  = makePose(R25, wp25);

t2425 = t24+dt:dt:t25;
q6vec1 = linspace(qInit(6), qInit(6)+6*pi, length(t2425));
qSol2425 = moveRobot(t24, t25, dt, T24, T25, ik, endEffector, weights, qInit, q6vec1);
cfg2425  = gripperMotion(t24, t25, pi/5, pi/5, timeVec);
qInit = qSol2425(end,:);

%% --- Segment 2526: Hold position, open gripper ---
% Action: Robot holds knob in position, then opens gripper to release it.
R26 = R25; wp26= wp25; T26 = T25;
qSol2526 = holdPosition(t25, t26, dt, qInit);
cfg2526  = gripperMotion(t25, t26, pi/5, 0, timeVec);

%% --- Segment 2627: Lower onto build plate, close gripper ---
% Action: Robot moves down to the build plate and closes gripper to grasp it.

R26_half = R25; wp26_half = wp25; wp26_half(3) = wp25(3) - 0.04;
T26_half = makePose(R26_half, wp26_half);

qSol2626_half = moveRobot(t26, t26_half, dt, T26, T26_half, ik, endEffector, weights, qInit);
qSol26_half27 = holdPosition(t26_half, t27, dt, qSol2626_half(end,:));
qSol2627 = [qSol2626_half; qSol26_half27];

cfg2627 = gripperMotion(t26, t27, 0, pi/6.5, timeVec);
qInit = qSol2627(end,:);

% % trasform to attach manopola to holder
% Rhold_man = [
%     0.9405   -0.3397   -0.0000;
%     0.3397    0.9405   -0.0000;
%     0.0000    0.0000    1.0000];
% wphold_man = [
%    -0.0000;
%    -0.0020;
%     0.0004];

%% --- Segment 2728: Horizontal move with build plate ---
% Action: Robot moves build plate horizontally out of its support.

R28 = R26_half; wp28 = wp26_half; wp28(2) = wp26_half(2) - 0.1;
T28 = makePose(R28, wp28);

qSol2728 = moveRobot(t27, t28, dt, T26_half, T28, ik, endEffector, weights, qInit);
cfg2728  = gripperMotion(t27, t28, pi/6.5, pi/6.5, timeVec);
qInit = qSol2728(end,:);

% transform to attach grip point to plate
wpgrip_plate = [
   -0.0210;
    0.0295;
    0.3069];

Rgrip_plate = [
   -0.0000    0.0000   -1.0000;
    1.0000   -0.0000   -0.0000;
   -0.0000   -1.0000   -0.0000];

%% --- Segment 2829: move over container---
% Action: Robot moves over washer.
% meanwhile remover is lifted

R29 = R28; 

wp29 = [
    0.144;
    0.4500 - 0.0110;  % 0.0110 is distance betw origin of remover and hole center
    0.1375+0.0682-h_cube/1000];  %0.0682 is distance between grip point and plate' surface
T29 = makePose(R29, wp29);

qSol2829 = moveRobot(t28, t29, dt, T28, T29, ik, endEffector, weights, qInit);
cfg2829  = gripperMotion(t28, t29, pi/6.5, pi/6.5, timeVec);
qInit = qSol2829(end,:);

% lift plate of remover to pos z_plate 
t028 = 0+dt:dt:t28;
t2829 = t28+dt:dt:t29;

z_lift(length(t028)+1:length(t028)+length(t2829)) = linspace(0,z_plate,length(t2829))';
z_lift(length(t028)+length(t2829)+1:end) = ones(length(timeVec)-(length(t028)+length(t2829)),1)*z_plate;

%% --- Segment 2930: Horizontal move with build plate ---
% Action: Robot moves build plate horizontally out of its support.

R30 = R29; wp30 = wp29; wp30(1) = wp29(1) - 0.33;
T30 = makePose(R30, wp30);

qSol2930 = moveRobot(t29, t30, dt, T29, T30, ik, endEffector, weights, qInit);
cfg2930  = gripperMotion(t29, t30, pi/6.5, pi/6.5, timeVec);
qInit = qSol2930(end,:);

Rcont_supp = [
   -0.9999   -0.0105    0.0000;
    0.0000   -0.0005   -1.0000;
    0.0105   -0.9999    0.0005];

wpcont_supp1 = [
    0.0306;
    0.0259;
    0.0000];
wpcont_supp2 = [
    0.0000;
    0.0000;
    0.0467];

%% --- Segment 3031: move with build plate ---
% Action: Robot moves build plate in front of printer
R31 = [
   -1.0000    0.0000    0.0000;
    0.0000   -1.0000    0.0000;
    0.0000   -0.0000   -1.0000]; 
wp31 = [
   -0.1190;
   -0.4105;
    0.1389];
T31 = makePose(R21,wp31);
qSol3031 = moveRobot(t30, t31, dt, T30, T31, ik, endEffector, weights, qInit);
cfg3031  = gripperMotion(t30, t31, pi/6.5, pi/6.5, timeVec);
qInit = qSol3031(end,:);

%% --- Segment 3132: Horizontal move with build plate ---
% Action: Robot moves build plate horizontally in its support.

R32 = R31; wp32 = wp31; wp32(1) = wp31(1) - 0.1;
T32 = makePose(R32, wp32);

qSol3132 = moveRobot(t31, t32, dt, T31, T32, ik, endEffector, weights, qInit);
cfg3132  = gripperMotion(t31, t32, pi/6.5, pi/6.5, timeVec);
qInit = qSol3132(end,:);
%% --- Merge all joint configurations and gripper states ---
robotConfig   = mergeConfigs(timeVec, {qSol00,qSol01,qSol12,qSol23,qSol34, ...
    qSol45,qSol56,qSol67,qSol78,qSol89,qSol910,qSol1011,qSol1112,qSol1213, ...
    qSol1314,qSol1415,qSol1516,qSol1617,qSol1718,qSol1819,qSol1920,qSol2021, ...
    qSol2122,qSol2223,qSol2324,qSol2425,qSol2526,qSol2627,qSol2728,qSol2829, ...
    qSol2930,qSol3031,qSol3132}); % 

gripperConfig = mergeGripperConfigs(timeVec, {cfg00,cfg01,cfg12,cfg23,cfg34, ...
    cfg45,cfg56,cfg67,cfg78,cfg89,cfg910,cfg1011,cfg1112,cfg1213,cfg1314, ...
    cfg1415,cfg1516,cfg1617,cfg1718,cfg1819,cfg1920,cfg2021,cfg2122,cfg2223, ...
    cfg2324,cfg2425,cfg2526,cfg2627,cfg2728,cfg2829,cfg2930,cfg3031,cfg3132}); % 