clear
close
clc



%%%% times
t0 = 0;    % rest pos
t1 = 4;    % over manopola grip open
t2 = 4.5;  % over manopola grip close
t3 = 5.5;  % unscrwed manopola
t4 = 6;    % open gripper
t4_half = 6.3;  % over building plate
t5 = 6.5;  % close gripper
t6 = 7.5;  % traslation of plate out of support
dt = 0.02; 
timeVec = t0:dt:t6;

%%%% kinematics solver %%%%
%%% define robot
robot = loadrobot('universalUR3','DataFormat', 'row');
%%% add gripper to tool0
gripper = rigidBody('gripper');
% transform from tool0 to gripper
tform = trvec2tform([0, 0.0, 0.1442]); 
gripperJoint = rigidBodyJoint('gripper_fixed', 'fixed');
setFixedTransform(gripper.Joint, tform);
% Add gripper to final body (tool0)
addBody(robot, gripper, 'tool0');

% remove joint limits
for i = 1:robot.NumBodies
    j = robot.Bodies{i}.Joint;
    if strcmp(j.Type, 'revolute')
        
        j.PositionLimits = [-inf, inf];
    end
end

%%% define object for computing inverse kinematics
ik = inverseKinematics("RigidBodyTree",robot,"SolverAlgorithm","LevenbergMarquardt");
weights = [1 1 1 1 1 1];
endEffector = robot.BodyNames{end}; % nome end-effector


%%%% Transform01 %%%%
% from rest  position to manopola

h_cube = 120; % height of the robot's platform (mm)
wp0 = [
   -0.0853;
   -0.3385;
    0.6088];

R0 = [
   -0.0000    1.0000   -0.0000;
    0.0000   -0.0000   -1.0000;
   -1.0000   -0.0000   -0.0000];

T0 = [R0, wp0;
      [0 0 0 1]];


wp1 = [
   -0.2190;
   -0.4105;
    0.2889 - h_cube/1000];

R1 = [
   -1.0000    0.0000    0.0000;
    0.0000   -1.0000    0.0000;
    0.0000   -0.0000   -1.0000];

T1 = [R1, wp1;
      [0 0 0 1]];

%%% compute inverse kinematics for robot config

t01 = t0:dt:t1;
[T01, vel, acc] = transformtraj(T0,T1,[t0,t1],t01);

qInit = [pi,-pi/2,0,0,0,0]; % configurazione iniziale

qSol01 = zeros(length(t01), numel(qInit));

for i =1:length(t01)

    [qSol_i, ~] = ik(endEffector, T01(:,:,i), weights, qInit);
    qSol01(i,:) =  qSol_i;
    qInit = qSol_i;
end

%%% compute gripper config
% cfg01 = gripperMotion(t0, t1, false, false, timeVec); % it's open -> open
cfg01 = gripperMotion(t0, t1, 0,0, timeVec); % it's open -> open

%%%% Transform12 %%%%
% close gripper's fingers. robot stays still
% cfg12 = gripperMotion(t1, t2, false, true,  timeVec); % it's open -> close
cfg12 = gripperMotion(t1, t2, 0,pi/5,  timeVec); % it's open -> close

t12 = t1+dt:dt:t2;
% qInit = qSol_i; % configurazione iniziale

qSol12 = zeros(length(t12), numel(qInit));

for i =1:length(t12)
    qSol12(i,:) =  qInit;
end


%%%% Transform23 %%%%
% unscrew
% cfg23 = gripperMotion(t2, t3, true, true,  timeVec); % it's close -> close
cfg23 = gripperMotion(t2, t3, pi/5, pi/5,  timeVec); % it's close -> close

t23 = t2+dt:dt:t3;
q6 = linspace(qInit(6),6*pi+qInit(6),length(t23));

% transform to go up vertically
wp2 = wp1;
R2 = R1;
T2 = [R2, wp2;
      [0 0 0 1]];

wp3 = wp2; wp3(3) = wp2(3)+0.02;
R3 = R2;

T3 = [R3, wp3;
      [0 0 0 1]];

[T23, vel, acc] = transformtraj(T2,T3,[t2,t3],t23);


qSol23 = zeros(length(t23), numel(qInit));
for i =1:length(t23)
    [qSol_i, ~] = ik(endEffector, T23(:,:,i), weights, qInit);
    qSol_i(6) =  q6(i);
    qSol23(i,:) = qSol_i;
    qInit = qSol_i;
end

% rotation matrix to attach gripper to manopola
Rgrip_man = [
   -0.3079    0.9514   -0.0000;
   -0.9514   -0.3079    0.0000;
    0.0000    0.0000    1.0000];



%%%% Transform34 %%%%
% open gripper's fingers. robot stays still
% cfg34 = gripperMotion(t3, t4, true, false,  timeVec); % it's closed -> open
cfg34 = gripperMotion(t3, t4, pi/5, 0,  timeVec); % it's closed -> open

t34 = t3+dt:dt:t4;
% qInit = qSol_i; % configurazione iniziale

qSol34 = zeros(length(t34), numel(qInit));

for i =1:length(t34)
    qSol34(i,:) =  qInit;
end

Rhold_man = [
    0.9405   -0.3397   -0.0000;
    0.3397    0.9405   -0.0000;
    0.0000    0.0000    1.0000];
wphold_man = [
   -0.0000;
   -0.0020;
    0.0004];



%%%% Transform45 %%%%
% grab the building plate
% here in time [t4,t4_half] move robot 
% in time [t4,t5] close gripper

cfg45 = gripperMotion(t4, t5, 0, pi/6.5,  timeVec); % it's open -> close

t44_half = t4+dt:dt:t4_half;

% transform to go down vertically
wp4 = wp3;
R4 = R3;
T4 = [R4, wp4;
      [0 0 0 1]];

wp4_half = wp3; wp4_half(3) = wp3(3)-0.04;
R4_half = R3;

T4_half = [R4_half, wp4_half;
      [0 0 0 1]];

[T44_half, vel, acc] = transformtraj(T4,T4_half,[t4,t4_half],t44_half);


qSol44_half = zeros(length(t44_half), numel(qInit));
for i =1:length(t44_half)
    [qSol_i, ~] = ik(endEffector, T44_half(:,:,i), weights, qInit);
    qSol44_half(i,:) = qSol_i;
    qInit = qSol_i;
end

t4_half5 = t4_half+dt:dt:t5;
qSol4_half5 = ones(length(t4_half5), numel(qInit)).*qInit;

qSol45 = [qSol44_half;qSol4_half5];


%%%% Transform56 %%%%
% grab the palte and move it out of the support
wpgrip_plate = [
   -0.0210;
    0.0295;
    0.3069];

Rgrip_plate = [
   -0.0000    0.0000   -1.0000;
    1.0000   -0.0000   -0.0000;
   -0.0000   -1.0000   -0.0000];


cfg56 = gripperMotion(t5, t6, pi/6.5, pi/6.5,  timeVec); % it's close -> close

t56 = t5+dt:dt:t6;

% transform to move horizzontally
wp5 = wp4_half;
R5 = R4_half;
T5 = [R5, wp5;
      [0 0 0 1]];

wp6 = wp5; wp6(1) = wp5(1) + 0.1;
R6 = R5;

T6 = [R6, wp6;
      [0 0 0 1]];

[T56, vel, acc] = transformtraj(T5,T6,[t5,t6],t56);


qSol56 = zeros(length(t56), numel(qInit));
for i =1:length(t56)
    [qSol_i, ~] = ik(endEffector, T56(:,:,i), weights, qInit);
    qSol56(i,:) = qSol_i;
    qInit = qSol_i;
end


%%%% define final config %%%%
%%% for gripper 
gripperConfig = nan(length(timeVec), 2);
cfg_all = {cfg01, cfg12, cfg23, cfg34, cfg45, cfg56};

for k = 1:length(cfg_all)
    cfg = cfg_all{k};
    idx = ~isnan(cfg(:,1));
    gripperConfig(idx, :) = cfg(idx, :);  % sovrascrive dove definito
end
gripperConfig = [timeVec',gripperConfig];


%%% for robot
robotConfig = [timeVec', [qSol01;qSol12;qSol23;qSol34;qSol45;qSol56]];







