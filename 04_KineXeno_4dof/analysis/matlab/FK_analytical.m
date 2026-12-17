%% 3R Robot Arm - Forward Kinematics
clear; clc; close all;

%% 1. Geometric parameters (mm)
h  = 212;
L1 = 150;
L2 = 130;
L3 = 60;

%% 2. Joint angles (degrees)
theta1 = 30;
theta2 = 45;
theta3 = -60;

q1 = deg2rad(theta1);
q2 = deg2rad(theta2);
q3 = deg2rad(theta3);

%% 3. Homogeneous transformation functions
Rz = @(q) [cos(q) -sin(q) 0 0;
           sin(q)  cos(q) 0 0;
           0       0      1 0;
           0       0      0 1];

Ry = @(q) [cos(q)  0 sin(q) 0;
           0       1 0      0;
          -sin(q)  0 cos(q) 0;
           0       0 0      1];

Tx = @(d) [1 0 0 d;
           0 1 0 0;
           0 0 1 0;
           0 0 0 1];

Tz = @(d) [1 0 0 0;
           0 1 0 0;
           0 0 1 d;
           0 0 0 1];

%% 4. Forward kinematics
T01 = Rz(q1)*Tz(h);
T12 = Ry(-q2)*Tx(L1);
T23 = Ry(-q3)*Tx(L2);
T3T = Tx(L3);

T02 = T01*T12;
T03 = T02*T23;
T0T = T03*T3T;

%% 5. Joint positions
P0 = [0;0;0];
P1 = T01(1:3,4);  % J2
P2 = T02(1:3,4);  % J3
P3 = T03(1:3,4);  % Wrist
PT = T0T(1:3,4);  % TCP

R = T0T(1:3,1:3);

%% 6. Display results
disp('Homogeneous Transformation Matrix:');
disp(T0T);

disp('TCP Position (mm):');
disp(PT);

disp('TCP Orientation Matrix:');
disp(R);

%% 7. 3D visualization
P = [P0 P1 P2 P3 PT];

figure('Color','w','Name','3R Forward Kinematics');

plot3(P(1,:),P(2,:),P(3,:), ...
    '-o','LineWidth',2.5,'MarkerSize',7);
hold on;

% Joint labels
names = {'J1','J2','J3','Wrist','TCP'};
for i = 1:5
    text(P(1,i)+8,P(2,i)+8,P(3,i)+8,names{i});
end

% Base coordinate axes
scale = 70;
quiver3(0,0,0,scale,0,0,'r','LineWidth',1.5);
quiver3(0,0,0,0,scale,0,'g','LineWidth',1.5);
quiver3(0,0,0,0,0,scale,'b','LineWidth',1.5);

% TCP coordinate axes
quiver3(PT(1),PT(2),PT(3), ...
    scale*R(1,1),scale*R(2,1),scale*R(3,1), ...
    'r','LineWidth',1.5);

quiver3(PT(1),PT(2),PT(3), ...
    scale*R(1,2),scale*R(2,2),scale*R(3,2), ...
    'g','LineWidth',1.5);

quiver3(PT(1),PT(2),PT(3), ...
    scale*R(1,3),scale*R(2,3),scale*R(3,3), ...
    'b','LineWidth',1.5);

xlabel('X (mm)');
ylabel('Y (mm)');
zlabel('Z (mm)');
title('3R Robot Arm - Forward Kinematics');

axis equal;
grid on;
view(45,25);
xlim([-400 400]);
ylim([-400 400]);
zlim([0 600]);