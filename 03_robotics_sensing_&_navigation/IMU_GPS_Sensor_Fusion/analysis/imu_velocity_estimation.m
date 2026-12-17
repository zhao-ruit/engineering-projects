clear; clc; close all;

%% Read IMU driving data
data = readtable('imu_driving.csv');

%% Build time vector
t = data.sec + data.nanosec * 1e-9;
t = t - t(1);

%% Extract linear acceleration
ax = -data.lin_acc_x;

%% Raw integrated velocity
v_raw = cumtrapz(t, ax);
v_raw = v_raw - v_raw(1);

%% Linear drift removal
drift_line = linspace(v_raw(1), v_raw(end), length(v_raw))';
v_adj = v_raw - drift_line;

%% Plot velocity before and after adjustment
figure;
plot(t, v_raw, 'DisplayName', 'Raw Integrated Velocity');
hold on;
plot(t, v_adj, 'DisplayName', 'Adjusted Velocity (linear drift removed)');
grid on;
xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Velocity Estimate from Accelerometer');
legend;