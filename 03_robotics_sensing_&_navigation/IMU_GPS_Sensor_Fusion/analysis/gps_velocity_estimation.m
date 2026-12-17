clear; clc; close all;

%% Read IMU data
imuData = readtable('imu_driving.csv');

t_imu = imuData.sec + imuData.nanosec * 1e-9;
t_imu = t_imu - t_imu(1);

ax = -imuData.lin_acc_x;

% Raw integrated velocity
v_raw = cumtrapz(t_imu, ax);
v_raw = v_raw - v_raw(1);

% Linear drift removal
drift_line = linspace(v_raw(1), v_raw(end), length(v_raw))';
v_adj = v_raw - drift_line;

v_adj = -v_adj;


%% Read GPS data
gpsData = readtable('gps_driving.csv');

t_gps = gpsData.sec + gpsData.nanosec * 1e-9;
t_gps = t_gps - t_gps(1);

E = gpsData.utm_easting;
N = gpsData.utm_northing;

dE = diff(E);
dN = diff(N);
dt = diff(t_gps);

v_gps = sqrt(dE.^2 + dN.^2) ./ dt;
t_vgps = t_gps(2:end);


%% Plot comparison
figure;

plot(t_imu, v_adj, 'DisplayName', 'IMU Adjusted Velocity');
hold on;
plot(t_vgps, v_gps, 'DisplayName', 'GPS Velocity');
grid on;
xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Velocity Comparison: IMU and GPS');
legend('Location', 'best');