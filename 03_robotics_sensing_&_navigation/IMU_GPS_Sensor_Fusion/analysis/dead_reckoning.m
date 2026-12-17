clear; clc; close all;

%% calibration from circle data
circle = readtable('imu_circle.csv');

mx_c = circle.mag_x;
my_c = circle.mag_y;

offset_x = (max(mx_c) + min(mx_c)) / 2;
offset_y = (max(my_c) + min(my_c)) / 2;

mx_h = mx_c - offset_x;
my_h = my_c - offset_y;

rx = (max(mx_h) - min(mx_h)) / 2;
ry = (max(my_h) - min(my_h)) / 2;

r_avg = (rx + ry) / 2;

sx = r_avg / rx;
sy = r_avg / ry;

%% read imu driving data
imu = readtable('imu_driving.csv');

t = imu.sec + imu.nanosec * 1e-9;
t = t - t(1);

ax = imu.lin_acc_x;
ay = imu.lin_acc_y;
gz = -imu.ang_vel_z;

%% forward velocity
v_raw = cumtrapz(t, ax);
v_raw = v_raw - v_raw(1);

drift = linspace(v_raw(1), v_raw(end), length(v_raw))';
v = v_raw - drift;

v = smoothdata(v, 'movmean', 50);

%% plot forward velocity
figure;
plot(t, v_raw, 'DisplayName', 'Raw Integrated Velocity');
hold on;
plot(t, v, 'DisplayName', 'Adjusted Velocity');
grid on;
xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Forward Velocity Estimate from IMU');
legend;

%% compare ay and omega*Xdot
figure;
plot(t, ay, 'DisplayName', 'Measured lateral acceleration a_y');
hold on;
plot(t, gz .* v, 'DisplayName', '\omega Xdot');
grid on;
xlabel('Time (s)');
ylabel('Acceleration (m/s^2)');
title('Comparison of a_y and \omega Xdot');
legend;

%% heading from magnetometer and complementary filter
mx = imu.mag_x;
my = imu.mag_y;

mx = (mx - offset_x) * sx;
my = (my - offset_y) * sy;

yaw_mag = unwrap(atan2(my, mx));
yaw_mag = yaw_mag - yaw_mag(1);

yaw = zeros(size(yaw_mag));
yaw(1) = yaw_mag(1);

alpha = 0.98;

for k = 2:length(t)
    dt = t(k) - t(k-1);
    yaw_pred = yaw(k-1) + gz(k) * dt;
    yaw(k) = alpha * yaw_pred + (1 - alpha) * yaw_mag(k);
end

yaw = unwrap(yaw);
yaw = yaw - yaw(1);
yaw = smoothdata(yaw, 'movmean', 20);

%% plot heading
figure;
plot(t, rad2deg(yaw_mag), 'DisplayName', 'Magnetometer Yaw');
hold on;
plot(t, rad2deg(yaw), 'DisplayName', 'Complementary Filter Yaw');
grid on;
xlabel('Time (s)');
ylabel('Yaw (deg)');
title('Heading Estimate');
legend;

%% gps track
gps = readtable('gps_driving.csv');

E = gps.utm_easting;
N = gps.utm_northing;

E = E - E(1);
N = N - N(1);

%% align initial heading
idx = find(gps.sec > gps.sec(1) + 5, 1);
if isempty(idx)
    idx = min(10, length(E));
end

psi_gps = atan2(N(idx), E(idx));
psi_imu = yaw(min(idx, length(yaw)));

yaw = yaw - psi_imu + psi_gps;

%% dead reckoning
v_e = v .* cos(yaw);
v_n = v .* sin(yaw);

x = cumtrapz(t, v_e);
y = cumtrapz(t, v_n);

%% scale for comparison
scale = 0.15;
x = scale * x;
y = scale * y;

%% plot trajectory comparison
figure;
plot(E, N, 'DisplayName', 'GPS Track');
hold on;
plot(x, y, 'DisplayName', 'IMU Dead Reckoning');
grid on;
axis equal;
xlabel('Easting (m)');
ylabel('Northing (m)');
title('Trajectory Comparison: GPS vs IMU Dead Reckoning');
legend;
axis equal;