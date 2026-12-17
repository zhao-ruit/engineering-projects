clear; clc; close all;

%% Read CSV file
data = readtable('imu_circle.csv');
mx = data.mag_x;
my = data.mag_y;

%% Correct Hard-iron effect

offset_x = (max(mx) + min(mx)) / 2;
offset_y = (max(my) + min(my)) / 2;

mx_hard = mx - offset_x;
my_hard = my - offset_y;

%% Correct Soft-iron effect

radius_x = (max(mx_hard) - min(mx_hard)) / 2;
radius_y = (max(my_hard) - min(my_hard)) / 2;

avg_radius = (radius_x + radius_y) / 2;

scale_x = avg_radius / radius_x;
scale_y = avg_radius / radius_y;

mx_corr = mx_hard * scale_x;
my_corr = my_hard * scale_y;

%% Plot X-Y before and after calibration
figure;

subplot(1,2,1);
plot(mx, my, '.');
xlabel('Magnetic X');
ylabel('Magnetic Y');
title('Magnetometer X-Y Data Before Calibration');
axis equal; grid on;

subplot(1,2,2);
plot(mx_corr, my_corr, '.');
xlabel('Corrected Magnetic X');
ylabel('Corrected Magnetic Y');
title('Magnetometer X-Y Data After Calibration');
axis equal; grid on;

%% Build time vector from timestamps
t = data.sec + data.nanosec * 1e-9;
t = t - t(1);

%% Plot time_series before and after calibration using real time
figure;

subplot(2,1,1);
plot(t, mx, 'DisplayName', 'raw mag_x');
hold on;
plot(t, mx_corr, 'DisplayName', 'corrected mag_x');
grid on;
xlabel('Time (s)');
ylabel('mag_x');
title('mag_x Before and After Calibration');
legend;

subplot(2,1,2);
plot(t, my, 'DisplayName', 'raw mag_y');
hold on;
plot(t, my_corr, 'DisplayName', 'corrected mag_y');
grid on;
xlabel('Time (s)');
ylabel('mag_y');
title('mag_y Before and After Calibration');
legend;

%% Print calibration parameters
disp('Hard-iron offsets:');
disp(['offset_x = ', num2str(offset_x)]);
disp(['offset_y = ', num2str(offset_y)]);

disp('Soft-iron scale factors:');
disp(['scale_x = ', num2str(scale_x)]);
disp(['scale_y = ', num2str(scale_y)]);