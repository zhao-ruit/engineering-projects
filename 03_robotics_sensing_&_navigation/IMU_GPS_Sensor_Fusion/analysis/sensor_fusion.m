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

%% Print calibration parameters
disp('Hard-iron offsets:');
disp(['offset_x = ', num2str(offset_x)]);
disp(['offset_y = ', num2str(offset_y)]);

disp('Soft-iron scale factors:');
disp(['scale_x = ', num2str(scale_x)]);
disp(['scale_y = ', num2str(scale_y)]);

%% Switch to driving data for sensor fusion
data = readtable('imu_driving.csv');
mx = data.mag_x;
my = data.mag_y;

%% Apply previously obtained calibration to driving data
mx_hard = mx - offset_x;
my_hard = my - offset_y;

mx_corr = mx_hard * scale_x;
my_corr = my_hard * scale_y;

%% Build time vector from timestamps

t = data.sec + data.nanosec * 1e-9;
t = t - t(1);

%% Comupute yaw from magnetometer

yaw_raw = atan2(my, mx);
yaw_corr = atan2(my_corr, mx_corr);

%% Unwarp yaw angles

yaw_raw = unwrap(yaw_raw);
yaw_corr = unwrap(yaw_corr);

%% Shift start from zero
yaw_raw  = yaw_raw  - yaw_raw(1);
yaw_corr = yaw_corr - yaw_corr(1);

%% Convert yaw angles from radians to degrees

yaw_raw_deg = rad2deg(yaw_raw);
yaw_corr_deg = rad2deg(yaw_corr);

%% Comupute yaw by intergrating gyroscope data
gz = data.ang_vel_z;

yaw_gyro = cumtrapz(t,-gz);
yaw_gyro = yaw_gyro - yaw_gyro(1);

yaw_gyro_deg = rad2deg(yaw_gyro);

%% Complementary Filter
alpha = 0.98;

yaw_comp = zeros(size(yaw_corr));
yaw_comp(1) = yaw_corr(1); 

for k = 2:length(t)
    dt = t(k)-t(k-1);
    yaw_pre = yaw_comp(k-1) + (-gz(k))*dt;
    yaw_comp(k) = alpha*yaw_pre + (1-alpha)*yaw_corr(k);
end

yaw_comp_deg = rad2deg(yaw_comp);

%% Plot magnetometer, gyro, and complementary filter yaw
figure;
plot(t, yaw_corr_deg, 'DisplayName', 'Low-Pass filtered magnetometer data');
hold on;
plot(t, yaw_gyro_deg, 'DisplayName', 'High-Pass filtered integrated gyro data)');
plot(t, yaw_comp_deg, 'DisplayName', 'Complementary Filter Yaw');
grid on;
xlabel('Time (s)');
ylabel('Yaw (deg)');
title('Yaw Comparison: Magnetometer, Gyro, and Complementary Filter');
legend;

%% Yaw angles obtained from quaternion
qx = data.ori_x;
qy = data.ori_y;
qz = data.ori_z;
qw = data.ori_w;

yaw_imu = atan2(2*(qw.*qz + qx.*qy), 1 - 2*(qy.^2 + qz.^2));
yaw_imu = unwrap(yaw_imu);
yaw_imu = -yaw_imu;
yaw_imu = yaw_imu - yaw_imu(1);
yaw_imu_deg = rad2deg(yaw_imu);

%% Final comparison with IMU yaw
figure;

plot(t, yaw_corr_deg, 'DisplayName','Magnetometer Yaw');
hold on;
plot(t, yaw_gyro_deg, 'DisplayName','Gyro Integrated Yaw');
plot(t, yaw_comp_deg, 'DisplayName','Complementary Filter Yaw');
plot(t, yaw_imu_deg, 'DisplayName','IMU Yaw');

grid on;
xlabel('Time (s)');
ylabel('Yaw (deg)');
title('Final Yaw Comparison with IMU Reference');
legend;