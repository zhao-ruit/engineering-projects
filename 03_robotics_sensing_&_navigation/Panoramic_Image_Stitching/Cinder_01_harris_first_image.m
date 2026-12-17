clc; clear; close all;

%% Folder of cinder wall images
imageDir = fullfile(fileparts(mfilename('fullpath')), 'Before_calibration', 'Cinder_brick_wall');
imds = imageDatastore(imageDir);

%% Harris settings
N = 500;
tileSize = [4 4];
threshValue = 300;
margin = 15;

%% Read first image
I = readimage(imds, 1);

if ndims(I) == 3
    grayImage = rgb2gray(I);
else
    grayImage = I;
end

grayImage = double(grayImage);

%% Harris corners
[y, x, ~] = harris(grayImage, N, 'tile', tileSize, 'thresh', threshValue);

valid = x > margin & x < size(grayImage,2)-margin & ...
        y > margin & y < size(grayImage,1)-margin;

x = x(valid);
y = y(valid);

%% Show result
figure;
imshow(I);
hold on;
plot(x, y, 'r+', 'MarkerSize', 6, 'LineWidth', 1);
title('Cinder Wall Image 1 Harris Corners');
hold off;