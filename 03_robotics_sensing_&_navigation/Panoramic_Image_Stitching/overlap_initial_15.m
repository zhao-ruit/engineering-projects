clc; clear; close all;

imageDir = fullfile(fileparts(mfilename('fullpath')), 'Before_calibration', 'Third_mosaic_15');
imds = imageDatastore(imageDir);

I = readimage(imds,1);
grayImage = im2gray(I);

points = detectHarrisFeatures(grayImage);
points = points.selectStrongest(200);

figure;
imshow(I); hold on;
plot(points);
title('15% overlap - Harris corners');
hold off;

saveas(gcf, 'Harris_15.png');