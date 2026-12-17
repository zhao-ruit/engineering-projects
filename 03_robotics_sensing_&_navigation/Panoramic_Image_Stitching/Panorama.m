clc; clear; close all;

%% image set
imageDir = fullfile(fileparts(mfilename('fullpath')), 'Before_calibration', 'Cinder_brick_wall');
buildingScene = imageDatastore(imageDir);

I1 = readimage(buildingScene,1);
I2 = readimage(buildingScene,2);

gray1 = im2gray(I1);
gray2 = im2gray(I2);

%% Harris corners
[y1, x1, m1] = harris(gray1, 400, 'tile', [4 4], 'thresh', 500);
[y2, x2, m2] = harris(gray2, 400, 'tile', [4 4], 'thresh', 500);

points1 = cornerPoints([x1 y1]);
points2 = cornerPoints([x2 y2]);

figure;
imshow(gray1); hold on; plot(x1,y1,'r+'); title('Image 1 Harris corners');

figure;
imshow(gray2); hold on; plot(x2,y2,'r+'); title('Image 2 Harris corners');

%% feature extraction
[features1, points1] = extractFeatures(gray1, points1);
[features2, points2] = extractFeatures(gray2, points2);

%% feature matching
indexPairs = matchFeatures(features2, features1, ...
    'MatchThreshold', 10, ...
    'MaxRatio', 0.6, ...
    'Unique', true);

fprintf('Number of matches: %d\n', size(indexPairs,1));

matchedPoints2 = points2(indexPairs(:,1), :);
matchedPoints1 = points1(indexPairs(:,2), :);

figure;
showMatchedFeatures(gray2, gray1, matchedPoints2, matchedPoints1, 'montage');
title('Matched Features');

%% estimate transform
if size(indexPairs,1) >= 10
    tform = estgeotform2d(matchedPoints2, matchedPoints1, ...
        "affine", Confidence=99.0, MaxNumTrials=2000, MaxDistance=3);

    disp(tform.A)
else
    error('Not enough good matches to estimate transform.');
end