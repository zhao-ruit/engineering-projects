clc; clear; close all;

%% Folder of images (50% overlap)
imageDir = fullfile(fileparts(mfilename('fullpath')), 'Before_calibration', 'Third_mosaic_50');
imds = imageDatastore(imageDir);

%% Harris settings
N = 400;
tileSize = [4 4];
threshValue = 500;
margin = 15;

%% Read first image
I = readimage(imds, 1);

if ndims(I) == 3
    grayImage = rgb2gray(I);
else
    grayImage = I;
end

grayImage = double(grayImage);

[y, x, ~] = harris(grayImage, N, 'tile', tileSize, 'thresh', threshValue);

valid = x > margin & x < size(grayImage,2)-margin & ...
        y > margin & y < size(grayImage,1)-margin;

x = x(valid);
y = y(valid);

points = cornerPoints([x y]);
[features, points] = extractFeatures(uint8(grayImage), points);

%% Initialize transforms
numImages = numel(imds.Files);
tforms(numImages) = affinetform2d;
imageSize = zeros(numImages, 2);
imageSize(1,:) = size(grayImage);

%% Estimate transforms
for n = 2:numImages
    pointsPrevious = points;
    featuresPrevious = features;

    I = readimage(imds, n);

    if ndims(I) == 3
        grayImage = rgb2gray(I);
    else
        grayImage = I;
    end

    grayImage = double(grayImage);
    imageSize(n,:) = size(grayImage);

    [y, x, ~] = harris(grayImage, N, 'tile', tileSize, 'thresh', threshValue);

    valid = x > margin & x < size(grayImage,2)-margin & ...
            y > margin & y < size(grayImage,1)-margin;

    x = x(valid);
    y = y(valid);

    points = cornerPoints([x y]);
    [features, points] = extractFeatures(uint8(grayImage), points);

    %% Match features
    indexPairs = matchFeatures(features, featuresPrevious, ...
        'MatchThreshold', 10, ...
        'MaxRatio', 0.6, ...
        'Unique', true);

    fprintf('Image %d vs %d: %d matches\n', n-1, n, size(indexPairs,1));

    if size(indexPairs,1) < 12
        warning('Low matches, using previous transform.');
        tforms(n) = tforms(n-1);
        continue;
    end

    matchedPoints = points(indexPairs(:,1), :);
    matchedPointsPrev = pointsPrevious(indexPairs(:,2), :);

    %% Estimate transform
    try
        tempTform = estgeotform2d(matchedPoints, matchedPointsPrev, ...
            "affine", Confidence=99.0, MaxNumTrials=3000, MaxDistance=3);

        A = tempTform.A;

        if any(~isfinite(A(:))) || rcond(A) < 1e-10
            warning('Bad transform, using previous transform.');
            tforms(n) = tforms(n-1);
        else
            tempTform.A = tforms(n-1).A * tempTform.A;
            tforms(n) = tempTform;
        end

    catch
        warning('Transform failed, using previous transform.');
        tforms(n) = tforms(n-1);
    end
end

%% Output limits
xlim = zeros(numImages,2);
ylim = zeros(numImages,2);

for i = 1:numImages
    [xlim(i,:), ylim(i,:)] = outputLimits(tforms(i), [1 imageSize(i,2)], [1 imageSize(i,1)]);
end

%% Choose center image
avgXLim = mean(xlim, 2);
[~, idx] = sort(avgXLim);
centerIdx = floor((numImages + 1) / 2);
centerImageIdx = idx(centerIdx);

Tinv = invert(tforms(centerImageIdx));

for i = 1:numImages
    tforms(i).A = Tinv.A * tforms(i).A;
end

%% Recompute output limits
for i = 1:numImages
    [xlim(i,:), ylim(i,:)] = outputLimits(tforms(i), [1 imageSize(i,2)], [1 imageSize(i,1)]);
end

%% Panorama size
xMin = min([1; xlim(:)]);
xMax = max([imageSize(:,2); xlim(:)]);
yMin = min([1; ylim(:)]);
yMax = max([imageSize(:,1); ylim(:)]);

width = round(xMax - xMin);
height = round(yMax - yMin);

panoramaView = imref2d([height width], [xMin xMax], [yMin yMax]);

%% Initialize panorama
firstImage = readimage(imds, 1);
panorama = zeros([height width 3], 'like', firstImage);

%% Warp and blend
for i = 1:numImages
    I = readimage(imds, i);

    try
        warped = imwarp(I, tforms(i), 'OutputView', panoramaView);
        mask = imwarp(true(size(I,1), size(I,2)), tforms(i), 'OutputView', panoramaView);
        panorama = imblend(warped, panorama, mask);
    catch
        warning('Skipping image %d during blending.', i);
    end
end

%% Show result
figure;
imshow(panorama);
title('Final Mosaic (50% overlap)');