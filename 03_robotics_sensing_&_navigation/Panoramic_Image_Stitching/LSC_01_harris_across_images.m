clc; clear; close all;

%% Folder of LSC images
imageDir = fullfile(fileparts(mfilename('fullpath')), 'Before_calibration', 'LSC_mosaic');
imds = imageDatastore(imageDir);

%% Harris settings
N = 400;
tileSize = [4 4];
threshValue = 500;
margin = 10;

%% Run Harris corner detection on each image
numImages = numel(imds.Files);

for k = 1:numImages
    I = readimage(imds, k);

    % Convert to grayscale
    if ndims(I) == 3
        grayImage = rgb2gray(I);
    else
        grayImage = I;
    end

    grayImage = double(grayImage);

    % Detect Harris corners
    [y, x, m] = harris(grayImage, N, 'tile', tileSize, 'thresh', threshValue);

    % Remove weak border points
    valid = x > margin & x < size(grayImage,2)-margin & ...
            y > margin & y < size(grayImage,1)-margin;

    x = x(valid);
    y = y(valid);

    % Show result
    figure;
    imshow(uint8(grayImage));
    hold on;
    plot(x, y, 'r+', 'MarkerSize', 6, 'LineWidth', 1);
    hold off;

    title(['LSC Image ', num2str(k), ' Harris Corners']);
end