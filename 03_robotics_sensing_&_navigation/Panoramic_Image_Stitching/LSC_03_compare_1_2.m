clc; clear; close all;

%% load images
imageDir = fullfile(fileparts(mfilename('fullpath')), 'Before_calibration', 'LSC_mosaic');
imds = imageDatastore(imageDir);

pairs = [1 2; 2 3; 3 4];   % early pairs + one good pair for reference

for k = 1:size(pairs,1)
    a = pairs(k,1);
    b = pairs(k,2);

    I1 = readimage(imds,a);
    I2 = readimage(imds,b);

    gray1 = im2gray(I1);
    gray2 = im2gray(I2);

    %% Harris (simple)
    [y1,x1] = harris(double(gray1),300,'tile',[4 4],'thresh',300);
    [y2,x2] = harris(double(gray2),300,'tile',[4 4],'thresh',300);

    points1 = cornerPoints([x1 y1]);
    points2 = cornerPoints([x2 y2]);

    [features1,points1] = extractFeatures(gray1,points1);
    [features2,points2] = extractFeatures(gray2,points2);

    %% match
    indexPairs = matchFeatures(features2,features1);

    fprintf('Image %d vs %d matches: %d\n', a, b, size(indexPairs,1));

    matchedPoints2 = points2(indexPairs(:,1),:);
    matchedPoints1 = points1(indexPairs(:,2),:);

    figure;
    showMatchedFeatures(I2,I1,matchedPoints2,matchedPoints1,'montage');
    title(['Image ',num2str(a),' vs ',num2str(b), ...
           '  Matches = ',num2str(size(indexPairs,1))]);
end