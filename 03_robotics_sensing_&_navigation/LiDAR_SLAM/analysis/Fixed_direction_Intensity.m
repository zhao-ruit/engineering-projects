clc;
clear;
close all;

%% file names
files = {'center.csv', 'diag1.csv', 'diag2.csv', 'diag3.csv'};
labels = {'Center', 'Diag1', 'Diag2', 'Diag3'};

%% selected angles (rad)
targetAngles = [0.3, 2.5, 4.8];
angleLabels = {'Peak1', 'LowVar', 'Peak2'};

numFiles = numel(files);
numAngles = numel(targetAngles);

intensityMatrix = zeros(numFiles, numAngles);

for k = 1:numFiles
    %% read csv
    T = readtable(files{k}, 'ReadVariableNames', false, 'Delimiter', ',');
    C = table2cell(T);

    numRows = size(C,1);
    numCols = size(C,2);

    %% number of scan points
    N = (numCols - 10) / 2;

    %% parameters
    angle_min       = cell2mat(C(1,4));
    angle_increment = cell2mat(C(1,6));

    angles = angle_min + (0:N-1) .* angle_increment;

    %% store all frames
    allIntensity = NaN(numRows, N);

    for r = 1:numRows
        rowData = C(r,:);

        intensities = cell2mat(rowData(11+N : 10+2*N));
        intensities(~isfinite(intensities)) = NaN;

        allIntensity(r,:) = intensities;
    end

    %% average
    meanIntensity = mean(allIntensity, 1, 'omitnan');

    %% extract selected angles
    for i = 1:numAngles
        [~, idx] = min(abs(angles - targetAngles(i)));
        intensityMatrix(k,i) = meanIntensity(idx);
    end
end

%% ---------- plot ----------
figure;

bar(intensityMatrix');

xticks(1:numAngles);
xticklabels(angleLabels);

ylabel('Intensity');
title('Fixed-Direction Intensity Comparison');

legend(labels, 'Location', 'northwest');
grid on;