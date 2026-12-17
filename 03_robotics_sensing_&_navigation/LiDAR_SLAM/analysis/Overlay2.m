clc;
clear;
close all;

%% file names
files = {'center.csv', 'diag1.csv', 'diag2.csv', 'diag3.csv'};
labels = {'Center', 'Offset 1', 'Offset 2', 'Offset 3'};

%% initialize
numFiles = numel(files);
scanData = struct();

for k = 1:numFiles
    %% read csv
    T = readtable(files{k}, 'ReadVariableNames', false, 'Delimiter', ',');
    C = table2cell(T);

    numRows = size(C, 1);
    numCols = size(C, 2);

    %% determine number of scan points
    N = (numCols - 10) / 2;
    if mod(N,1) ~= 0
        error('CSV structure in %s does not match expected format.', files{k});
    end

    %% read scan parameters
    angle_min       = cell2mat(C(1,4));
    angle_increment = cell2mat(C(1,6));

    %% generate angle array
    angles = angle_min + (0:N-1) .* angle_increment;

    %% store all frames
    allIntensity = NaN(numRows, N);

    for r = 1:numRows
        rowData = C(r,:);

        %% extract intensity data
        intensities = cell2mat(rowData(11+N : 10+2*N));

        %% clean
        intensities(~isfinite(intensities)) = NaN;

        allIntensity(r,:) = intensities;
    end

    %% average all frames
    meanIntensity = mean(allIntensity, 1, 'omitnan');

    %% smoothing
    meanIntensity = smoothdata(meanIntensity, 'movmean', 7);

    %% save
    scanData(k).angles = angles(:)';
    scanData(k).meanIntensity = meanIntensity(:)';
    scanData(k).label = labels{k};
end

%% ---------- plot overlay ----------
figure('Color','w');
hold on;

colors = lines(numFiles);

for k = 1:numFiles

    angles = scanData(k).angles;
    intensity = scanData(k).meanIntensity;

    validIdx = ~isnan(intensity);
    anglesPlot = angles(validIdx);
    intensityPlot = intensity(validIdx);

    if isempty(intensityPlot)
        continue;
    end

    %% main curve
    plot(anglesPlot, intensityPlot, ...
        'LineWidth', 1.6, ...
        'Color', colors(k,:), ...
        'DisplayName', labels{k});

    %% ===== find max/min =====
    [maxVal, idxMax] = max(intensityPlot, [], 'omitnan');
    [minVal, idxMin] = min(intensityPlot, [], 'omitnan');

    thetaMax = anglesPlot(idxMax);
    thetaMin = anglesPlot(idxMin);

    %% ===== max marker (hide from legend) =====
    hMax = plot(thetaMax, maxVal, 'o', ...
        'Color', colors(k,:), ...
        'MarkerFaceColor', 'r', ...
        'MarkerSize', 6, ...
        'HandleVisibility', 'off');
    hMax.Annotation.LegendInformation.IconDisplayStyle = 'off';

    text(thetaMax, maxVal + 0.6, ...
        sprintf('%.2f', maxVal), ...
        'Color', 'r', ...
        'FontSize', 8, ...
        'HorizontalAlignment', 'center', ...
        'HandleVisibility', 'off');

    %% ===== min marker =====
    hMin = plot(thetaMin, minVal, 'o', ...
        'Color', colors(k,:), ...
        'MarkerFaceColor', 'b', ...
        'MarkerSize', 6, ...
        'HandleVisibility', 'off');
    hMin.Annotation.LegendInformation.IconDisplayStyle = 'off';

    text(thetaMin, minVal - 0.8, ...
        sprintf('%.2f', minVal), ...
        'Color', 'b', ...
        'FontSize', 8, ...
        'HorizontalAlignment', 'center', ...
        'HandleVisibility', 'off');

    %% ===== print high precision =====
    fprintf('%s:\n', labels{k});
    fprintf('  min intensity = %.12f at theta = %.12f rad (%.8f deg)\n', ...
        minVal, thetaMin, rad2deg(thetaMin));
    fprintf('  max intensity = %.12f at theta = %.12f rad (%.8f deg)\n\n', ...
        maxVal, thetaMax, rad2deg(thetaMax));

end

xlabel('Angle (rad)');
ylabel('Intensity');
title('Intensity–Angle Overlay');

legend('show','Location','best');

grid on;
xlim([0 2*pi]);

set(gca,'FontSize',11);
box on;