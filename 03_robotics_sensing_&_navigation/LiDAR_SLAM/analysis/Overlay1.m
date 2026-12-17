clc;
clear;
close all;

%% file names
files = {'center.csv', 'diag1.csv', 'diag2.csv', 'diag3.csv'};
labels = {'Center', 'Offset 1', 'Offset 2', 'Offset 3'};

%% initialize
numFiles = numel(files);
scanData = struct();

%% ---------- read and average all frames ----------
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

    %% read scan parameters from first row
    angle_min       = cell2mat(C(1,4));
    angle_increment = cell2mat(C(1,6));
    range_min       = cell2mat(C(1,9));
    range_max       = cell2mat(C(1,10));

    %% generate angle array
    angles = angle_min + (0:N-1) .* angle_increment;

    %% store all frames
    allRanges = NaN(numRows, N);

    for r = 1:numRows
        rowData = C(r,:);

        %% extract range data
        ranges = cell2mat(rowData(11 : 10+N));

        %% remove inf values
        ranges(isinf(ranges)) = NaN;

        %% remove values outside valid range
        ranges(ranges < range_min | ranges > range_max) = NaN;

        allRanges(r,:) = ranges;
    end

    %% average all frames
    meanRange = mean(allRanges, 1, 'omitnan');

    %% optional smoothing
    meanRange = smoothdata(meanRange, 'movmean', 7);

    %% save
    scanData(k).angles = angles(:)';
    scanData(k).meanRange = meanRange(:)';
    scanData(k).label = labels{k};
end

%% ---------- find reference angle from center ----------
centerRange  = scanData(1).meanRange;
centerAngles = scanData(1).angles;

validCenter = ~isnan(centerRange);

if ~any(validCenter)
    error('Center scan has no valid range data.');
end

[~, idxCenterMinLocal] = min(centerRange(validCenter));
centerValidAngles = centerAngles(validCenter);
thetaRef = centerValidAngles(idxCenterMinLocal);

fprintf('Reference angle from Center minimum range:\n');
fprintf('  thetaRef = %.12f rad (%.8f deg)\n\n', thetaRef, rad2deg(thetaRef));

%% ---------- align each curve by minimum-range direction ----------
for k = 1:numFiles
    angles = scanData(k).angles;
    meanRange = scanData(k).meanRange;

    validIdx = ~isnan(meanRange);
    anglesValid = angles(validIdx);
    rangeValid  = meanRange(validIdx);

    if isempty(rangeValid)
        scanData(k).anglesAligned = NaN(size(angles));
        scanData(k).rangeAligned  = meanRange;
        scanData(k).thetaMin      = NaN;
        scanData(k).thetaMax      = NaN;
        scanData(k).minVal        = NaN;
        scanData(k).maxVal        = NaN;
        scanData(k).shift         = NaN;
        continue;
    end

    %% minimum-range angle for this curve
    [~, idxMin] = min(rangeValid);
    thetaMinRaw = anglesValid(idxMin);

    %% shift relative to center reference
    shift = thetaMinRaw - thetaRef;
    anglesAligned = angles - shift;

    %% wrap to [0, 2*pi)
    anglesAligned = mod(anglesAligned, 2*pi);

    %% sort for plotting
    [anglesSorted, sortIdx] = sort(anglesAligned);
    rangeSorted = meanRange(sortIdx);

    %% valid sorted data
    validSorted = ~isnan(rangeSorted);
    anglesPlot = anglesSorted(validSorted);
    rangePlot  = rangeSorted(validSorted);

    %% compute min / max after sorting
    [minVal, idxMin2] = min(rangePlot, [], 'omitnan');
    [maxVal, idxMax2] = max(rangePlot, [], 'omitnan');

    thetaMinAligned = anglesPlot(idxMin2);
    thetaMaxAligned = anglesPlot(idxMax2);

    %% save
    scanData(k).anglesAligned = anglesSorted;
    scanData(k).rangeAligned  = rangeSorted;
    scanData(k).thetaMin      = thetaMinAligned;
    scanData(k).thetaMax      = thetaMaxAligned;
    scanData(k).minVal        = minVal;
    scanData(k).maxVal        = maxVal;
    scanData(k).shift         = shift;
end

%% ---------- plot ----------
figure('Color','w');
hold on;

colors = lines(numFiles);

for k = 1:numFiles

    angles = scanData(k).anglesAligned;
    ranges = scanData(k).rangeAligned;

    validIdx = ~isnan(ranges);
    anglesPlot = angles(validIdx);
    rangesPlot = ranges(validIdx);

    if isempty(rangesPlot)
        continue;
    end

    %% main curve
    plot(anglesPlot, rangesPlot, ...
        'LineWidth', 1.6, ...
        'Color', colors(k,:), ...
        'DisplayName', labels{k});

    %% find max / min
    [maxVal, idxMax] = max(rangesPlot, [], 'omitnan');
    [minVal, idxMin] = min(rangesPlot, [], 'omitnan');

    thetaMax = anglesPlot(idxMax);
    thetaMin = anglesPlot(idxMin);

    %% max marker (hide from legend)
    hMax = plot(thetaMax, maxVal, 'o', ...
        'Color', colors(k,:), ...
        'MarkerFaceColor', 'r', ...
        'MarkerSize', 6, ...
        'HandleVisibility', 'off');
    hMax.Annotation.LegendInformation.IconDisplayStyle = 'off';

    text(thetaMax, maxVal + 0.05, ...
        sprintf('%.2f', maxVal), ...
        'Color', 'r', ...
        'FontSize', 8, ...
        'HorizontalAlignment', 'center', ...
        'HandleVisibility', 'off');

    %% min marker (hide from legend)
    hMin = plot(thetaMin, minVal, 'o', ...
        'Color', colors(k,:), ...
        'MarkerFaceColor', 'b', ...
        'MarkerSize', 6, ...
        'HandleVisibility', 'off');
    hMin.Annotation.LegendInformation.IconDisplayStyle = 'off';

    text(thetaMin, minVal - 0.08, ...
        sprintf('%.2f', minVal), ...
        'Color', 'b', ...
        'FontSize', 8, ...
        'HorizontalAlignment', 'center', ...
        'HandleVisibility', 'off');

    %% high-precision print to Command Window
    fprintf('%s:\n', labels{k});
    fprintf('  shift    = %.12f rad (%.8f deg)\n', ...
        scanData(k).shift, rad2deg(scanData(k).shift));
    fprintf('  min range = %.12f m at theta = %.12f rad (%.8f deg)\n', ...
        minVal, thetaMin, rad2deg(thetaMin));
    fprintf('  max range = %.12f m at theta = %.12f rad (%.8f deg)\n\n', ...
        maxVal, thetaMax, rad2deg(thetaMax));

end

xlabel('Aligned Angle (rad)');
ylabel('Range (m)');
title('Minimum-Range Aligned Overlay');

legend('show', 'Location', 'best');

grid on;
xlim([0 2*pi]);
set(gca, 'FontSize', 11);
box on;