clc;
clear;
close all;

%% file names
files = {'center.csv', 'diag1.csv', 'diag2.csv', 'diag3.csv'};
labels = {'Center', 'Offset 1', 'Offset 2', 'Offset 3'};

numFiles = numel(files);
scanData = struct();

%% ---------- parse first frame ----------
for k = 1:numFiles

    lines = readlines(files{k});
    lines = lines(strlength(strtrim(lines)) > 0);

    if isempty(lines)
        warning('%s is empty.', files{k});
        continue;
    end

    parts = split(lines(1), ',');
    parts = strtrim(parts);

    if numel(parts) < 20
        warning('%s first frame is too short.', files{k});
        continue;
    end

    %% scan parameters
    angle_min       = str2double(parts(4));
    angle_increment = str2double(parts(6));
    range_min       = str2double(parts(9));
    range_max       = str2double(parts(10));

    totalCols = numel(parts);
    N = floor((totalCols - 10) / 2);

    if N <= 0
        warning('%s has invalid N.', files{k});
        continue;
    end

    %% split ranges and intensities
    rangeStart = 11;
    rangeEnd   = min(10 + N, totalCols);

    intensityStart = 11 + N;
    intensityEnd   = min(10 + 2*N, totalCols);

    ranges = str2double(parts(rangeStart:rangeEnd));
    intensities = str2double(parts(intensityStart:intensityEnd));

    ranges = ranges(:)';
    intensities = intensities(:)';

    %% keep matched length
    L = min(numel(ranges), numel(intensities));
    if L <= 20
        warning('%s has too few matched samples.', files{k});
        continue;
    end

    ranges = ranges(1:L);
    intensities = intensities(1:L);
    angles = angle_min + (0:L-1) .* angle_increment;

    %% clean
    ranges(isinf(ranges)) = NaN;
    ranges(ranges < range_min | ranges > range_max) = NaN;
    intensities(~isfinite(intensities)) = NaN;

    validIdx = ~isnan(ranges) & ~isnan(intensities);

    if sum(validIdx) < 20
        warning('%s has too few valid points.', files{k});
        continue;
    end

    ranges = ranges(validIdx);
    intensities = intensities(validIdx);
    angles = angles(validIdx);

    %% store raw polar data
    scanData(k).label = labels{k};
    scanData(k).anglesRaw = angles(:);
    scanData(k).rangesRaw = ranges(:);
    scanData(k).intensity = intensities(:);

    %% polar -> Cartesian only for alignment estimation
    x = ranges .* cos(angles);
    y = ranges .* sin(angles);

    scanData(k).xRaw = x(:);
    scanData(k).yRaw = y(:);

    fprintf('%s: valid points = %d\n', files{k}, numel(x));
end

%% ---------- align using two fitted walls + bisector = 45 deg ----------
globalRMax = 0;
allIntensity = [];

for k = 1:numFiles

    if ~isfield(scanData(k), 'xRaw')
        continue;
    end

    x = scanData(k).xRaw;
    y = scanData(k).yRaw;
    I = scanData(k).intensity;
    angles = scanData(k).anglesRaw;
    ranges = scanData(k).rangesRaw;

    %% candidate points for left wall and bottom wall
    xThresh = prctile(x, 18);   % left-side points
    yThresh = prctile(y, 18);   % bottom-side points

    leftIdx = x <= xThresh;
    bottomIdx = y <= yThresh;

    xLeft = x(leftIdx);
    yLeft = y(leftIdx);

    xBottom = x(bottomIdx);
    yBottom = y(bottomIdx);

    if numel(xLeft) < 10 || numel(xBottom) < 10
        warning('%s: too few wall points, skip alignment.', scanData(k).label);
        rotAngle = 0;
    else
        %% fit left wall direction using PCA
        leftPts = [xLeft, yLeft];
        leftMean = mean(leftPts, 1);
        leftCentered = leftPts - leftMean;
        [~, ~, Vleft] = svd(leftCentered, 'econ');
        dirLeft = Vleft(:,1);
        thetaLeft = atan2(dirLeft(2), dirLeft(1));

        %% fit bottom wall direction using PCA
        bottomPts = [xBottom, yBottom];
        bottomMean = mean(bottomPts, 1);
        bottomCentered = bottomPts - bottomMean;
        [~, ~, Vbottom] = svd(bottomCentered, 'econ');
        dirBottom = Vbottom(:,1);
        thetaBottom = atan2(dirBottom(2), dirBottom(1));

        %% normalize line angles into [0, pi)
        thetaLeft = mod(thetaLeft, pi);
        thetaBottom = mod(thetaBottom, pi);

        %% make bottom angle close to horizontal
        if thetaBottom > pi/2
            thetaBottom = thetaBottom - pi;
        end

        %% make left angle close to vertical
        if thetaLeft < 0
            thetaLeft = thetaLeft + pi;
        end
        if thetaLeft < pi/4
            thetaLeft = thetaLeft + pi/2;
        elseif thetaLeft > 3*pi/4
            thetaLeft = thetaLeft - pi/2;
        end

        %% enforce ordering
        if thetaLeft < thetaBottom
            tmp = thetaLeft;
            thetaLeft = thetaBottom;
            thetaBottom = tmp;
        end

        %% bisector of bottom wall and left wall
        thetaBisector = (thetaBottom + thetaLeft) / 2;

        %% rotate so bisector becomes 45 degrees
        targetBisector = pi/4;
        rotAngle = targetBisector - thetaBisector;

        scanData(k).thetaLeft = thetaLeft;
        scanData(k).thetaBottom = thetaBottom;
        scanData(k).thetaBisector = thetaBisector;
    end

    %% apply same angular alignment directly in polar coordinates
    anglesAligned = mod(angles + rotAngle, 2*pi);

    scanData(k).anglesAligned = anglesAligned;
    scanData(k).rangesAligned = ranges;
    scanData(k).rotAngle = rotAngle;

    globalRMax = max(globalRMax, max(ranges));
    allIntensity = [allIntensity; I];
end

%% global settings
globalRMax = ceil((globalRMax + 0.1) * 10) / 10;
cmin = min(allIntensity);
cmax = max(allIntensity);

%% ---------- plot ----------
figure('Color', 'w', 'Position', [80 60 1200 900]);

axPos = {
    [0.07 0.55 0.36 0.30]   % top-left
    [0.53 0.55 0.36 0.30]   % top-right
    [0.07 0.13 0.36 0.30]   % bottom-left
    [0.53 0.13 0.36 0.30]   % bottom-right
};

for k = 1:numFiles

    ax = polaraxes('Position', axPos{k});
    hold(ax, 'on');

    if ~isfield(scanData(k), 'anglesAligned')
        title(ax, labels{k}, 'FontWeight', 'bold', 'FontSize', 13);
        continue;
    end

    anglesPlot = scanData(k).anglesAligned;
    rangesPlot = scanData(k).rangesAligned;
    intensityPlot = scanData(k).intensity;

    %% sort by angle for cleaner plotting
    [anglesPlot, sortIdx] = sort(anglesPlot);
    rangesPlot = rangesPlot(sortIdx);
    intensityPlot = intensityPlot(sortIdx);

    %% break line near 0/360 wrap to avoid ugly cross-connection
    angleDiff = diff(anglesPlot);
    breakIdx = find(angleDiff > pi, 1);

    if ~isempty(breakIdx)
        idx1 = 1:breakIdx;
        idx2 = breakIdx+1:numel(anglesPlot);

        polarplot(ax, anglesPlot(idx1), rangesPlot(idx1), '-', ...
            'Color', [0.65 0.78 0.90], 'LineWidth', 0.6);
        polarplot(ax, anglesPlot(idx2), rangesPlot(idx2), '-', ...
            'Color', [0.65 0.78 0.90], 'LineWidth', 0.6);
    else
        polarplot(ax, anglesPlot, rangesPlot, '-', ...
            'Color', [0.65 0.78 0.90], 'LineWidth', 0.6);
    end

    %% colored points by intensity
    polarscatter(ax, anglesPlot, rangesPlot, 10, intensityPlot, ...
        'filled', 'MarkerFaceAlpha', 0.95);

    title(ax, labels{k}, 'FontWeight', 'bold', 'FontSize', 14);

    %% unified appearance
    ax.RLim = [0 globalRMax];
    ax.RTick = 0.5:0.5:globalRMax;
    ax.ThetaZeroLocation = 'right';
    ax.ThetaDir = 'counterclockwise';
    ax.FontSize = 10;
    ax.GridAlpha = 0.20;
    ax.MinorGridAlpha = 0.10;
    ax.LineWidth = 0.8;
    ax.ThetaAxis.FontWeight = 'normal';
    ax.RAxis.FontWeight = 'normal';

    colormap(ax, turbo);
    clim(ax, [cmin cmax]);
end

cb = colorbar;
cb.Position = [0.91 0.18 0.016 0.64];
cb.Label.String = 'Intensity';
cb.FontSize = 11;

annotation('textbox', [0.24 0.92 0.52 0.05], ...
    'String', 'Polar Intensity Maps at Four Positions', ...
    'EdgeColor', 'none', ...
    'HorizontalAlignment', 'center', ...
    'FontWeight', 'bold', ...
    'FontSize', 18);