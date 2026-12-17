clc;
clear;
close all;

%% file names
files = {'center.csv', 'diag1.csv', 'diag2.csv', 'diag3.csv'};
labels = {'Center', 'Offset 1', 'Offset 2', 'Offset 3'};

%% figure
figure('Color', 'w', 'Position', [80 60 1100 900]);

% 2x2 layout
axPos = {
    [0.08 0.54 0.36 0.34],   % top-left
    [0.56 0.54 0.36 0.34],   % top-right
    [0.08 0.10 0.36 0.34],   % bottom-left
    [0.56 0.10 0.36 0.34]    % bottom-right
};

fitCount = 6;

%% ---------- first pass: read data + compute alignment + store ----------
allAngles = cell(1,4);
allRanges = cell(1,4);
globalRMax = 0;

for k = 1:4

    %% read raw lines
    lines = readlines(files{k});
    lines = lines(strlength(strtrim(lines)) > 0);

    if isempty(lines)
        warning('%s is empty.', files{k});
        continue;
    end

    %% use first frame only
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

    %% estimate number of points
    totalCols = numel(parts);
    N = floor((totalCols - 10) / 2);

    if N <= 0
        warning('%s has invalid N.', files{k});
        continue;
    end

    %% extract ranges
    rangeEnd = min(10 + N, totalCols);
    ranges = str2double(parts(11:rangeEnd));

    numRange = numel(ranges);
    if numRange <= 1
        warning('%s has too few range points.', files{k});
        continue;
    end

    %% build angle array
    angles = angle_min + (0:numRange-1) .* angle_increment;

    %% row vectors
    ranges = ranges(:)';
    angles = angles(:)';

    %% clean invalid data
    ranges(isinf(ranges)) = NaN;
    ranges(ranges < range_min | ranges > range_max) = NaN;

    validIdx = ~isnan(ranges) & ~isnan(angles);
    if sum(validIdx) < 10
        warning('%s has too few valid points.', files{k});
        continue;
    end

    anglesValid = angles(validIdx);
    rangesValid = ranges(validIdx);

    %% light smoothing
    rangesValid = smoothdata(rangesValid, 'movmean', 3);

    %% convert to Cartesian only for alignment estimation
    x = rangesValid .* cos(anglesValid);
    y = rangesValid .* sin(anglesValid);

    %% ===== bisector-based alignment =====
    try
        hullIdx = convhull(x, y);
        hullIdx(end) = [];

        xh = x(hullIdx);
        yh = y(hullIdx);
        nHull = numel(xh);

        [~, idxLL] = min(xh + yh);
        pCorner = [xh(idxLL), yh(idxLL)];

        idxForward  = mod((idxLL-1 : idxLL-1+fitCount), nHull) + 1;
        idxBackward = mod((idxLL-1 : -1 : idxLL-1-fitCount), nHull) + 1;

        ptsF = [xh(idxForward)',  yh(idxForward)'];
        ptsB = [xh(idxBackward)', yh(idxBackward)'];

        vF = localFitDirection(ptsF);
        vB = localFitDirection(ptsB);

        if dot(vF, ptsF(end,:) - pCorner) < 0
            vF = -vF;
        end
        if dot(vB, ptsB(end,:) - pCorner) < 0
            vB = -vB;
        end

        uF = vF / norm(vF);
        uB = vB / norm(vB);
        bis = uF + uB;

        if norm(bis) < 1e-6
            bis = [1, 1];
        end

        thetaBis = atan2(bis(2), bis(1));

        % rotate bisector to 45 degrees
        targetAngle = pi/4;
        alpha = targetAngle - thetaBis;

        anglesAligned = anglesValid + alpha;

    catch ME
        warning('%s alignment failed: %s', files{k}, ME.message);
        anglesAligned = anglesValid;
    end

    %% wrap angle to [0, 2*pi)
    anglesAligned = mod(anglesAligned, 2*pi);

    %% store
    allAngles{k} = anglesAligned;
    allRanges{k} = rangesValid;

    globalRMax = max(globalRMax, max(rangesValid));

    fprintf('%s: valid=%d\n', files{k}, numel(rangesValid));
end

%% unify radial limit
globalRMax = ceil((globalRMax + 0.1) * 10) / 10;

%% ---------- second pass: plot ----------
for k = 1:4

    if isempty(allAngles{k}) || isempty(allRanges{k})
        continue;
    end

    ax = polaraxes('Position', axPos{k});
    hold(ax, 'on');

    anglesPlot = allAngles{k};
    rangesPlot = allRanges{k};

    % sort by angle for cleaner polar curve
    [anglesPlot, sortIdx] = sort(anglesPlot);
    rangesPlot = rangesPlot(sortIdx);

    % line
    polarplot(ax, anglesPlot, rangesPlot, '-', ...
        'Color', [0.6 0.75 0.9], ...
        'LineWidth', 0.6);

    % hollow markers
    polarplot(ax, anglesPlot, rangesPlot, '.', ...
        'Color', [0 0.4470 0.7410], ...
        'MarkerSize', 3, ...
        'MarkerFaceColor', 'none', ...
        'LineWidth', 0.5);

    title(ax, labels{k}, 'FontWeight', 'bold', 'FontSize', 14);

    % same size for all
    ax.RLim = [0 globalRMax];
    ax.RTick = 0.5:0.5:globalRMax;

    % axis appearance
    ax.ThetaZeroLocation = 'right';
    ax.ThetaDir = 'counterclockwise';
    ax.FontSize = 10;
    ax.GridAlpha = 0.22;
    ax.MinorGridAlpha = 0.12;

end

annotation('textbox', [0.22 0.93 0.56 0.05], ...
    'String', 'Polar LiDAR Measurements at Four Positions (Bisector-Aligned)', ...
    'EdgeColor', 'none', ...
    'HorizontalAlignment', 'center', ...
    'FontWeight', 'bold', ...
    'FontSize', 18);

%% ===== helper =====
function v = localFitDirection(pts)
    c = mean(pts, 1);
    A = pts - c;
    C = A' * A;
    [V, D] = eig(C);
    [~, idx] = max(diag(D));
    v = V(:, idx)';
end