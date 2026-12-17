function selected = kinetostatic_spring(makePlot)
% Evaluate the fixed S5 Joint A spring and plot the kinetostatic results.
arguments
    makePlot (1,1) logical = true
end

p = parameters();
kin = kinematic_analysis(false);
Fa = 10; % N per carriage
theta = linspace(p.theta1_init,p.theta1_min,401).';
minRatio = 1e-3;
scale = diag([1 1/p.l1]);
rateD = zeros(size(theta));
spread = zeros(size(theta));
response = nan(numel(theta),4);
for i = 1:numel(theta)
    j = kin.jacobian(kin.fk(theta(i),0,p),p);
    rateD(i) = j.gammaRate-j.betaRate;
    [matrix,ratio,spread(i)] = stat_force_map(j,scale);
    if ratio >= minRatio
        forces = matrix\(scale*[-Fa 0;0 1]);
        response(i,:) = forces(:).';
    end
end
usable = all(isfinite(response),2);
nUsable = nnz(usable);
increment = theta-theta(1);
generalizedTorque = @(k,preload) preload-increment*k; % Joint A has r_s = 1.

% Exact S5 geometry and preload recovered from the previous design.
% The stress limit is a preliminary bending screen.
limits = struct('E',207000,'ID',4,'OD',12,'length',20,'stress',1200, ...
    'deflection',deg2rad(270),'diametralClearance',.15,'axialClearance',.20);
selected = spring_physical_check(1.20,10.60,14.75,14.50,.145,-min(increment),limits);
baseK = .04;
basePreload = .1516;
baseCount = spring_coverage(generalizedTorque(baseK,basePreload),response);
Q = generalizedTorque(selected.k,selected.preload);
[count,force] = spring_coverage(Q,response);
assert(selected.feasible && all(Q > 0) && nUsable == 400 && baseCount == 339 && count == 332, ...
    'S5 physical or numerical regression failed.');
selected.site = "A";
selected.material = "ASTM A228 music wire";
selected.springsPerFinger = 1;
selected.validPoses = count;
selected.usablePoses = nUsable;
selected.sampledPoses = numel(theta);
selected.coverage = count/nUsable;
selected.coverageAll = count/numel(theta);
selected.preloadAngle = selected.preload/selected.k;
selected.envelope = [limits.OD limits.length];
selected.minimumInstallation = [selected.freeOD+limits.diametralClearance ...
    selected.loadedLength+limits.axialClearance];
selected.stressMargin = limits.stress-selected.stress;
fprintf(['S5: one ASTM A228 music-wire torsion spring per finger at Joint A.\n' ...
    'Wire %.2f mm, mean diameter %.2f mm, free ID/OD %.2f/%.2f mm, minimum loaded ID %.2f mm.\n' ...
    'Body/active turns %.2f/%.2f, free/maximum loaded length %.2f/%.2f mm.\n' ...
    'Stiffness %.5f N m/rad, preload %.3f N m at %.2f deg, maximum deflection %.2f deg.\n' ...
    'Peak bending stress %.1f MPa, with %.1f MPa margin to the preliminary screen.\n' ...
    'Coverage %d/%d (%.2f%% usable), %d/%d (%.2f%% sampled).\n' ...
    'CAD envelope %.2f x %.2f mm OD x axial, estimated minimum with clearance %.2f x %.2f mm.\n'], ...
    selected.d,selected.D,selected.freeID,selected.freeOD,selected.loadedID,selected.Nb,selected.Na, ...
    selected.freeLength,selected.loadedLength,selected.k,selected.preload,rad2deg(selected.preloadAngle), ...
    rad2deg(selected.deflection),selected.stress,selected.stressMargin,count,nUsable, ...
    100*selected.coverage,count,numel(theta),100*selected.coverageAll, ...
    selected.envelope,selected.minimumInstallation);

if makePlot
    rankLoss = stat_crossings(theta,spread,@(angle) stat_marker(angle,kin,p,scale,2));
    stat_plot(theta,rateD,rankLoss,force,Fa,p,kin,scale,minRatio, ...
        generalizedTorque,response,selected,limits,baseK,basePreload);
end
end

function [matrix,ratio,spread] = stat_force_map(j,scale)
matrix = scale*j.Jn.';
sigma = svd(matrix);
ratio = sigma(2)/sigma(1);
boundary = j.Jn(:,2)./(-j.Jn(:,1));
spread = diff(boundary);
end

function value = stat_marker(angle,kin,p,scale,marker)
j = kin.jacobian(kin.fk(angle,0,p),p);
[~,ratio,spread] = stat_force_map(j,scale);
values = [ratio spread];
value = values(marker);
end

function roots = stat_crossings(theta,values,evaluate)
roots = theta(values == 0).';
for i = find(values(1:end-1).*values(2:end) < 0).'
    roots(end+1) = fzero(evaluate,sort(theta(i:i+1))); %#ok<AGROW>
end
end


function [count,force] = spring_coverage(Q,response)
force1 = response(:,1)+response(:,3).*Q;
force2 = response(:,2)+response(:,4).*Q;
valid = force1 > 1e-9 & force2 > 1e-9;
count = sum(valid,1).';
if nargout > 1
    force = [force1 force2];
    force(~valid,:) = NaN;
end
end

function s = spring_physical_check(d,D,Na,Nb,preload,travel,b)
C = D./d;
Ki = (4*C.^2-C-1)./(4*C.*(C-1));
k = b.E*d.^4./(64*D.*Na)/1000;
peak = preload+k*travel;
deflection = peak./k;
turns = deflection/(2*pi);
% Close-wound body approximation. Apply total winding to the body for
% clearance screening, conservatively ignoring the angular share in the legs.
% Reference: NSWC Handbook of Reliability Prediction Procedures, sec. 4.3.
freeID = D-d;
freeOD = D+d;
freeLength = d.*(Nb+1);
maxLoadedOD = D.*Nb./(Nb+preload./(2*pi*k))+d;
loadedID = D.*Nb./(Nb+turns)-d;
loadedLength = freeLength+d.*turns;
stress = Ki.*32.*peak*1000./(pi*d.^3);
feasible = C >= 4 & C <= 12 & preload > 0 ...
    & loadedID >= b.ID+b.diametralClearance & freeOD <= b.OD-b.diametralClearance ...
    & loadedLength <= b.length-b.axialClearance ...
    & stress <= b.stress & deflection <= b.deflection;
s = struct('d',d,'D',D,'Na',Na,'Nb',Nb,'k',k,'preload',preload,'peak',peak, ...
    'deflection',deflection,'freeID',freeID,'freeOD',freeOD,'freeLength',freeLength, ...
    'loadedID',loadedID,'loadedLength',loadedLength,'maxLoadedOD',maxLoadedOD, ...
    'stress',stress, ...
    'feasible',feasible);
end


function stat_plot(theta,rateD,rankLoss,force,Fa,p,kin,scale,minRatio, ...
        generalizedTorque,response,selected,limits,baseK,basePreload)
fig = figure('Color','w','Units','centimeters','Position',[2 2 30 16]);
layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
colors = [.12 .34 .63; .24 .30 .40];
styles = {'-','-.'};
sites = ["A","D"];
rate = [ones(size(theta)) rateD];
angleDeg = rad2deg(theta);

rateAx = nexttile(layout,1);
hold(rateAx,'on');
yline(rateAx,0,':','Color',[.5 .5 .5],'HandleVisibility','off');
for site = 1:numel(sites)
    plot(rateAx,angleDeg,rate(:,site),styles{site},'Color',colors(site,:), ...
        'LineWidth',2,'DisplayName',"Joint "+sites(site));
end
ylabel(rateAx,'d\theta_s/d\theta_1');
title(rateAx,'(a) Spring transmission');
legend(rateAx,'Location','northwest','FontSize',10,'Box','off');
ylim(rateAx,[-1.05 1.15]);

ax = nexttile(layout,3);
hold(ax,'on');
forceTop = 1.08*max([1;force(:)],[],'omitnan');
usable = all(isfinite(response),2);
for root = rankLoss
    cutoff = @(angle) stat_marker(angle,kin,p,scale,1)-minRatio;
    edges = rad2deg([fzero(cutoff,[max(theta(usable & theta < root)) root]), ...
        fzero(cutoff,[root min(theta(usable & theta > root))])]);
    patch(ax,edges([1 2 2 1]),[0 0 forceTop forceTop],[.78 .80 .83], ...
        'EdgeColor','none','FaceAlpha',.65,'HandleVisibility','off');
    xline(ax,rad2deg(root),':','Rank loss','Color',[.35 .35 .35], ...
        'LineWidth',1.4,'LabelVerticalAlignment','middle','HandleVisibility','off');
end
plot(ax,angleDeg,force(:,1),'-','Color',colors(1,:),'LineWidth',2,'DisplayName','Proximal');
plot(ax,angleDeg,force(:,2),'--','Color',colors(2,:),'LineWidth',2,'DisplayName','Distal');
ylim(ax,[0 forceTop]);
title(ax,sprintf('(b) S5 Joint A: F_a = %.0f N',Fa));
ylabel(ax,'Pad normal force (N)');
xlabel(ax,'Proximal angle (deg)');
legend(ax,'Location','northwest','FontSize',10,'Box','off');
set([rateAx ax],'FontName','Arial','FontSize',12,'Box','on', ...
    'XLim',sort(rad2deg(p.workspace)),'GridAlpha',.12);
grid(rateAx,'on'); grid(ax,'on');
linkaxes([rateAx ax],'x');
xticklabels(rateAx,[]);


ax = nexttile(layout,2,[2 1]);
hold(ax,'on');
stiffness = linspace(.015,.080,201);
preload = linspace(.065,.220,201);
[K,P] = meshgrid(stiffness,preload);
coverage = zeros(size(K));
for first = 1:1024:numel(K)
    rows = first:min(first+1023,numel(K));
    Q = generalizedTorque(reshape(K(rows),1,[]),reshape(P(rows),1,[]));
    coverage(rows) = 100*spring_coverage(Q,response)/nnz(usable);
end
imagesc(ax,stiffness,preload,coverage);
deflection = P./K + theta(1)-theta(end);
windLimit = rad2deg(limits.deflection);
shade = image(ax,'XData',stiffness([1 end]),'YData',preload([1 end]), ...
    'CData',repmat(reshape([.83 .83 .83],1,1,3),size(K,1),size(K,2),1));
set(shade,'AlphaData',.70*double(rad2deg(deflection) > windLimit),'HandleVisibility','off');
[~,boundary] = contour(ax,K,P,rad2deg(deflection),[windLimit windLimit],'k--', ...
    'LineWidth',1.6,'DisplayName','270 deg screen');
baseline = plot(ax,baseK,basePreload,'+','Color',colors(1,:),'LineWidth',1.5, ...
    'MarkerSize',9,'DisplayName','Original theoretical spring');
pick = plot(ax,selected.k,selected.preload,'o','MarkerSize',8,'MarkerEdgeColor','w', ...
    'MarkerFaceColor',colors(1,:),'LineWidth',1.5,'DisplayName','Selected S5 spring');
clim(ax,[0 100]);
colormap(ax,interp1([0 1],[.93 .94 .96; .13 .36 .64],linspace(0,1,128)));
cb = colorbar(ax); cb.Label.String = 'Feasible coverage (%)';
xlabel(ax,'Spring stiffness (N m/rad)');
ylabel(ax,'Preload magnitude (N m)');
title(ax,sprintf('(c) Joint A S5: %.2f%% coverage',100*selected.coverage));
legend(ax,[boundary baseline pick],'Location','northeast','FontSize',10,'Box','off');
set(ax,'YDir','normal','FontName','Arial','FontSize',12,'Box','on','Layer','top');
xlim(ax,stiffness([1 end])); ylim(ax,preload([1 end]));
end
