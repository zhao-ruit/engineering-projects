function result = actuator_performance(makeFigure)
% Actuator budget for the single ball screw and synchronized carriages.
arguments
    makeFigure (1,1) logical = true
end
p = parameters();
d = p.drive;
m = p.motor;
result.motor = "MOSRAC "+m.model;
result.controller = "moteus C1";
result.screw = d.screwModel;
result.preliminary = struct('payload_kg',.5,'friction',.6,'safetyFactor',2, ...
    'gripPerFinger_N',10,'lead_m',.002,'efficiency',.6);
proposal = result.preliminary;
result.preliminary.torque_Nm = 2*proposal.gripPerFinger_N*proposal.lead_m/(2*pi*proposal.efficiency);

t = trans_budget(d,m);
j = inertia_budget(d,m,t);
a = motor_budget(d,m,t,j);
result.transmission = t;
result.inertia = j;
result.motorPerformance = a;
result.summary = actuator_summary(result,d,m,t,j,a);
disp(result.summary)

if makeFigure
    fig = plot_budget(result.motor,d,m,t,j,a);
    outDir = fullfile(fileparts(mfilename('fullpath')),'results');
    if ~isfolder(outDir), mkdir(outDir); end
    exportgraphics(fig,fullfile(outDir,'actuator_performance.png'),'Resolution',600);
    exportgraphics(fig,fullfile(outDir,'actuator_performance.pdf'),'ContentType','vector');
end
end

function t = trans_budget(d,m)
% Ideal virtual work uses both carriage forces. The direct and rack-driven
% paths receive separate efficiency factors. The lead sweep holds them fixed.
t.lead = unique([linspace(.0005,.010,381) d.lead]).';
t.distancePerRad = d.lead/(2*pi);
pathFactor = (1+1/d.gearEfficiency)/d.screwEfficiency;
t.torqueSweep = t.lead/(2*pi)*d.forceCases*pathFactor;
t.torque = d.baselineForce*t.distancePerRad*pathFactor;
t.utilization = 100*t.torque/m.ratedTorque;
t.speed = d.lead*m.ratedRpm/60;
t.combinedSpeed = 2*t.speed;
t.travel = 2*d.stroke;
t.closingTime = t.travel/t.combinedSpeed;
t.targetRpm = 60*d.stroke./(d.lead*d.closingTime);
t.sweepCombinedSpeed = 2*t.lead*m.ratedRpm/60;
t.sweepClosingTime = t.travel./t.sweepCombinedSpeed;
% Combined output force per unit motor torque (N/(N m)).
t.forcePerTorque = 2*d.baselineForce/t.torque;
t.effectiveRatio = 2/pathFactor; % Power efficiency at equal carriage forces.
end

function j = inertia_budget(d,m,t)
% Previous CAD estimates, fixed finger posture and rigid synchronization.
distancePerRad = t.distancePerRad;
j.rotor = m.rotorInertia;
j.screw = d.screwInertia;
pinionMass = d.pinionInertia/d.pinionRadius^2;
translatingMass = d.drivingMass+d.drivenMass;
j.movingMass = translatingMass+pinionMass;
j.translation = translatingMass*distancePerRad^2;
j.pinion = pinionMass*distancePerRad^2;
j.reflected = j.translation+j.pinion;
j.load = j.screw+j.reflected;
j.total = j.rotor+j.load;
j.equivalentMass = j.movingMass+(j.rotor+j.screw)/distancePerRad^2;
j.ratio = j.load/j.rotor;
j.share = [j.screw j.translation j.pinion]/j.load;
j.sweepReflected = j.movingMass*(t.lead/(2*pi)).^2;
j.sweepLoad = j.screw+j.sweepReflected;
assert(abs(j.total-j.equivalentMass*distancePerRad^2)<1e-18);
end

function a = motor_budget(d,m,t,j)
% Conditional Y-connected sinusoidal model: Kt uses line RMS current and
% catalog resistance is line-to-line at 20 C. Rphase = Rll/2.
lossResistance = 1.5*m.resistance;
a.current = t.torque/m.torqueConstant;
a.motorConstant = m.torqueConstant/sqrt(lossResistance);
a.copperLoss = lossResistance*a.current^2;
a.shearStress = m.ratedTorque/(2*pi*m.airGapRadius^2*m.activeLength);
a.ratedAcceleration = (m.ratedTorque-t.torque)/j.total;
a.peakAcceleration = (m.peakTorque-t.torque)/j.total;
% Illustrative symmetric triangular rest-to-rest speed profile.
a.requiredAcceleration = 4*d.stroke./(t.distancePerRad*d.closingTime.^2);
a.accelerationTorque = j.total*a.requiredAcceleration;
a.dynamicTorque = t.torque+a.accelerationTorque;
a.torqueScaleBoundary = (t.torque/m.ratedTorque)^(1/3.5);
a.inertiaMatchingScale = j.ratio^(1/5);
s = .60;
capacity = m.ratedTorque*s^3.5;
rotor = j.rotor*s^5;
motorConstant = a.motorConstant*s^2.5;
a.scaling = struct('factor',s,'torque',capacity,'mass',m.mass*s^3, ...
    'motorConstant',motorConstant,'rotorInertia',rotor, ...
    'utilization',100*t.torque/capacity,'inertiaRatio',j.load/rotor, ...
    'acceleration',(capacity-t.torque)/(j.load+rotor),'copperLoss',(t.torque/motorConstant)^2);
end

function summary = actuator_summary(result,d,m,t,j,a)
metric = ["Motor / controller / supply";"Ball screw / nominal diameter";"Lead / carriage force"; ...
    "Screw / rack efficiency";"Static torque / current / rated torque use"; ...
    "Individual / combined speed at rated rpm";"Ideal closure / combined travel"; ...
    "Constant-speed target for 2–1 s";"Rotor / load / total inertia"; ...
    "Equivalent mass at carriage";"Load-to-rotor / screw share of load"; ...
    "Effective transmission force gain";"Loaded rated angular acceleration"; ...
    "Acceleration torque / total torque for 1–2 s";"Motor constant / copper loss / air-gap shear"; ...
    "Theoretical motor scale boundaries";"Theoretical 0.60-scale example";"Preliminary proposal torque"];
value = {sprintf('%s / %s / %g V',result.motor,result.controller,m.voltage);
    sprintf('%s / %g mm',result.screw,1000*d.screwDiameter);
    sprintf('%g mm/rev / %g N per side',1000*d.lead,d.baselineForce);
    sprintf('%.0f%% / %.0f%%',100*[d.screwEfficiency d.gearEfficiency]);
    sprintf('%.3f mN·m / %.3f A RMS / %.2f%%',1000*t.torque,a.current,t.utilization);
    sprintf('%.0f / %.0f mm/s at %g rpm',1000*t.speed,1000*t.combinedSpeed,m.ratedRpm);
    sprintf('%.3f s / %.1f mm',t.closingTime,1000*t.travel);
    sprintf('%.0f–%.0f rpm',sort(t.targetRpm));
    sprintf('%.3f / %.3f / %.3f × 10^-6 kg·m²',1e6*[j.rotor j.load j.total]);
    sprintf('%.2f kg',j.equivalentMass);
    sprintf('%.3f / %.1f%%',j.ratio,100*j.share(1));
    sprintf('%.0f N/(N·m), both carriages',t.forcePerTorque);
    sprintf('%.0f rad/s², constant rated torque assumed',a.ratedAcceleration);
    sprintf('%.3f / %.3f mN·m added, %.3f / %.3f total (triangular profile)', ...
        1000*a.accelerationTorque,1000*a.dynamicTorque);
    sprintf('%.4f N·m/√W / %.4f W / %.2f kPa rated',a.motorConstant,a.copperLoss,a.shearStress/1000);
    sprintf('s = %.3f static torque limit, %.3f inertia match',a.torqueScaleBoundary,a.inertiaMatchingScale);
    sprintf('%.1f g, %.1f%% rated use, %.2f load/rotor', ...
        1000*a.scaling.mass,a.scaling.utilization,a.scaling.inertiaRatio);
    sprintf('%.2f mN·m at %g mm/rev and %.0f%% efficiency',1000*result.preliminary.torque_Nm, ...
        1000*result.preliminary.lead_m,100*result.preliminary.efficiency)};
summary = table(metric,string(value),'VariableNames',{'Metric','Performance'});
end

function fig = plot_budget(motorName,d,m,t,j,a)
navy = [.09 .18 .31]; blue = [.12 .34 .63]; gray = [.35 .40 .47];
light = [.66 .70 .75]; orange = [.76 .41 .18]; edge = [.86 .89 .92];
fig = figure('Color','w','Units','centimeters','Position',[2 2 26 16], ...
    'Name','Actuator Performance Budget','NumberTitle','off');
plot_text(fig,[.055 .926 .9 .065],'Actuator Performance Budget',24,navy,'bold');
plot_text(fig,[.055 .878 .9 .040],sprintf('%s / %g VDC / %g mm/rev / %g N per carriage', ...
    motorName,m.voltage,1000*d.lead,d.baselineForce),12,gray,'normal');
annotation(fig,'line',[.055 .955],[.868 .868],'Color',edge);

ax = axes(fig,'Position',[.092 .258 .477 .535],'FontName','Arial','FontSize',10, ...
    'Box','off','GridAlpha',.14,'Layer','top');
hold(ax,'on');
colors = [light;blue;gray];
styles = {'--','-','-.'};
for i = 1:numel(d.forceCases)
    plot(ax,1000*t.lead,1000*t.torqueSweep(:,i),styles{i},'Color',colors(i,:), ...
        'LineWidth',2,'DisplayName',sprintf('%g N/side',d.forceCases(i)));
end
rated = 1000*m.ratedTorque;
yline(ax,rated,'--',sprintf('Rated torque %.0f mN·m',rated),'Color',orange, ...
    'LineWidth',1.3,'LabelHorizontalAlignment','right','HandleVisibility','off');
xline(ax,1000*d.lead,'--','Color',light,'HandleVisibility','off');
plot(ax,1000*d.lead,1000*t.torque,'o','MarkerFaceColor',blue,'MarkerEdgeColor','w', ...
    'MarkerSize',8,'HandleVisibility','off');
xlabel(ax,'Screw lead (mm/rev)');
ylabel(ax,'Motor torque (mN·m)');
xlim(ax,1000*[t.lead(1) t.lead(end)]);
ylim(ax,[0 1.14*max([rated;1000*t.torqueSweep(:)])]);
grid(ax,'on');
legend(ax,'Location','northwest','Box','off','FontSize',10);
plot_text(fig,[.09 .802 .49 .042],'(a) Torque–lead characteristics',14,navy,'bold');
annotation(fig,'textbox',[.17 .475 .175 .122],'String', ...
    sprintf('Baseline design\n%g mm/rev  |  %.2f mN·m\n%.2f%% of rated torque', ...
    1000*d.lead,1000*t.torque,t.utilization),'FitBoxToText','off', ...
    'BackgroundColor','w','EdgeColor',edge,'Color',blue,'FontName','Arial','FontSize',10,'Margin',6);

plot_card(fig,[.610 .687 .164 .151],'Carriage speed',sprintf('%.0f mm/s',1000*t.speed), ...
    sprintf('At %.0f rpm, per carriage',m.ratedRpm),navy,blue,gray,edge);
plot_card(fig,[.791 .687 .164 .151],'Ideal closing time',sprintf('%.3f s',t.closingTime), ...
    {sprintf('%.0f mm combined travel',1000*t.travel),'Constant speed, no ramps'},navy,blue,gray,edge);
plot_card(fig,[.610 .517 .164 .151],'Required current',sprintf('%.3f A',a.current), ...
    sprintf('Static RMS / %.0f A rated',m.ratedCurrent),navy,blue,gray,edge);
plot_card(fig,[.791 .517 .164 .151],'Inertia ratio',sprintf('%.3f',j.ratio), ...
    'Load / motor rotor',navy,blue,gray,edge);

plot_text(fig,[.610 .445 .345 .049],'(b) Load inertia distribution',14,navy,'bold');
barAx = axes(fig,'Position',[.613 .349 .337 .081],'XLim',[0 1],'YLim',[0 1],'Visible','off');
hold(barAx,'on');
start = [0 cumsum(j.share(1:2))];
fills = [blue;light;orange];
for i = 1:numel(start)
    rectangle(barAx,'Position',[start(i) .19 j.share(i) .64], ...
        'FaceColor',fills(i,:),'EdgeColor','none');
end
text(barAx,j.share(1)/2,.51,sprintf('Screw shaft  %.1f%%',100*j.share(1)), ...
    'HorizontalAlignment','center','Color','w','FontName','Arial','FontSize',11,'FontWeight','bold');
plot_text(fig,[.610 .307 .345 .034],sprintf('Translating assemblies %.2f%%  |  Pinion %.2f%%', ...
    100*j.share(2:3)),9,gray,'normal');
plot_text(fig,[.610 .257 .345 .038],sprintf('Rotor %.3f  |  Load %.3f  (10⁻⁶ kg·m²)', ...
    1e6*[j.rotor j.load]),11,navy,'normal');

annotation(fig,'rectangle',[.055 .044 .900 .147],'FaceColor',[.96 .97 .985],'Color',edge);
plot_text(fig,[.070 .153 .86 .031],'Design findings',12,navy,'bold');
findings = {sprintf('Baseline static load uses %.2f%% of continuous rated torque.',t.utilization), ...
    'At fixed efficiency and geometry, greater lead raises closing speed, load torque and reflected inertia.', ...
    'Verify mechanical load limits, acceleration torque and closed-loop bandwidth on the final assembly.'};
for i = 1:numel(findings)
    plot_text(fig,[.073 .124-(i-1)*.034 .865 .026],['•  ' findings{i}],10,gray,'normal');
end
end

function plot_card(fig,bounds,label,value,detail,navy,blue,gray,edge)
annotation(fig,'rectangle',bounds,'FaceColor',[.98 .985 .992],'Color',edge);
x = bounds(1)+.009;
y = bounds(2);
w = bounds(3)-.015;
plot_text(fig,[x y+.104 w .035],label,10,navy,'bold');
plot_text(fig,[x y+.048 w .060],value,20,blue,'bold');
plot_text(fig,[x y+.006 w .043],detail,8.3,gray,'normal');
end

function plot_text(fig,bounds,label,sizePt,color,weight)
annotation(fig,'textbox',bounds,'String',label,'EdgeColor','none','FitBoxToText','off', ...
    'Margin',0,'VerticalAlignment','middle','FontName','Arial','FontSize',sizePt, ...
    'Color',color,'FontWeight',weight,'Interpreter','none');
end


