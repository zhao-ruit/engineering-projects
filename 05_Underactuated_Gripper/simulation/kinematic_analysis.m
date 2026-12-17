function api = kinematic_analysis(makePlots, exportDir)
% Plot the validated geometry and prescribed sweep. Pass false for FK/Jacobian handles.
arguments
    makePlots (1,1) logical = true
    exportDir (1,1) string = ""
end
api = struct('fk',@kin_fourbar_fk,'jacobian',@kin_jacobian);
if makePlots
    p = parameters();
    geometry = kin_plot_geometry(p);
    sweep = kin_plot_sweep(p);
    if strlength(exportDir) > 0
        if ~isfolder(exportDir), mkdir(exportDir); end
        names = ["fourbar_geometry","kinematic_sweep"];
        figures = [geometry sweep];
        for i = 1:numel(figures)
            exportgraphics(figures(i),fullfile(exportDir,names(i)+".png"),'Resolution',600);
            exportgraphics(figures(i),fullfile(exportDir,names(i)+".pdf"),'ContentType','vector');
        end
    end
end
end

%% Geometry and sweep plots
function fig = kin_plot_geometry(p)

%% 1. Input parameters


theta = deg2rad(70);  % Illustration angle
xa = 0;              % Fixed carriage

g = kin_fourbar_fk(theta, xa, p);

%% 2. Extract geometry (m to mm)

A = 1000*g.joints(:,1);
B = 1000*g.joints(:,2);
C = 1000*g.joints(:,3);
D = 1000*g.joints(:,4);

tip = 1000*g.tip;

% Idealized contact points
P1 = 1000*g.contacts(:,1);
P2 = 1000*g.contacts(:,2);

% Actual contact points
P1_actual = 1000*g.contacts_offset(:,1);
P2_actual = 1000*g.contacts_offset(:,2);

% Actual contact surfaces
S1 = 1000*g.proximal_surface;
S2 = 1000*g.distal_surface;

%% 3. Plot four-bar mechanism

figure('Color','w');
hold on
axis equal

% Base link a (A -> C)
plot([A(1) C(1)], [A(2) C(2)], ...
    'k-', 'LineWidth', 2);

% Proximal finger l1 (A -> B)
plot([A(1) B(1)], [A(2) B(2)], ...
    'k-', 'LineWidth', 2);

% Rear linkage b (C -> D)
plot([C(1) D(1)], [C(2) D(2)], ...
    'k-', 'LineWidth', 2);

% Distal rigid body (B -> D -> tip)
patch([B(1) D(1) tip(1)], ...
      [B(2) D(2) tip(2)], ...
      [0.90 0.90 0.90], ...
      'EdgeColor','k','LineWidth',1.5);

% Revolute joints
plot([A(1) B(1) C(1) D(1)], ...
     [A(2) B(2) C(2) D(2)], ...
     'ko','MarkerFaceColor','w', ...
     'MarkerSize',6);

%% 4. Plot actual contact surfaces

plot(S1(1,:), S1(2,:), ...
    'r-', 'LineWidth',2);

plot(S2(1,:), S2(2,:), ...
    'r-', 'LineWidth',2);

% Idealized contact points
plot([P1(1) P2(1)], ...
     [P1(2) P2(2)], 'ko');

% Actual contact points
plot([P1_actual(1) P2_actual(1)], ...
     [P1_actual(2) P2_actual(2)], ...
     'ro','MarkerFaceColor','r');

% Offset reference lines
plot([P1(1) P1_actual(1)], ...
     [P1(2) P1_actual(2)], 'k--');

plot([P2(1) P2_actual(1)], ...
     [P2(2) P2_actual(2)], 'k--');

%% 5. Joint and linkage labels

text(A(1)-3,A(2)-3,'A');
text(B(1)+1,B(2)-4,'B');
text(C(1)+2,C(2)-3,'C');
text(D(1)+2,D(2)+1,'D');

% Midpoints of linkages
mid_a  = (A+C)/2;
mid_b  = (C+D)/2;
mid_c  = (B+D)/2;
mid_l1 = (A+B)/2;
mid_l2 = (B+tip)/2;

text(mid_a(1),mid_a(2)-4,'a');
text(mid_b(1)+3,mid_b(2),'b');
text(mid_c(1)+1,mid_c(2)-3,'c');
text(mid_l1(1)+2,mid_l1(2),'l_1');
text(mid_l2(1)+2,mid_l2(2),'l_2');

% Contact point labels
text(P1_actual(1)-5,P1_actual(2),'P_1');
text(P2_actual(1)-5,P2_actual(2),'P_2');

%% 6. Angle annotations

% Proximal angle theta
arc = linspace(0,theta,50);

plot(A(1)+8*cos(arc), ...
     A(2)+8*sin(arc),'k-');

text(A(1)+10*cos(theta/2), ...
     A(2)+10*sin(theta/2),'\theta_1');

% Rear linkage angle beta
arc = linspace(0,g.beta,50);

plot(C(1)+8*cos(arc), ...
     C(2)+8*sin(arc),'k-');

text(C(1)+11*cos(g.beta/2), ...
     C(2)+11*sin(g.beta/2),'\beta');

% Horizontal reference at B
plot([B(1) B(1)+18], ...
     [B(2) B(2)],'k--');

% Coupler angle gamma
arc = linspace(0,g.gamma,50);

plot(B(1)+8*cos(arc), ...
     B(2)+8*sin(arc),'k-');

text(B(1)+10*cos(g.gamma/2), ...
     B(2)+10*sin(g.gamma/2),'\gamma');

% Fixed distal geometry angle psi
arc = linspace(g.gamma,g.phi,50);

plot(B(1)+13*cos(arc), ...
     B(2)+13*sin(arc),'k-');

mid_angle = (g.gamma+g.phi)/2;

text(B(1)+16*cos(mid_angle), ...
     B(2)+16*sin(mid_angle),'\psi');
% Relative distal finger angle theta2F

% Extension of proximal finger
plot([B(1) B(1)+22*cos(theta)], ...
     [B(2) B(2)+22*sin(theta)],'k--');

% Relative angle arc
arc = linspace(theta,theta+g.theta2F,50);

plot(B(1)+19*cos(arc), ...
     B(2)+19*sin(arc),'k-');

% Angle label
mid_angle = theta+g.theta2F/2;

text(B(1)+23*cos(mid_angle), ...
     B(2)+23*sin(mid_angle),'\theta_2');

%% 7. Figure settings

xlabel('x (mm)');
ylabel('y (mm)');

set(gca,'FontName','Times New Roman', ...
        'FontSize',20);

% Enlarge all geometry annotations
set(findall(gca,'Type','text'), ...
    'FontSize',20, ...
    'FontName','Times New Roman');

grid off
axis off
hold off
fig = gcf;
end

function fig = kin_plot_sweep(p)
% All FK lengths are in m; plots and carriage travel below are in mm.

N = 201;
theta = linspace(p.theta1_init,p.theta1_min,N);

W_open = 1000*p.drive.opening;       % Initial actual pad-to-pad gap [mm]
W_target = 20;     % Target final gap for comparison [mm]
xa_max = 1000*p.drive.stroke;     % Maximum inward travel PER carriage [mm]

%% 2. Single-finger sweep (fixed carriage)
I1 = zeros(2,2,N); % Ideal proximal pad
I2 = zeros(2,2,N); % Ideal distal pad
S1 = zeros(2,2,N); % Actual proximal pad
S2 = zeros(2,2,N); % Actual distal pad
F = zeros(2,3,N);  % Finger centerline: A, B, tip
Tip = zeros(2,N);  % Fingertip trajectory

theta2 = zeros(1,N);
xmin = zeros(1,N);
xmax = zeros(1,N);
closureError = zeros(1,N);
transmissionSine = zeros(1,N);

for i = 1:N
    g = kin_fourbar_fk(theta(i),0,p);
    assert(g.valid && g.status == "assembled", ...
        'Invalid or near-toggle configuration at %.3f deg.',rad2deg(theta(i)));

    % Read geometry directly from FK; no repeated offset calculation.
    I1(:,:,i) = 1000*g.proximal_surface_ideal;
    I2(:,:,i) = 1000*g.distal_surface_ideal;
    S1(:,:,i) = 1000*g.proximal_surface;
    S2(:,:,i) = 1000*g.distal_surface;
    F(:,:,i) = 1000*[g.joints(:,1:2), g.tip];
    Tip(:,i) = 1000*g.tip;

    theta2(i) = g.theta2F;
    closureError(i) = norm(g.residual);
    transmissionSine(i) = g.transmissionSine;

    surfaces = [S1(:,:,i), S2(:,:,i)];
    xmin(i) = min(surfaces(1,:));
    xmax(i) = max(surfaces(1,:));
end

swept_width = max(xmax)-min(xmin);

%% 3. Symmetric closing with the actual carriage travel
% Assume the initial actual opening is 75 mm.
% Right-side base coordinate at the initial posture:
x_open = W_open/2 - xmin(1);

% Prescribed simultaneous flexion and inward translation.
% xa is positive inward travel; the right base moves toward x=0.
xa = linspace(0,xa_max,N);
x_base = x_open-xa;

% Gap for mirrored fingers with equal angles.
opening = 2*(x_base+xmin);

% Required travel for 20 mm gap at the maximum flexion posture.
travel_required = x_open - (W_target/2-xmin(end));
travel_margin = xa_max-travel_required;

% Numerical pad clearance check within each single finger.
pad_clearance = zeros(1,N);
for i = 1:N
    pad_clearance(i) = segmentDistance(S1(:,:,i),S2(:,:,i));
end

%% 4. Plot the two sweeps
figure('Color','w','Position',[100 100 850 600]);
tiledlayout(1,3,'TileSpacing','none','Padding','compact');

indices_left = round(linspace(1,N,5));
indices_right = round(linspace(1,N,7));

% Shared visual settings
col_initial = [0.65 0.79 0.92];
col_final   = [0.05 0.25 0.60];
col_ideal   = [0.48 0.48 0.48];
col_outline = [0.81 0.81 0.81];
col_tip     = [0.24 0.43 0.58];
lw_ideal    = 1.5;
lw_outline  = 0.8;
lw_tip      = 1.2;

%% 4a. Single finger: ideal pads, offset pads and fingertip path
ax1 = nexttile(1);
hold(ax1,'on');
axis(ax1,'equal');

% Draw finger centerlines first, behind the pads.
for i = indices_left
    f = F(:,:,i);
    plot(ax1,f(1,:),f(2,:),'-','Color',col_outline, ...
        'LineWidth',lw_outline,'HandleVisibility','off');
end

for i = indices_left
    ratio = (i-1)/(N-1);
    col = col_initial*(1-ratio)+col_final*ratio;
    lw = 1.2;
    if i==1 || i==N
        lw = 2.8;
    end

    % Ideal pads: thicker gray dashed lines.
    plot(ax1,I1(1,:,i),I1(2,:,i),'--','Color',col_ideal, ...
        'LineWidth',lw_ideal);
    plot(ax1,I2(1,:,i),I2(2,:,i),'--','Color',col_ideal, ...
        'LineWidth',lw_ideal);

    % Actual offset pads.
    plot(ax1,S1(1,:,i),S1(2,:,i),'-','Color',col,'LineWidth',lw);
    plot(ax1,S2(1,:,i),S2(2,:,i),'-','Color',col,'LineWidth',lw);
end

% Connect the actual kinematic fingertip positions across all samples.
% This is a trajectory of the modeled tip, not a physical contact pad.
plot(ax1,Tip(1,:),Tip(2,:),':','Color',col_tip,'LineWidth',lw_tip);
plot(ax1,0,0,'ko','MarkerFaceColor','k','MarkerSize',4);

xlabel(ax1,'x (mm)');
ylabel(ax1,'y (mm)');

% Read angles from FK rather than hard-coding the results.
left_title = {'(a) Single finger', ...
    sprintf('\\theta_1: %.2f^\\circ \\rightarrow %.0f^\\circ', ...
        rad2deg(theta(1)),rad2deg(theta(end))), ...
    sprintf('\\theta_{2}: %.1f^\\circ \\rightarrow %.1f^\\circ', ...
        rad2deg(theta2(1)),rad2deg(theta2(end)))};
title(ax1,left_title,'Interpreter','tex');

%% 4b. Symmetric closing: offset pads and fingertip paths
ax2 = nexttile(2,[1 2]);
hold(ax2,'on');
axis(ax2,'equal');

% Draw mirrored centerlines behind the actual pads.
for i = indices_right
    f = F(:,:,i)+[x_base(i);0];
    plot(ax2,f(1,:),f(2,:),'-','Color',col_outline, ...
        'LineWidth',lw_outline,'HandleVisibility','off');
    plot(ax2,-f(1,:),f(2,:),'-','Color',col_outline, ...
        'LineWidth',lw_outline,'HandleVisibility','off');
end

for i = indices_right
    ratio = (i-1)/(N-1);
    col = col_initial*(1-ratio)+col_final*ratio;
    lw = 1.2;
    if i==1 || i==N
        lw = 2.8;
    end

    % Translate the right finger by its global base position [mm].
    R1 = S1(:,:,i)+[x_base(i);0];
    R2 = S2(:,:,i)+[x_base(i);0];

    % Mirror the right finger around x=0.
    L1 = [-R1(1,:);R1(2,:)];
    L2 = [-R2(1,:);R2(2,:)];

    plot(ax2,R1(1,:),R1(2,:),'Color',col,'LineWidth',lw);
    plot(ax2,R2(1,:),R2(2,:),'Color',col,'LineWidth',lw);
    plot(ax2,L1(1,:),L1(2,:),'Color',col,'LineWidth',lw);
    plot(ax2,L2(1,:),L2(2,:),'Color',col,'LineWidth',lw);
end

% Connect both fingertip trajectories during prescribed closing.
Tip_right = Tip+[x_base;zeros(1,N)];
Tip_left = [-Tip_right(1,:);Tip_right(2,:)];
plot(ax2,Tip_right(1,:),Tip_right(2,:),':','Color',col_tip,'LineWidth',lw_tip);
plot(ax2,Tip_left(1,:),Tip_left(2,:),':','Color',col_tip,'LineWidth',lw_tip);

xline(ax2,0,'k--','LineWidth',0.8,'HandleVisibility','off');
xlabel(ax2,'x (mm)');
right_title = {'(b) Symmetric closing', ...
    sprintf('Initial opening: %.0f mm',W_open), ...
    sprintf('Combined carriage travel: %.0f mm (%.1f mm/side)',2*xa_max,xa_max)};
title(ax2,right_title);

% A shared legend placed on the right axes. NaN handles are used so that
% every legend object belongs to ax2, including the left-only ideal pad.
h1 = plot(ax2,nan,nan,'--','Color',col_ideal,'LineWidth',lw_ideal);
h2 = plot(ax2,nan,nan,'-','Color',col_final,'LineWidth',2.8);
h3 = plot(ax2,nan,nan,'-','Color',col_outline,'LineWidth',lw_outline);
h4 = plot(ax2,nan,nan,':','Color',col_tip,'LineWidth',lw_tip);
h5 = plot(ax2,nan,nan,'ko','MarkerFaceColor','k','MarkerSize',4);
legend(ax2,[h1 h2 h3 h4 h5], ...
    {'Ideal pad','Offset pad','Finger centerline','Fingertip path','Base joint'}, ...
    'Location','northeast','NumColumns',2,'FontName','Times New Roman', ...
    'FontSize',11,'AutoUpdate','off');

%% 5. Compact figure formatting
set([ax1 ax2],'FontName','Times New Roman','FontSize',16, ...
    'GridAlpha',0.15,'Box','off');
set([ax1.Title ax2.Title],'FontSize',14,'FontWeight','bold');
grid(ax1,'on');
grid(ax2,'on');

% Common vertical scale; reserve a small band for the shared legend.
ylim(ax1,[-5 75]);
ylim(ax2,[-5 75]);
xlim(ax1,[-10 28]);
xlim(ax2,[-46 46]);
yticks(ax1,0:20:60);
yticks(ax2,0:20:60);
xticks(ax1,-10:10:20);
xticks(ax2,-40:20:40);
yticklabels(ax2,{});

%% 6. Numerical results
fprintf('Kinematics: proximal ROM %.2f deg, distal ROM %.2f deg, swept width %.2f mm.\n', ...
    rad2deg(theta(1)-theta(end)),rad2deg(max(theta2)-min(theta2)),swept_width);
fprintf('Prescribed closing: opening %.2f to %.2f mm, %.2f mm carriage stroke, %.2f mm margin at %.1f mm gap.\n', ...
    opening(1),opening(end),xa_max,travel_margin,W_target);
fprintf('Minimum pad separation %.3f mm, minimum transmission sine %.4f, maximum closure residual %.3g m.\n', ...
    min(pad_clearance),min(transmissionSine),max(closureError));
if min(opening) <= 0 || min(pad_clearance) <= 1e-9
    warning('Contact segment intersection or centerline crossing detected.');
end

fig = gcf;
end

%% Local functions: distance between two finite contact segments
function d = segmentDistance(A,B)
    v = A(:,2)-A(:,1);
    w = B(:,2)-B(:,1);
    M = [v,-w];
    if abs(det(M)) > 1e-10
        t = M\(B(:,1)-A(:,1));
        if all(t>=0 & t<=1)
            d = 0;
            return
        end
    end
    d = min([pointDistance(A(:,1),B),pointDistance(A(:,2),B), ...
             pointDistance(B(:,1),A),pointDistance(B(:,2),A)]);
end

function d = pointDistance(P,S)
    v = S(:,2)-S(:,1);
    t = dot(P-S(:,1),v)/dot(v,v);
    t = max(0,min(1,t));
    d = norm(P-(S(:,1)+t*v));
end


function g = kin_fourbar_fk(theta, xa, p, branch)
% Four-bar forward kinematics
% Inputs:
%   theta  - Proximal finger angle [rad]
%   xa     - Carriage displacement [m]
%   p      - Design parameters
%   branch - Assembly configuration (+1 or -1)
%
% Output:
%   g      - Calculated geometry and joint angles

arguments
    theta (1,1) double
    xa    (1,1) double
    p     (1,1) struct
    branch (1,1) double = p.branch
end

% Initialize solution
g.valid = false;
g.status = "unreachable";
g.theta = theta;
g.branch = branch;

%% 1. Define known joint positions

% A: Proximal finger base joint
A = [0;
     0];

% B: Joint between proximal and distal fingers
B = [p.l1*cos(theta);
     p.l1*sin(theta)];

% C: Rear linkage base joint
C = [p.a;
     0];

%% 2. Solve joint D by circle intersection

% Vector from B to C
BC = C - B;

% Distance between circle centers
d = norm(BC);

% Minimum and maximum possible center distance
d_min = abs(p.b - p.c);
d_max = p.b + p.c;

% Check whether the mechanism can be assembled
if d <= p.lengthTol
    return
end

if d < d_min-p.lengthTol || d > d_max+p.lengthTol
    return
end

% Unit vector along BC
e = BC/d;

% Unit vector perpendicular to BC
n = [-e(2);
      e(1)];

% Projection distance along BC
s = (d^2 + p.c^2 - p.b^2)/(2*d);

% Perpendicular distance from BC to D
h = sqrt(max(0, p.c^2 - s^2));

% Circle tangency (toggle position)
if min(abs(d-[d_min d_max])) <= p.lengthTol
    h = 0;
end

% Position of D
D = B + s*e + branch*h*n;

g.valid = true;
g.status = "assembled";

%% 3. Calculate linkage angles

% Vector C -> D
CD = D-C;

% Vector B -> D
BD = D-B;

% Absolute angle of linkage b
g.beta = atan2(CD(2), CD(1));

% Absolute angle of linkage c
g.gamma = atan2(BD(2), BD(1));

% Absolute angle of distal finger
g.phi = g.gamma + p.psi;

% Relative angle between proximal and distal fingers
g.theta2F = g.phi - theta;

% Relative angle between linkages b and c
g.relativeT2 = g.gamma - g.beta;

% Keep relative angles within [-pi, pi]
g.theta2F = atan2(sin(g.theta2F), cos(g.theta2F));
g.relativeT2 = atan2(sin(g.relativeT2), cos(g.relativeT2));

%% 4. Calculate fingertip and contact positions

% Distal fingertip
tip = B + [p.l2*cos(g.phi);
           p.l2*sin(g.phi)];

% Proximal contact point
P1 = A + [p.k1*cos(theta);
          p.k1*sin(theta)];

% Distal contact point
P2 = B + [p.k2*cos(g.phi);
          p.k2*sin(g.phi)];

%% 5. Apply carriage displacement

shift = [xa;
         0];

g.joints = [A+shift, B+shift, C+shift, D+shift];

g.tip = tip + shift;

g.contacts = [P1+shift, P2+shift];

%% 6. Apply contact surface offset

% Unit direction vectors along the two finger segments
u1 = [cos(theta);
      sin(theta)];

u2 = [cos(g.phi);
      sin(g.phi)];

% Unit normal vectors of both fingers
n1 = [-sin(theta);
       cos(theta)];

n2 = [-sin(g.phi);
       cos(g.phi)];

% Store direction and normal vectors for Jacobian
g.u1 = u1;
g.u2 = u2;
g.n1 = n1;
g.n2 = n2;

% Actual contact points (offset pad centers)
g.contacts_offset = g.contacts + p.offset*[n1 n2];

% -------------------------------------------------------------------------
% Define finite-length contact pads
% k1 and k2 locate the pad centers along each finger segment
% pad1 and pad2 are the effective TPU pad lengths
% -------------------------------------------------------------------------

% Ideal pad centers (without offset)
P1 = g.contacts(:,1);   % proximal pad center
P2 = g.contacts(:,2);   % distal pad center

% Actual pad centers (with offset)
P1_off = g.contacts_offset(:,1);
P2_off = g.contacts_offset(:,2);

% Ideal proximal contact pad endpoints
P1a = P1 - 0.5*p.pad1*u1;
P1b = P1 + 0.5*p.pad1*u1;

% Ideal distal contact pad endpoints
P2a = P2 - 0.5*p.pad2*u2;
P2b = P2 + 0.5*p.pad2*u2;

% Offset proximal contact pad endpoints
P1a_off = P1_off - 0.5*p.pad1*u1;
P1b_off = P1_off + 0.5*p.pad1*u1;

% Offset distal contact pad endpoints
P2a_off = P2_off - 0.5*p.pad2*u2;
P2b_off = P2_off + 0.5*p.pad2*u2;

% Store ideal finite-length contact pads
g.proximal_surface_ideal = [P1a, P1b];
g.distal_surface_ideal   = [P2a, P2b];

% Store offset finite-length contact pads
g.proximal_surface = [P1a_off, P1b_off];
g.distal_surface   = [P2a_off, P2b_off];

%% 7. Check closure and singularity

% Loop-closure residual
g.residual = kin_constraints(theta, g.beta, g.gamma, p);

% Singularity indicator
g.transmissionSine = abs(sin(g.beta-g.gamma));

if h <= p.lengthTol
    g.status = "toggle";
elseif g.transmissionSine < p.nearSingular
    g.status = "near toggle";
end

end

function [f,H] = kin_constraints(theta,beta,gamma,p)
% Directed angles are A->B, C->D, B->D, respectively.
u = @(t) [cos(t);sin(t)];
n = @(t) [-sin(t);cos(t)];
f = p.l1*u(theta) + p.c*u(gamma) - [p.a;0] - p.b*u(beta);
H = [p.l1*n(theta), -p.b*n(beta), p.c*n(gamma)];
end


function j = kin_jacobian(g,p)
% Contact point Jacobians for the four-bar finger
% Generalized coordinates: q = [xa; theta1]
% Units: m and rad

%% 1. Differential loop closure

% Check configuration validity
assert(g.valid && g.status == "assembled", ...
    'Invalid or singular configuration.');

% Obtain differential constraint matrix
[~,H] = kin_constraints( ...
    g.theta,g.beta,g.gamma,p);

% Separate independent and dependent variables
N = H(:,2:3);
B = -H(:,1);

% Angular velocity ratios
rates = N\B;

j.betaRate  = rates(1);
j.gammaRate = rates(2);

j.phiRate    = j.gammaRate;
j.theta2Rate = j.phiRate-1;

%% 2. Read direction and normal vectors from FK

u1 = g.u1;
u2 = g.u2;

n1 = g.n1;
n2 = g.n2;

%% 3. Contact point Jacobians

% Carriage translation direction
ex = [1;0];

% Proximal contact point
j.P1 = [ex, p.k1*n1-p.offset*u1];

% Distal contact point
j.P2 = [ex, p.l1*n1 + ...
       (p.k2*n2-p.offset*u2)*j.phiRate];

%% 4. Normal contact Jacobian

% Project contact displacement onto normal directions
j.Jn = [n1.'*j.P1;
        n2.'*j.P2];

end


