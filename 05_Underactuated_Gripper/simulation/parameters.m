function p = parameters(scale)
% Lengths in metres and angles in radians.
arguments
    scale (1,1) double {mustBeFinite,mustBePositive} = 0.030
end
p.scale = scale;
p.normalized = [1.7741 2.4546 1.5922 1 1];
lengths = scale*p.normalized;
p.a = lengths(1);
p.b = lengths(2);
p.c = lengths(3);
p.l1 = lengths(4);
p.l2 = lengths(5);
p.psi = 0.6430;
p.k1 = p.l1/2;
p.k2 = p.l2/2;

% Contact surface offset
p.offset = 0.004;  % [m]

% Contact pad centers
p.k1 = p.l1/2;
p.k2 = p.l2/2;

% Effective contact pad lengths
p.pad1 = 0.02;    % [m]
p.pad2 = 0.02;   % [m]

% Joint motion limits
p.theta1_init = deg2rad(91.28);
p.theta1_min  = deg2rad(40);

% Range of motion
p.theta1_rom = p.theta1_init-p.theta1_min;

% Kinematic sweep range
p.workspace = [p.theta1_min, p.theta1_init];

% Reference configuration
p.baseline = p.theta1_init;

% Solver settings
p.branch = 1;
p.lengthTol = 1e-10*max(lengths);
p.nearSingular = 1e-3;
% Actuator design inputs (SI except shaft speeds in rpm).
p.drive = struct( ...
    'payload',0.5,'safetyFactor',2,'friction',0.5,'gravity',9.81, ...
    'targetGrip',10,'baselineForce',10,'forceCases',[5 10 15], ...
    'opening',0.075,'stroke',0.0375,'closingTime',[1 2], ...
    'drivingMass',0.100,'drivenMass',0.070, ...
    'screwInertia',4.8052e-7,'pinionInertia',3.9e-8, ...
    'lead',0.001,'screwDiameter',0.006,'rootDiameter',0.0053, ...
    'screwLength',0.150,'screwEfficiency',0.90,'gearEfficiency',0.95, ...
    'pinionModule',0.0008,'pinionTeeth',20,'pinionRadius',0.008, ...
    'maxBacklash',0.00005,'screwModel',"McMaster 6624K66");
p.motor = struct( ...
    'model',"U2523",'voltage',24,'ratedPower',47.1, ...
    'ratedTorque',0.075,'peakTorque',0.225,'ratedCurrent',3,'peakCurrent',9, ...
    'ratedRpm',6000,'maxRpm',8000,'resistance',0.95,'inductance',0.0002, ...
    'torqueConstant',0.025,'backEmfVrmsPerKrpm',1.95, ...
    'rotorInertia',6e-7,'mass',0.075,'airGapRadius',0.008, ...
    'activeLength',0.0185,'outerDiameter',0.025,'length',0.0237,'connection',"Y");
end

