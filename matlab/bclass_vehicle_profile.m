function b = bclass_vehicle_profile(roadMu)
% B-Class Hbk EV AWD/4Mot, Regen, CarSim 2022.1 vendor archive.
if nargin < 1, roadMu = 0.32; end
b.source = "CarSim 2022.1 B-Class, Hbk: EV AWD/4Mot, Regen";
b.vendorRun = "Run_603d4f3f-9007-41b1-bae5-701150f302fe";
b.mass_kg = 1134 + 2 * (10.31 + 25.39 + 27.25) + 4 * 16;
b.wheelbase_m = 2.60;
b.track_m = [1.480 1.485];
b.wheelRadius_m = 0.287;
b.bodyLength_m = 4.000;
b.bodyWidth_m = 1.889;
b.staticLoads_N = [3843.226135; 3843.226135; 2648.285832; 2648.285832];
b.cgFromFront_m = b.wheelbase_m * sum(b.staticLoads_N(3:4)) / sum(b.staticLoads_N);
unsprungMass = [51.70; 51.70; 43.25; 43.25];
wheelX = [0; 0; b.wheelbase_m; b.wheelbase_m] - b.cgFromFront_m;
wheelY = repelem(b.track_m(:), 2) / 2;
b.yawInertia_kgm2 = 1343.1 + 1134 * (1.04 - b.cgFromFront_m)^2 + ...
    sum(unsprungMass .* (wheelX.^2 + wheelY.^2)) + 4 * 0.4;
b.corneringStiffness_Nprad = interp1([1348.414375 2696.82875 4045.243125], ...
    [174.89 343.18 503.9], b.staticLoads_N) / deg2rad(0.5);
b.rollingCoefficient = 0.008;
b.aeroDrag_Npmps2 = 0.40; % Approximate quadratic drag, not a CarSim output.
b.roadMu = roadMu;
b.motorCurve = [0 297.76; 128.04 297.76; 256.08 282.55; 384.12 187.63; ...
    512.16 140.45; 640.2 112.18; 768.25 93.376; 896.29 79.972; ...
    1024.3 70.011; 1152.4 63.197; 1536.5 46.567];
b.motorTimeConstant_s = 0.050;
b.motorSlew_Nmps = 2200; % Experimental supervisor limit.
b.commandSlew_Nmps = 1800; % Experimental supervisor limit.
b.motorEnvelopeAssumption = "Symmetric drive/regen, wheel spin estimated from contact speed";
b.scale.length = b.wheelbase_m / 0.35;
b.scale.time = sqrt(b.scale.length);
b.scale.speed = b.scale.length / b.scale.time;
b.scale.mass = b.mass_kg / 7;
b.scale.torque = b.scale.mass * b.wheelRadius_m / 0.048;
end
