function [p, pid, sensor] = tandem_platform_params(p, pid, sensor, platform)
% Scale physical parameters into the existing controller's numerical units.
s = platform.scale;
p.m = platform.mass_kg / s.mass;
p.Iz = platform.yawInertia_kgm2 / (s.mass * s.length^2);
p.lf = platform.cgFromFront_m / s.length;
p.lr = (platform.wheelbase_m - platform.cgFromFront_m) / s.length;
p.xw = [p.lf; p.lf; -p.lr; -p.lr];
p.yw = [platform.track_m(1); -platform.track_m(1); ...
    platform.track_m(2); -platform.track_m(2)] / (2 * s.length);
p.wheelRadius = platform.wheelRadius_m / s.length;
p.Fz = p.m * p.g * [p.lr; p.lr; p.lf; p.lf] / (2 * (p.lf + p.lr));
p.Calpha = platform.corneringStiffness_Nprad / s.mass;
p.mu = platform.roadMu;
p.rollForce = platform.rollingCoefficient * p.m * p.g;
p.dragCoeff = platform.aeroDrag_Npmps2 * s.speed^2 / s.mass;
p.motorSpeed_radps = platform.motorCurve(:, 1) * (2*pi/60) * s.time;
p.motorEnvelope = platform.motorCurve(:, 2) / s.torque;
p.motorTorqueMax = max(p.motorEnvelope);
p.motorTimeConstant = platform.motorTimeConstant_s / s.time;
p.motorTorqueSlew = platform.motorSlew_Nmps * s.time / s.torque;
pid.softwareTorqueMax = p.motorTorqueMax;
pid.commandSlew = platform.commandSlew_Nmps * s.time / s.torque;
pid.legacyHoldFF = 0.35 * min(p.motorTorqueMax, mean(p.mu * p.Fz * p.wheelRadius)) * ones(4, 1);
pid.speedKp = 0.28;
pid.speedKi = 0.10;
pid.speedKd = 0.008;
pid.yawKp = 0.45;
pid.yawKi = 0.08;
pid.yawKd = 0.014;
pid.speedWeights = [1.15; 1.15; 0.85; 0.85];
pid.yawVector = [-1.15; 1.15; -0.85; 0.85];
sensor.speedNoiseStd = 0.03 / s.speed;
sensor.gyroNoiseStd = 0.005 * s.time;
end
