function result = simulate_tandem_orbit(options, rootDir, p, pid, sensor, model)
% The lead moves along world +x. The chase controls a circle in its frame.
cfg = orbitOptions(options, rootDir);
schedule = orbitFeedforward(cfg, p, pid, model);
result = runOrbit(cfg, schedule, p, pid, sensor, model);
m = result.metrics;
fprintf(['Orbit: %.2f laps, radius %.3f to %.3f m (RMSE %.3f m), ' ...
    'clearance >= %.3f m, %d overlap samples, sideslip %.1f deg\n'], ...
    m.orbits, m.radiusMin_m, m.radiusMax_m, m.radiusRMSE_m, ...
    m.nearestClearance_m, m.overlapSamples, m.meanBeta_deg);
if cfg.saveResults
    if ~isfolder(cfg.outputDir)
        mkdir(cfg.outputDir);
    end
    save(fullfile(cfg.outputDir, 'result.mat'), 'result');
    writetable(result.samples, fullfile(cfg.outputDir, 'timeseries.csv'));
    writetable(struct2table(m, 'AsArray', true), fullfile(cfg.outputDir, 'summary.csv'));
end
end


function cfg = orbitOptions(options, rootDir)
cfg = struct('leadProfile', "constant", 'leadSpeed', 0.36, ...
    'leadSpeedVariation', 0.24, 'leadSpeedPeriod', 5.50, ...
    'speedFeedforwardGain', 2.4, 'enableSpeedFeedforward', [], 'betaYawGain', 0, ...
    'targetGap', 1.35, 'tangentialSpeed', 2.44, ...
    'initialRadius', 1.60, 'initialPhase_deg', -25.0, 'betaDegrees', 26, ...
    'duration', 18, 'seed', 8101, 'saveResults', true, 'outputDir', "", ...
    'recordExecution', false, ...
    'bodyLength', 0.52, 'bodyWidth', 0.36, 'minClearance', 0.25);
for name = string(fieldnames(options))'
    if ~isfield(cfg, name)
        error('Unknown orbit option "%s".', name);
    end
    cfg.(name) = options.(name);
end
cfg.leadProfile = string(validatestring(char(string(cfg.leadProfile)), ...
    {'constant', 'variable'}));
if cfg.leadProfile == "variable" && ~isfield(options, 'leadSpeed')
    cfg.leadSpeed = 0.44;
end
if isempty(cfg.enableSpeedFeedforward)
    cfg.enableSpeedFeedforward = cfg.leadProfile == "variable";
end
validateattributes(cfg.leadSpeedVariation, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(cfg.leadSpeedPeriod, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(cfg.speedFeedforwardGain, {'numeric'}, {'scalar', 'nonnegative', 'finite'});
variation = (cfg.leadProfile == "variable") * cfg.leadSpeedVariation;
validateattributes(cfg.leadSpeed, {'numeric'}, {'scalar', 'finite', '>', variation});
validateattributes(cfg.tangentialSpeed, {'numeric'}, {'scalar', 'finite', ...
    '>', cfg.leadSpeed + variation});
validateattributes(cfg.duration, {'numeric'}, {'scalar', 'finite', '>=', 0.04});
validateattributes(cfg.seed, {'numeric'}, {'scalar', 'integer', 'nonnegative'});
validateattributes(cfg.betaDegrees, {'numeric'}, {'scalar', 'finite', '>', 15, '<', 45});
minimumRadius = hypot(cfg.bodyLength, cfg.bodyWidth) + cfg.minClearance;
validateattributes(cfg.targetGap, {'numeric'}, {'scalar', 'finite', '>', minimumRadius});
validateattributes(cfg.initialRadius, {'numeric'}, {'scalar', 'finite', '>', minimumRadius});
if strlength(cfg.outputDir) == 0
    cfg.outputDir = fullfile(rootDir, 'results_tandem_orbit');
    if cfg.leadProfile == "variable"
        cfg.outputDir = fullfile(cfg.outputDir, 'variable');
    end
end
end


function schedule = orbitFeedforward(cfg, p, pid, model)
% Trim the translating circle over phase and the range of lead velocities.
schedule.phase = linspace(0, 2*pi, 41)';
schedule.leadSpeed = cfg.leadSpeed;
if cfg.leadProfile == "variable"
    schedule.leadSpeed = cfg.leadSpeed + linspace(-1, 1, 5) * cfg.leadSpeedVariation;
end
schedule.torque = zeros(numel(schedule.phase), 4, numel(schedule.leadSpeed));
schedule.residual = zeros(numel(schedule.phase), numel(schedule.leadSpeed));
limit = tireTorqueLimit(p);
beta = -deg2rad(cfg.betaDegrees);
for j = 1:numel(schedule.leadSpeed)
    previous = [];
    if j > 1
        previous = schedule.torque(1, :, j-1)';
    end
    for i = 1:numel(schedule.phase)-1
        [v, a, yawRate, yawAcceleration] = orbitKinematics( ...
            cfg, schedule.phase(i), schedule.leadSpeed(j), 0, 0);
        speed = norm(v);
        speedRate = dot(v, a) / speed;
        target = [speedRate * cos(beta); speedRate * sin(beta); yawAcceleration];
        if ~isempty(previous)
            pid.legacyHoldFF = previous;
        end
        [torque, info] = model.equilibrium(p, speed * cos(beta), -beta, yawRate, ...
            pid, target, previous);
        previous = bound(torque, -limit, limit);
        schedule.torque(i, :, j) = previous';
        schedule.residual(i, j) = info.maxResidual;
    end
    schedule.torque(end, :, j) = schedule.torque(1, :, j);
    schedule.residual(end, j) = schedule.residual(1, j);
end
end


function torque = scheduledTorque(schedule, phase, leadSpeed)
speedCount = numel(schedule.leadSpeed);
phaseTorque = interp1(schedule.phase, reshape(schedule.torque, [], 4 * speedCount), phase);
torque = phaseTorque';
if speedCount > 1
    leadSpeed = bound(leadSpeed, schedule.leadSpeed(1), schedule.leadSpeed(end));
    torque = interp1(schedule.leadSpeed, reshape(phaseTorque, 4, [])', leadSpeed)';
end
end


function result = runOrbit(cfg, schedule, p, pid, sensor, model)
stream = RandStream('mt19937ar', 'Seed', cfg.seed);
dt = pid.dt;
t = (0:dt:cfg.duration)';
[leadX, leadSpeed, leadAccel, leadJerk] = leadMotion(cfg, t);
n = numel(t);
betaRef = -deg2rad(cfg.betaDegrees);
phi = deg2rad(cfg.initialPhase_deg);
[initialVelocity, ~, initialYawRate] = orbitKinematics( ...
    cfg, phi, leadSpeed(1), leadAccel(1), leadJerk(1));
initialSpeed = norm(initialVelocity);
x = [cfg.initialRadius * [cos(phi); sin(phi)]; ...
    atan2(initialVelocity(2), initialVelocity(1)) - betaRef; ...
    initialSpeed * cos(betaRef); initialSpeed * sin(betaRef); initialYawRate];
trim = scheduledTorque(schedule, mod(phi, 2*pi), leadSpeed(1));
trim = bound(trim, -model.torqueBounds(x), model.torqueBounds(x));
cmd = trim;
actual = trim;
[x, native] = tandem_plant_start(model, x, cmd, n);
previousSpeed = x(4);
previousYaw = x(6);
speedIntegral = 0;
yawIntegral = 0;
limit = tireTorqueLimit(p);
trimOptions = optimoptions('lsqnonlin', 'Display', 'off', ...
    'MaxIterations', 12, 'FunctionTolerance', 1e-5, 'OptimalityTolerance', 1e-5);

states = zeros(n, 6);
references = zeros(n, 3);
distance = zeros(n, 1);
angle = zeros(n, 1);
clearance = zeros(n, 1);
radialSpeed = zeros(n, 1);
torques = zeros(n, 4);
braking = false(n, 1);
if cfg.recordExecution
    execution = zeros(n, 32);
end
for k = 1:n
    offset = x(1:2)' - [leadX(k), 0];
    radius = norm(offset);
    phi = atan2(offset(2), offset(1));
    radial = [cos(phi), sin(phi)];
    tangent = [-radial(2), radial(1)];
    beta = atan2(x(5), x(4));
    course = x(3) + beta;
    speed = hypot(x(4), x(5));
    relativeVelocity = speed * [cos(course), sin(course)] - [leadSpeed(k), 0];
    radialRate = dot(radial, relativeVelocity);
    angularRate = dot(tangent, relativeVelocity) / max(radius, 0.05);
    [rectGap, overlap] = tandem_rectangle_clearance(offset, 0, x(3), cfg);
    closing = max(0, -radialRate);
    protect = overlap || rectGap <= cfg.minClearance + 0.45 * closing + closing^2 / 4;

    % Radial feedback holds center distance while the tangential command
    % advances the orbit. Adding lead velocity gives a world-frame reference.
    radialGain = 1.8;
    radialLimit = 0.60;
    rawRadialRef = -radialGain * (radius - cfg.targetGap);
    radialRef = bound(rawRadialRef, -radialLimit, radialLimit);
    radialAccelRef = -radialGain * radialRate * (abs(rawRadialRef) < radialLimit);
    angularRef = bound(angularRate, 0, 3.5);
    vgRef = [leadSpeed(k), 0] + cfg.tangentialSpeed * tangent + radialRef * radial;
    accelRef = [leadAccel(k), 0] + ...
        (radialAccelRef - angularRef * cfg.tangentialSpeed) * radial + ...
        angularRef * radialRef * tangent;
    speedRef = norm(vgRef);
    courseRef = atan2(vgRef(2), vgRef(1));
    kinematicYaw = cross2(vgRef, accelRef) / speedRef^2;
    headingCorrection = bound(2.6 * wrap(courseRef - betaRef - x(3)), -1.5, 1.5);
    yawRef = bound(kinematicYaw + headingCorrection + cfg.betaYawGain * wrap(beta - betaRef), ...
        -pid.maxAbsYawRate, pid.maxAbsYawRate);
    bodyRef = speedRef * (0.65 * cos(betaRef) + 0.35 * max(cos(beta), cosd(45)));
    previewPhase = mod(phi + 0.055 * angularRef, 2*pi);
    holdFF = scheduledTorque(schedule, previewPhase, leadSpeed(k));
    if ~protect && x(4) > 0.75 && abs(beta) < deg2rad(65)
        [~, ~, ~, yawAcceleration] = orbitKinematics( ...
            cfg, phi, leadSpeed(k), leadAccel(k), leadJerk(k));
        courseRate = kinematicYaw + bound(2.5 * wrap(courseRef - course), -1.2, 1.2);
        uRate = dot(vgRef, accelRef) / speedRef * cos(betaRef);
        if cfg.enableSpeedFeedforward
            uRate = uRate + cfg.speedFeedforwardGain * (bodyRef - x(4));
        end
        vRate = ((courseRate - x(6)) * speed^2 + x(5) * uRate) / x(4);
        trim = tandem_trim_feedforward(model, x, ...
            [uRate; vRate; yawAcceleration + 9.0 * (yawRef - x(6))], ...
            trim, holdFF, min(limit, model.torqueBounds(x)), trimOptions);
        holdFF = trim;
    end

    speedMeasured = max(0, x(4) + sensor.speedNoiseStd * randn(stream));
    yawMeasured = x(6) + sensor.gyroNoiseStd * randn(stream);
    [raw, speedError, yawError] = model.holdController( ...
        bodyRef, yawRef, speedMeasured, (speedMeasured - previousSpeed) / dt, ...
        yawMeasured, (yawMeasured - previousYaw) / dt, ...
        speedIntegral, yawIntegral, holdFF, pid.speedWeights, pid);
    if protect
        yawTrim = bound(pid.yawKp * yawError, -0.15, 0.15) * pid.yawVector;
        raw = -0.55 * bound(x(4) / 0.30, 0, 1) + yawTrim;
        speedIntegral = 0;
    else
        speedIntegral = bound(speedIntegral + dt * speedError, ...
            -pid.speedIntegralLimit, pid.speedIntegralLimit);
    end
    yawIntegral = bound(yawIntegral + dt * yawError, -pid.yawIntegralLimit, pid.yawIntegralLimit);
    previousSpeed = speedMeasured;
    previousYaw = yawMeasured;

    states(k, :) = x';
    references(k, :) = [speedRef, yawRef, betaRef];
    distance(k) = radius;
    angle(k) = phi;
    clearance(k) = rectGap;
    radialSpeed(k) = radialRate;
    braking(k) = protect;
    previousTorque = actual;
    [cmd, actual] = tandem_plant_command(model, raw, cmd, actual, pid, p, x);
    torques(k, :) = cmd';
    if cfg.recordExecution
        [Fx, Fy, util] = model.forces(x, actual);
        cap = model.torqueBounds(x);
        execution(k, :) = [raw', actual', cap', ((actual - previousTorque)/dt)', ...
            Fx', Fy', p.Fz', util'];
    end
    if k < n
        [x, observed] = tandem_plant_advance(model, x, cmd, actual, dt);
        if ~isempty(observed), native(k + 1, :) = observed; end
    end
end

angle = unwrap(angle);
radiusError = distance - cfg.targetGap;
beta = atan2d(states(:, 5), states(:, 4));
speed = vecnorm(states(:, 4:5), 2, 2);
tail = t >= max(0, t(end) - 5);
result.scenario = "orbit";
result.metrics = struct('duration_s', t(end), 'leadProfile', cfg.leadProfile, ...
    'leadSpeed_mps', cfg.leadSpeed, 'leadSpeedMin_mps', min(leadSpeed), ...
    'leadSpeedMax_mps', max(leadSpeed), 'leadAccelMin_mps2', min(leadAccel), ...
    'leadAccelMax_mps2', max(leadAccel), ...
    'leadTravel_m', leadX(end), 'orbits', (angle(end) - angle(1)) / (2*pi), ...
    'chaseSpeedMin_mps', min(speed), 'chaseSpeedMax_mps', max(speed), ...
    'radiusTarget_m', cfg.targetGap, 'radiusMin_m', min(distance), ...
    'radiusMax_m', max(distance), 'radiusRMSE_m', sqrt(mean(radiusError.^2)), ...
    'tailRadiusRMSE_m', sqrt(mean(radiusError(tail).^2)), ...
    'tailRadiusMin_m', min(distance(tail)), 'tailRadiusMax_m', max(distance(tail)), ...
    'nearestClearance_m', min(clearance), 'overlapSamples', nnz(clearance <= 0), ...
    'brakeSamples', nnz(braking), 'meanBeta_deg', mean(beta), ...
    'betaRMSE_deg', sqrt(mean((beta - rad2deg(betaRef)).^2)), ...
    'drifting_pct', 100 * mean(beta <= -15));
result.samples = table(t, leadX, zeros(n, 1), zeros(n, 1), ...
    leadSpeed, leadAccel, zeros(n, 1), states(:, 1), states(:, 2), states(:, 3), ...
    speed, states(:, 4), states(:, 5), states(:, 6), states(:, 1) - leadX, ...
    states(:, 2), distance, radiusError, radialSpeed, angle, clearance, beta, ...
    rad2deg(references(:, 3)), references(:, 1), references(:, 2), braking, ...
    torques(:, 1), torques(:, 2), torques(:, 3), torques(:, 4), 'VariableNames', ...
    {'time_s', 'leadX_m', 'leadY_m', 'leadYaw_rad', 'leadSpeed_mps', ...
    'leadAccel_mps2', 'leadYawRate_radps', ...
    'chaseX_m', 'chaseY_m', 'chaseYaw_rad', 'chaseSpeed_mps', 'chaseBodySpeed_mps', ...
    'chaseLateralSpeed_mps', 'chaseYawRate_radps', 'relativeX_m', 'relativeY_m', ...
    'gap_m', 'radiusError_m', 'radialSpeed_mps', 'orbitAngle_rad', 'clearance_m', ...
    'beta_deg', 'betaTarget_deg', 'chaseSpeedTarget_mps', 'chaseYawTarget_radps', ...
    'safetyBrake', 'FL_Nm', 'FR_Nm', 'RL_Nm', 'RR_Nm'});
phase = linspace(0, 2*pi, 361)';
result.route = cfg.targetGap * [cos(phase), sin(phase)];
result.schedule = schedule;
result.config = cfg;
if ~isempty(model.plant)
    result.native = array2table(native, 'VariableNames', cellstr(model.plant.exportNames));
end
if cfg.recordExecution
    wheel = ["FL", "FR", "RL", "RR"];
    names = ["raw_"+wheel+"_Nm", "actual_"+wheel+"_Nm", "cap_"+wheel+"_Nm", ...
        "rate_"+wheel+"_Nmps", "Fx_"+wheel+"_N", "Fy_"+wheel+"_N", ...
        "Fz_"+wheel+"_N", "util_"+wheel];
    result.execution = addvars(array2table(execution, 'VariableNames', cellstr(names)), ...
        t, 'Before', 1, 'NewVariableNames', 'time_s');
end
end


function [position, speed, acceleration, jerk] = leadMotion(cfg, t)
position = cfg.leadSpeed * t;
speed = cfg.leadSpeed + zeros(size(t));
acceleration = zeros(size(t));
jerk = zeros(size(t));
if cfg.leadProfile == "variable"
    % Integrate the speed profile analytically along the world x axis.
    omega = 2 * pi / cfg.leadSpeedPeriod;
    fast = 2.1 * omega;
    a = 0.80 * cfg.leadSpeedVariation;
    b = 0.20 * cfg.leadSpeedVariation;
    position = position + a/omega * (1 - cos(omega*t)) + b/fast * (1 - cos(fast*t));
    speed = speed + a * sin(omega*t) + b * sin(fast*t);
    acceleration = a*omega * cos(omega*t) + b*fast * cos(fast*t);
    jerk = -a*omega^2 * sin(omega*t) - b*fast^2 * sin(fast*t);
end
end


function [velocity, acceleration, yawRate, yawAcceleration] = orbitKinematics( ...
        cfg, phase, leadSpeed, leadAccel, leadJerk)
radial = [cos(phase), sin(phase)];
tangent = [-radial(2), radial(1)];
omega = cfg.tangentialSpeed / cfg.targetGap;
velocity = [leadSpeed, 0] + cfg.tangentialSpeed * tangent;
acceleration = [leadAccel, 0] - omega * cfg.tangentialSpeed * radial;
jerk = [leadJerk, 0] - omega^2 * cfg.tangentialSpeed * tangent;
speedSquared = dot(velocity, velocity);
yawRate = cross2(velocity, acceleration) / speedSquared;
yawAcceleration = (cross2(velocity, jerk) - ...
    2 * yawRate * dot(velocity, acceleration)) / speedSquared;
end


function limit = tireTorqueLimit(p)
limit = min(p.motorTorqueMax, 0.995 * p.mu * p.Fz * p.wheelRadius);
end


function z = cross2(a, b)
z = a(1) * b(2) - a(2) * b(1);
end


function y = wrap(x)
y = atan2(sin(x), cos(x));
end


function y = bound(x, low, high)
y = min(max(x, low), high);
end
