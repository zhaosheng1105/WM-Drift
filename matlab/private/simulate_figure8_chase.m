function result = simulate_figure8_chase(options, rootDir, p, pid, sensor, model)
% Ground-truth localization for the follow loop, original speed/yaw PID below it.
arguments
    options (1,1) struct
    rootDir (1,:) char
    p (1,1) struct
    pid (1,1) struct
    sensor (1,1) struct
    model (1,1) struct
end

cfg = defaults(options, rootDir);
p.motorTorqueSlew = p.motorTorqueSlew * cfg.motorSlewScale;
route = figureEight(cfg);
if isempty(cfg.cachedSchedule)
    schedule = feedforwardSchedule(cfg, route, p, pid, model);
else
    schedule = cfg.cachedSchedule;
end
if isfield(cfg.phase2, 'engine') && cfg.phase2.engine
    result = chase_closed_loop(cfg, route, schedule, p, pid, sensor, model);
else
    result = runScenario(cfg, route, schedule, p, pid, sensor, model);
end
m = result.metrics;
distanceScale = 1;
if isempty(model.plant) && isfield(cfg.phase2, 'nativeTire') && ~isempty(cfg.phase2.nativeTire)
    distanceScale = cfg.phase2.nativeTire.vehicle.scale.length;
end
fprintf(['%s: gap %.2f to %.2f m (RMSE %.3f m), clearance >= %.2f m, ' ...
    '%d overlap samples, %d braking samples, hold |beta| %.1f deg\n'], ...
    cfg.profile, m.gapMin_m * distanceScale, m.gapMax_m * distanceScale, ...
    m.gapRMSE_m * distanceScale, m.nearestClearance_m * distanceScale, ...
    m.overlapSamples, m.brakeSamples, m.holdBetaMeanAbs_deg);
if m.leadGripUtilizationMax > 1
    warning('Chase:LeadGripLimit', ...
        'This lead speed profile exceeds the configured grip limit.');
end
if cfg.saveResults
    exportResults(result, cfg.outputDir);
end
end


function cfg = defaults(options, rootDir)
cfg = struct('profile', "variable", 'duration', 32, 'targetGap', 1.35, ...
    'seed', 7001, 'saveResults', true, 'outputDir', "", ...
    'radius', 1.24, 'betaDegrees', 26, 'switchHalfLength', 1.96, 'startStation', 1.65, ...
    'bodyLength', 0.52, 'bodyWidth', 0.36, 'minClearance', 0.25, ...
    'minSpeed', 1.75, 'maxSpeed', 2.96, 'brakingDecel', 2.0, ...
    'gapGain', 1.05, 'stationGain', 0.55, 'closingGain', 0.40, ...
    'headingGain', 2.6, 'crossTrackGain', 1.7, 'leadMu', 0.90, ...
    'leadMeanSpeed', 2.52, 'leadVariation', 0.29, 'feedforwardPreview', 0.055, ...
    'speedRefFilter', 0.15, 'actualBetaWeight', 0.35, 'progressSpeedWeight', 0.65, ...
    'speedFeedforwardGain', 0, 'betaYawGain', 0, ...
    'decelPreview_s', 0, 'phase2', struct(), ...
    'slowdownDepth', 0.53, 'slowdownCenter_s', 8.5, 'slowdownWidth_s', 0.75, ...
    'initialGap', [], 'motorSlewScale', 1, 'recordExecution', false, ...
    'cachedSchedule', [], 'dynamicTrim', true, ...
    'cornerSmoothing', 0.62, 'crossoverSpeedDrop', 0.34, ...
    'yawResponseGain', 9.0, 'betaSwitchAdvance', 0.22, ...
    'leadSpeedProfile', [], 'leadPulsePasses', [], 'leadDwell', [], ...
    'chaseLateralBudget_mps2', inf, 'chasePreview_s', 0, 'devWrench', 0);
names = fieldnames(options);
for i = 1:numel(names)
    name = names{i};
    if ~isfield(cfg, name)
        error('Unknown chase option "%s".', name);
    end
    cfg.(name) = options.(name);
end
cfg.profile = string(validatestring(char(string(cfg.profile)), ...
    {'variable', 'slowdown'}));
validateattributes(cfg.duration, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(cfg.targetGap, {'numeric'}, {'scalar', 'finite', ...
    '>', hypot(cfg.bodyLength, cfg.bodyWidth) + cfg.minClearance});
validateattributes(cfg.targetGap, {'numeric'}, {'<', pi * cfg.radius / 2});
validateattributes(cfg.seed, {'numeric'}, {'scalar', 'integer', 'nonnegative'});
validateattributes(cfg.leadMeanSpeed, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(cfg.leadVariation, {'numeric'}, {'scalar', 'nonnegative', 'finite'});
validateattributes(cfg.slowdownDepth, {'numeric'}, {'scalar', 'nonnegative', 'finite'});
validateattributes(cfg.slowdownCenter_s, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(cfg.slowdownWidth_s, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(cfg.decelPreview_s, {'numeric'}, {'scalar', 'nonnegative', 'finite'});
validateattributes(cfg.motorSlewScale, {'numeric'}, {'scalar', '>', 0, '<=', 1});
if ~isempty(cfg.initialGap)
    validateattributes(cfg.initialGap, {'numeric'}, {'scalar', 'positive', 'finite'});
end
brakeDip = (cfg.profile == "slowdown") * cfg.slowdownDepth;
if cfg.leadMeanSpeed <= cfg.leadVariation + cfg.crossoverSpeedDrop + brakeDip
    error('The lead speed profile must remain positive.');
end
if strlength(cfg.outputDir) == 0
    cfg.outputDir = fullfile(rootDir, 'results_figure8_chase', cfg.profile);
end
end


function route = figureEight(cfg)
% Round the joins of two tangent circles, then sample by true arc length.
n = 600;
angle = (0:n-1)' * (2 * pi / n);
circle = cfg.radius * [sin(angle), 1 - cos(angle)];
points = [circle; circle .* [1, -1]];
sigma = cfg.cornerSmoothing * n / (2 * pi);
halfWindow = ceil(3 * sigma);
weights = exp(-0.5 * ((-halfWindow:halfWindow)' / sigma).^2);
points = conv2([points(end-halfWindow+1:end, :); points; ...
    points(1:halfWindow, :)], weights / sum(weights), 'valid');
points = [points; points(1, :)];
station = [0; cumsum(vecnorm(diff(points), 2, 2))];
route.length = station(end);
route.step = route.length / (2 * n);
route.points = interp1(station, points, (0:2*n-1)' * route.step);
next = circshift(route.points, -1, 1);
prev = circshift(route.points, 1, 1);
delta = (next - prev) / (2 * route.step);
second = (next + prev - 2 * route.points) / route.step^2;
route.tangents = delta ./ vecnorm(delta, 2, 2);
route.curvature = (delta(:, 1) .* second(:, 2) - ...
    delta(:, 2) .* second(:, 1)) ./ vecnorm(delta, 2, 2).^3;
route.curvature = (circshift(route.curvature, 2) + 2 * circshift(route.curvature, 1) + ...
    3 * route.curvature + 2 * circshift(route.curvature, -1) + ...
    circshift(route.curvature, -2)) / 9;
route.halfLength = route.length / 2;
end


function [position, tangent, curvature] = sampleRoute(route, station)
sample = mod(station, route.length) / route.step;
lower = floor(sample);
fraction = sample - lower;
count = size(route.points, 1);
i = mod(lower, count) + 1;
j = mod(lower + 1, count) + 1;
position = (1 - fraction) * route.points(i, :) + fraction * route.points(j, :);
tangent = (1 - fraction) * route.tangents(i, :) + fraction * route.tangents(j, :);
curvature = (1 - fraction) * route.curvature(i) + fraction * route.curvature(j);
end


function station = projectRoute(route, position, guess)
% A local projection keeps the lap identity at the figure-eight crossing.
center = round(guess / route.step);
indices = center + (-ceil(0.55 / route.step):ceil(0.55 / route.step));
points = route.points(mod(indices, size(route.points, 1)) + 1, :);
[~, closest] = min(sum((points - position).^2, 2));
index = indices(closest);
station = index * route.step;
[point, tangent] = sampleRoute(route, station);
station = station + bound(dot(position - point, tangent), -route.step, route.step);
end


function schedule = feedforwardSchedule(cfg, route, p, pid, model)
% Use the existing tire-force equations to schedule the PID feedforward.
% Each trim follows a constant progress speed. The PID rejects speed changes.
schedule.speed = linspace(cfg.minSpeed, cfg.maxSpeed, 9);
trimHalfLength = cfg.switchHalfLength + abs(cfg.betaSwitchAdvance) + 0.20;
schedule.station = linspace(-trimHalfLength, trimHalfLength, 41)';
schedule.torque = zeros(numel(schedule.station), numel(schedule.speed), 4);
schedule.residual = zeros(numel(schedule.station), numel(schedule.speed));
for i = numel(schedule.speed):-1:1
    speed = schedule.speed(i);
    previous = [];
    for j = numel(schedule.station):-1:1
        s = schedule.station(j);
        [beta, betaGradient, betaSecond] = driftReference(route, s, cfg);
        [~, ~, kappa] = sampleRoute(route, s);
        [~, ~, ahead] = sampleRoute(route, s + 0.045);
        [~, ~, behind] = sampleRoute(route, s - 0.045);
        target = speed^2 * [-sin(beta) * betaGradient; ...
            cos(beta) * betaGradient; (ahead - behind) / 0.09 - betaSecond];
        if j == numel(schedule.station) && i < numel(schedule.speed)
            previous = reshape(schedule.torque(j, i + 1, :), 4, 1);
        end
        if ~isempty(previous)
            pid.legacyHoldFF = previous;
        end
        [tau, info] = model.equilibrium(p, speed * cos(beta), -beta, ...
            speed * (kappa - betaGradient), pid, target, previous);
        % The relevant authority is at the tire limit even if the optimizer
        % asks for a slightly larger motor torque.
        tireTorque = 0.995 * p.mu * p.Fz * p.wheelRadius;
        previous = bound(tau, -tireTorque, tireTorque);
        schedule.torque(j, i, :) = reshape(previous, 1, 1, 4);
        schedule.residual(j, i) = info.maxResidual;
    end
end
end


function result = runScenario(cfg, route, schedule, p, pid, sensor, model)
stream = RandStream('mt19937ar', 'Seed', cfg.seed);
dt = pid.dt;
time = (0:dt:cfg.duration)';
n = numel(time);
arcGap = 2 * cfg.radius * asin(cfg.targetGap / (2 * cfg.radius));
chaseS = cfg.startStation;
leadS = chaseS + arcGap;
[point, tangent] = sampleRoute(route, chaseS);
if ~isempty(cfg.initialGap)
    gapResidual = @(s) norm(sampleRoute(route, s) - point) - cfg.initialGap;
    bracket = [chaseS, chaseS + route.halfLength / 2];
    if gapResidual(bracket(2)) < 0
        error('Chase:InitialGapOutOfRange', 'Initial gap falls outside the same-lobe search.');
    end
    leadS = fzero(gapResidual, bracket);
end
startSpeed = leadSpeed(0, leadS, route, cfg);
[betaRef, betaGradient] = driftReference(route, chaseS, cfg);
[~, ~, curvature] = sampleRoute(route, chaseS);
initialCourse = atan2(tangent(2), tangent(1));
x = [point'; initialCourse - betaRef; startSpeed * cos(betaRef); ...
    startSpeed * sin(betaRef); startSpeed * (curvature - betaGradient)];
cmd = scheduledTorque(schedule, route, startSpeed, chaseS);
cmd = bound(cmd, -model.torqueBounds(x), model.torqueBounds(x));
actual = cmd;
[x, native] = tandem_plant_start(model, x, cmd, n);
previousSpeed = x(4);
previousYaw = x(6);
speedIntegral = 0;
yawIntegral = 0;
previousLobe = floor(chaseS / route.halfLength);
referenceSpeed = startSpeed;
trim = cmd;
tireTorque = 0.995 * p.mu * p.Fz * p.wheelRadius;
trimOptions = optimoptions('lsqnonlin', 'Display', 'off', ...
    'MaxIterations', 12, 'FunctionTolerance', 1e-5, 'OptimalityTolerance', 1e-5);

leadHistory = zeros(n, 5);
chaseHistory = zeros(n, 6);
torque = zeros(n, 4);
distance = zeros(n, 1);
clearance = zeros(n, 1);
crossTrack = zeros(n, 1);
chaseStation = zeros(n, 1);
betaTarget = zeros(n, 1);
targetSpeed = zeros(n, 1);
yawTarget = zeros(n, 1);
leadAccel = zeros(n, 2);
brakeActive = false(n, 1);
if cfg.recordExecution
    execution = zeros(n, 47);
end
for k = 1:n
    t = time(k);
    [leaderSpeed, leaderAccel] = leadSpeed(t, leadS, route, cfg);
    [leaderPos, leadTangent, leadCurvature] = sampleRoute(route, leadS);
    leaderYaw = atan2(leadTangent(2), leadTangent(1));
    chaseSpeed = hypot(x(4), x(5));
    beta = atan2(x(5), x(4));
    course = x(3) + beta;
    position = x(1:2)';
    chaseS = projectRoute(route, position, chaseS);
    [pathPos, pathTangent, curvature] = sampleRoute(route, chaseS);
    trackError = dot(position - pathPos, [-pathTangent(2), pathTangent(1)]);
    pathCourse = atan2(pathTangent(2), pathTangent(1));
    [betaRef, betaGradient, betaSecond] = driftReference(route, chaseS, cfg);

    % Combine center distance with signed progress, so the crossing cannot
    % make the chase car mistake the opposite branch for the lead car.
    offset = leaderPos - position;
    gap = norm(offset);
    relativeVelocity = leaderSpeed * leadTangent - chaseSpeed * [cos(course), sin(course)];
    gapRate = dot(offset, relativeVelocity) / max(gap, 0.01);
    closingSpeed = max(0, -gapRate);
    stationGap = leadS - chaseS;
    % Optional reference experiment. The predictor uses only current states.
    leadSpeedRef = leaderSpeed;
    predictedGap = gap;
    if cfg.decelPreview_s > 0 && leaderAccel < 0
        peakGradient = max(eps, abs(deg2rad(cfg.betaDegrees)) * 15 / (8 * cfg.switchHalfLength));
        switchActivity = min(1, abs(betaGradient) / peakGradient);
        preview = cfg.decelPreview_s * (0.25 + 0.75 * switchActivity);
        leadSpeedRef = max(0, leaderSpeed + preview * leaderAccel);
        predictedGap = gap + preview * gapRate;
    end
    requestedSpeed = leadSpeedRef + cfg.gapGain * (predictedGap - cfg.targetGap) + ...
        cfg.stationGain * (stationGap - arcGap) + cfg.closingGain * gapRate;
    requestedSpeed = bound(requestedSpeed, cfg.minSpeed, cfg.maxSpeed);
    referenceSpeed = referenceSpeed + (requestedSpeed - referenceSpeed) * ...
        dt / (cfg.speedRefFilter + dt);
    [rectGap, overlap] = tandem_rectangle_clearance(offset, leaderYaw, x(3), cfg);
    % Include one torque slew reversal plus motor lag before peak braking.
    brakingDistance = 0.45 * closingSpeed + closingSpeed^2 / (2 * cfg.brakingDecel);
    protect = overlap || rectGap <= cfg.minClearance + brakingDistance || ...
        stationGap <= 0;

    courseRef = pathCourse - atan2(cfg.crossTrackGain * trackError, ...
        max(chaseSpeed, 0.75));
    headingError = wrap(courseRef - betaRef - x(3));
    yawFeedback = bound(cfg.headingGain * headingError, -1.5, 1.5);
    progressSpeed = chaseSpeed * cos(course - pathCourse) / ...
        max(0.70, 1 - curvature * trackError);
    yawFeedforwardSpeed = (1 - cfg.progressSpeedWeight) * referenceSpeed + ...
        cfg.progressSpeedWeight * bound(progressSpeed, cfg.minSpeed, cfg.maxSpeed);
    referenceYaw = bound((curvature - betaGradient) * yawFeedforwardSpeed + ...
        yawFeedback + cfg.betaYawGain * wrap(beta - betaRef), ...
        -pid.maxAbsYawRate, pid.maxAbsYawRate);
    bodySpeedRef = referenceSpeed * ((1 - cfg.actualBetaWeight) * cos(betaRef) + ...
        cfg.actualBetaWeight * max(cos(beta), cosd(45)));
    speedMeasured = max(0, x(4) + sensor.speedNoiseStd * randn(stream));
    yawMeasured = x(6) + sensor.gyroNoiseStd * randn(stream);
    weights = pid.speedWeights;
    if betaRef > 0
        weights = weights([2 1 4 3]);
    end
    feedforwardStation = chaseS + cfg.feedforwardPreview * chaseSpeed;
    holdFF = scheduledTorque(schedule, route, referenceSpeed, feedforwardStation);
    targetRate = nan(3, 1);
    trimStatus = nan(1, 2);
    if cfg.dynamicTrim && x(4) > 0.75 && abs(beta) < deg2rad(65) && ~protect
        [~, ~, ahead] = sampleRoute(route, chaseS + 0.045);
        [~, ~, behind] = sampleRoute(route, chaseS - 0.045);
        courseRate = curvature * yawFeedforwardSpeed + ...
            bound(2.5 * wrap(courseRef - course), -1.2, 1.2);
        uRate = leaderAccel * cos(betaRef) - ...
            referenceSpeed^2 * sin(betaRef) * betaGradient + ...
            cfg.speedFeedforwardGain * (bodySpeedRef - x(4));
        vRate = ((courseRate - x(6)) * chaseSpeed^2 + x(5) * uRate) / x(4);
        yawRateChange = ((ahead - behind) / 0.09 - betaSecond) * ...
            yawFeedforwardSpeed^2 + (curvature - betaGradient) * leaderAccel + ...
            cfg.yawResponseGain * (referenceYaw - x(6));
        targetRate = [uRate; vRate; yawRateChange];
        bounds = min(tireTorque, model.torqueBounds(x));
        if cfg.recordExecution
            [trim, trimStatus] = tandem_trim_feedforward(model, x, targetRate, ...
                trim, holdFF, bounds, trimOptions);
        else
            trim = tandem_trim_feedforward(model, x, targetRate, trim, holdFF, ...
                bounds, trimOptions);
        end
        holdFF = trim;
    end
    lobe = floor(chaseS / route.halfLength);
    if lobe ~= previousLobe
        yawIntegral = 0;
        previousLobe = lobe;
    end
    [raw, speedError, yawError] = model.holdController( ...
        bodySpeedRef, referenceYaw, speedMeasured, (speedMeasured - previousSpeed) / dt, ...
        yawMeasured, (yawMeasured - previousYaw) / dt, ...
        speedIntegral, yawIntegral, holdFF, weights, pid);
    if protect
        % Keep the yaw correction while overriding drive with equal braking.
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

    leadHistory(k, :) = [leaderPos, leaderYaw, leaderSpeed, leadS];
    chaseHistory(k, :) = x';
    distance(k) = gap;
    clearance(k) = rectGap;
    crossTrack(k) = trackError;
    chaseStation(k) = chaseS;
    betaTarget(k) = betaRef;
    targetSpeed(k) = referenceSpeed;
    yawTarget(k) = referenceYaw;
    leadAccel(k, :) = [leaderAccel, leaderSpeed^2 * leadCurvature];
    brakeActive(k) = protect;
    previousCommand = cmd;
    previousTorque = actual;
    [cmd, actual] = tandem_plant_command(model, raw, cmd, actual, pid, p, x);
    torque(k, :) = cmd';
    if cfg.recordExecution
        [Fx, Fy, utilization] = model.forces(x, actual);
        achieved = model.bodyDerivative(x, actual);
        softwareCap = min(model.torqueBounds(x), pid.softwareTorqueMax);
        limited = bound(raw, -softwareCap, softwareCap);
        commandLimited = abs(limited - previousCommand) > pid.commandSlew * dt + 1e-10;
        motorLimited = abs(cmd - previousTorque) > p.motorTorqueSlew * p.motorTimeConstant + 1e-10;
        execution(k, :) = [gapRate, raw', actual', softwareCap', ((actual - previousTorque)/dt)', ...
            Fx', Fy', p.Fz', utilization', (achieved(4:6) - targetRate)', ...
            trimStatus, commandLimited', motorLimited', norm(raw - limited, inf)];
    end
    if k < n
        [x, observed] = tandem_plant_advance(model, x, cmd, actual, dt);
        if ~isempty(observed), native(k + 1, :) = observed; end
        predictedStation = leadS + dt * leaderSpeed;
        leadS = leadS + dt / 2 * (leaderSpeed + ...
            leadSpeed(t + dt, predictedStation, route, cfg));
    end
end

measuredBeta = atan2(chaseHistory(:, 5), chaseHistory(:, 4));
isHold = abs(betaTarget) >= deg2rad(0.9 * cfg.betaDegrees);
followsDrifting = abs(measuredBeta) >= deg2rad(15) & measuredBeta .* betaTarget > 0;
chaseV = vecnorm(chaseHistory(:, 4:5), 2, 2);
holdSpeedMedian = median(chaseV(isHold));
lowSpeedHold = isHold & chaseV <= holdSpeedMedian;
highSpeedHold = isHold & chaseV > holdSpeedMedian;
gapError = distance - cfg.targetGap;
result.metrics = struct('profile', cfg.profile, ...
    'leadSpeedMin_mps', min(leadHistory(:, 4)), ...
    'leadSpeedMax_mps', max(leadHistory(:, 4)), ...
    'leadMaxDecel_mps2', max(-leadAccel(:, 1)), ...
    'leadGripUtilizationMax', max(vecnorm(leadAccel, 2, 2)) / (cfg.leadMu * p.g), ...
    'leadFigureEights', (leadHistory(end, 5) - leadHistory(1, 5)) / route.length, ...
    'chaseFigureEights', (chaseStation(end) - chaseStation(1)) / route.length, ...
    'gapMin_m', min(distance), 'gapMax_m', max(distance), ...
    'gapRMSE_m', sqrt(mean(gapError.^2)), ...
    'gapWithin15cm_pct', 100 * mean(abs(gapError) <= 0.15), ...
    'minStationGap_m', min(leadHistory(:, 5) - chaseStation), ...
    'nearestClearance_m', min(clearance), 'overlapSamples', nnz(clearance <= 0), ...
    'brakeSamples', nnz(brakeActive), ...
    'crossTrackRMSE_m', sqrt(mean(crossTrack.^2)), ...
    'holdBetaMeanAbs_deg', mean(abs(rad2deg(measuredBeta(isHold)))), ...
    'holdSpeedMedian_mps', holdSpeedMedian, ...
    'holdBetaLowSpeedMeanAbs_deg', mean(abs(rad2deg(measuredBeta(lowSpeedHold)))), ...
    'holdBetaHighSpeedMeanAbs_deg', mean(abs(rad2deg(measuredBeta(highSpeedHold)))), ...
    'holdDrifting_pct', 100 * mean(followsDrifting(isHold)));
result.samples = table(time, leadHistory(:, 1), leadHistory(:, 2), leadHistory(:, 3), ...
    leadHistory(:, 4), leadHistory(:, 5), leadAccel(:, 1), ...
    leadAccel(:, 2) ./ leadHistory(:, 4), chaseHistory(:, 1), chaseHistory(:, 2), ...
    chaseHistory(:, 3), chaseV, chaseHistory(:, 4), chaseHistory(:, 6), chaseStation, ...
    distance, clearance, crossTrack, rad2deg(measuredBeta), rad2deg(betaTarget), ...
    targetSpeed, yawTarget, brakeActive, torque(:, 1), torque(:, 2), torque(:, 3), ...
    torque(:, 4), 'VariableNames', {'time_s', 'leadX_m', 'leadY_m', 'leadYaw_rad', ...
    'leadSpeed_mps', 'leadStation_m', 'leadAccel_mps2', 'leadYawRate_radps', ...
    'chaseX_m', 'chaseY_m', 'chaseYaw_rad', ...
    'chaseSpeed_mps', 'chaseBodySpeed_mps', 'chaseYawRate_radps', 'chaseStation_m', ...
    'gap_m', 'clearance_m', 'crossTrack_m', 'beta_deg', 'betaTarget_deg', ...
    'chaseSpeedTarget_mps', 'chaseYawTarget_radps', 'safetyBrake', ...
    'FL_Nm', 'FR_Nm', 'RL_Nm', 'RR_Nm'});
result.route = route.points;
result.schedule = schedule;
result.config = cfg;
if ~isempty(model.plant)
    result.native = array2table(native, 'VariableNames', cellstr(model.plant.exportNames));
end
if cfg.recordExecution
    wheel = ["FL", "FR", "RL", "RR"];
    names = ["gapRate_mps", "raw_" + wheel + "_Nm", ...
        "actual_" + wheel + "_Nm", "cap_" + wheel + "_Nm", "rate_" + wheel + "_Nmps", ...
        "Fx_" + wheel + "_N", "Fy_" + wheel + "_N", "Fz_" + wheel + "_N", "util_" + wheel, ...
        "uRateResidual_mps2", "vRateResidual_mps2", "rRateResidual_radps2", ...
        "trimExitFlag", "trimTime_s", "commandSlew_" + wheel, ...
        "motorSlew_" + wheel, "motorCommandClip_Nm"];
    result.execution = addvars(array2table(execution, 'VariableNames', cellstr(names)), ...
        time, 'Before', 1, 'NewVariableNames', 'time_s');
end
end


function [speed, acceleration] = leadSpeed(t, station, route, cfg)
if ~isempty(cfg.leadDwell)
    [speed, acceleration] = leader_dwell_speed(t, cfg.leadDwell);
    return
end
slow = 2 * pi / 6.7;
fast = 2 * pi / 3.23;
speed = cfg.leadMeanSpeed + cfg.leadVariation * ...
    (0.73 * sin(slow * t) + 0.27 * sin(fast * t));
acceleration = cfg.leadVariation * ...
    (0.73 * slow * cos(slow * t) + 0.27 * fast * cos(fast * t));
distanceToJoin = station - round(station / route.halfLength) * route.halfLength;
joinScale = 0.20 * route.halfLength;
joinDip = cfg.crossoverSpeedDrop * exp(-0.5 * (distanceToJoin / joinScale)^2);
speed = speed - joinDip;
if cfg.profile == "slowdown"
    phase = (t - cfg.slowdownCenter_s) / cfg.slowdownWidth_s;
    dip = cfg.slowdownDepth * exp(-0.5 * phase.^2);
    speed = speed - dip;
    acceleration = acceleration + dip * phase / cfg.slowdownWidth_s;
end
acceleration = acceleration + joinDip * distanceToJoin / joinScale^2 * speed;
end


function [beta, gradient, second] = driftReference(route, station, cfg)
half = route.halfLength;
station = station + cfg.betaSwitchAdvance;
crossing = round(station / half);
direction = 1 - 2 * mod(crossing, 2);
q = bound((station - crossing * half) / cfg.switchHalfLength, -1, 1);
level = -deg2rad(cfg.betaDegrees) * direction;
beta = level * q * (15 - 10 * q^2 + 3 * q^4) / 8;
gradient = level * (15 / 8) * (1 - q^2)^2 / cfg.switchHalfLength;
second = -level * (15 / 2) * q * (1 - q^2) / cfg.switchHalfLength^2;
end


function torque = scheduledTorque(schedule, route, speed, station)
speed = bound(speed, schedule.speed(1), schedule.speed(end));
crossing = round(station / route.halfLength);
station = bound(station - crossing * route.halfLength, ...
    schedule.station(1), schedule.station(end));
torque = zeros(4, 1);
for wheel = 1:4
    torque(wheel) = interp2(schedule.speed, schedule.station, ...
        schedule.torque(:, :, wheel), speed, station);
end
if mod(crossing, 2) == 1
    torque = torque([2 1 4 3]);
end
end


function exportResults(result, outputDir)
if ~isfolder(outputDir)
    mkdir(outputDir);
end
save(fullfile(outputDir, 'result.mat'), 'result');
writetable(result.samples, fullfile(outputDir, 'timeseries.csv'));
writetable(struct2table(result.metrics, 'AsArray', true), fullfile(outputDir, 'summary.csv'));

data = result.samples;
leadColor = [0.12, 0.38, 0.64];
chaseColor = [0.82, 0.29, 0.15];
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1150 810]);
layout = tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile(layout);
plot(result.route(:, 1), result.route(:, 2), ':', 'Color', [0.45, 0.45, 0.45], ...
    'LineWidth', 1.6);
hold on;
plot(data.chaseX_m, data.chaseY_m, 'Color', chaseColor, 'LineWidth', 1.2);
plot(data.leadX_m, data.leadY_m, '--', 'Color', leadColor, 'LineWidth', 1.25);
[~, frame] = min(abs(data.time_s - min(0.8, data.time_s(end))));
drawFootprint(data.leadX_m(frame), data.leadY_m(frame), data.leadYaw_rad(frame), ...
    result.config, leadColor);
drawFootprint(data.chaseX_m(frame), data.chaseY_m(frame), data.chaseYaw_rad(frame), ...
    result.config, chaseColor);
axis equal; grid on;
xlabel('x (m)'); ylabel('y (m)');
legend('Reference', 'Chase / drift', 'Lead / grip', 'Location', 'best');
title(sprintf('Body outlines at %.1f s', data.time_s(frame)));
nexttile(layout);
plot(data.time_s, data.gap_m, data.time_s, data.clearance_m, 'LineWidth', 1.25);
yline(result.config.targetGap, ':k');
yline(result.config.minClearance, ':r');
grid on; xlabel('Time (s)'); ylabel('Distance (m)');
legend('Center gap', 'Body clearance lower bound', 'Target gap', ...
    'Clearance threshold', 'Location', 'best');
nexttile(layout);
plot(data.time_s, data.leadSpeed_mps, data.time_s, data.chaseSpeed_mps, ...
    data.time_s, data.chaseSpeedTarget_mps, ':', 'LineWidth', 1.25);
grid on; xlabel('Time (s)'); ylabel('Ground speed (m/s)');
legend('Lead', 'Chase', 'Chase reference', 'Location', 'best');
nexttile(layout);
plot(data.time_s, data.beta_deg, data.time_s, data.betaTarget_deg, '--', 'LineWidth', 1.25);
grid on; xlabel('Time (s)'); ylabel('Chase sideslip (deg)');
legend('Actual', 'Reference', 'Location', 'best');
title(layout, "Figure-eight tandem drift | " + result.config.profile);
exportgraphics(fig, fullfile(outputDir, 'overview.png'), 'Resolution', 180);
close(fig);
end


function drawFootprint(x, y, yaw, cfg, color)
shape = 0.5 * [cfg.bodyLength * [1; -1; -1; 1], cfg.bodyWidth * [1; 1; -1; -1]];
rotation = [cos(yaw), sin(yaw); -sin(yaw), cos(yaw)];
body = shape * rotation + [x, y];
patch(body(:, 1), body(:, 2), color, 'FaceAlpha', 0.25, ...
    'EdgeColor', color, 'LineWidth', 1.5, 'HandleVisibility', 'off');
end


function value = wrap(value)
value = atan2(sin(value), cos(value));
end


function value = bound(value, low, high)
value = min(max(value, low), high);
end
