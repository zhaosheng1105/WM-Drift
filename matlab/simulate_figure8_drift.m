function result = simulate_figure8_drift(mode, chaseOptions, platform, runtimePlant)
%SIMULATE_FIGURE8_DRIFT Design and validate a two-circle drift manoeuvre.
%
% Open-beta modes use only the hardware-proven feedback signals: body-x
% odometry speed and IMU yaw rate. Beta is then diagnostic/scoring only and
% cannot change yaw reference, hold feedforward, or wheel torque.
%
% Sequence:
%   calibrate -> accelerate -> pulse 1 -> hold circle 1 for two laps
%   -> direction-change pulse -> hold circle 2 for two laps -> stop
%
% Usage:
%   result = simulate_figure8_drift;          % tune and validate
%   result = simulate_figure8_drift("quick"); % smaller strong-beta search
%   result = simulate_figure8_drift("open_beta"); % no beta feedback
%   result = simulate_figure8_drift("chase");  % variable-speed lead car
%   result = simulate_figure8_drift("chase", struct('profile', "slowdown"));
%   result = simulate_figure8_drift("orbit");  % drift around a translating lead
%   result = simulate_figure8_drift("orbit", struct('leadProfile', "variable"));

if nargin < 1
    mode = "tune";
end
mode = string(mode);
rootDir = fileparts(mfilename('fullpath'));
if any(strcmpi(mode, ["chase", "orbit"]))
    if nargin < 2
        chaseOptions = struct();
    end
    p = vehicleParams();
    pid = controllerParams(p, false);
    sensor = sensorParams();
    equilibrium = @solveEquilibrium;
    if nargin >= 3
        [p, pid, sensor] = tandem_platform_params(p, pid, sensor, platform);
        equilibrium = @approximateEquilibrium;
    end
    if nargin < 4
        runtimePlant = [];
    end
    if ~isempty(runtimePlant)
        pid.dt = runtimePlant.controllerStep;
        if isfield(runtimePlant, 'pidOverrides')
            for field = string(fieldnames(runtimePlant.pidOverrides))'
                assert(isfield(pid, field) && field ~= "dt", 'Invalid native PID override.');
                pid.(field) = runtimePlant.pidOverrides.(field);
            end
        end
        chaseOptions.recordExecution = false;
    elseif isfield(chaseOptions, 'phase2') && isfield(chaseOptions.phase2, 'nativeTire') && ...
            ~isempty(chaseOptions.phase2.nativeTire)
        tireModel = chaseOptions.phase2.nativeTire;
        pid.dt = tireModel.dt / tireModel.vehicle.scale.time;
    end
    % Phase 2 diagnostic factors are independent and opt-in. Original paths
    % retain exactly the historical command rate, physical rate and lag.
    if isfield(chaseOptions, 'phase2') && isfield(chaseOptions.phase2, 'diagnostic') && ...
            ~isempty(fieldnames(chaseOptions.phase2.diagnostic))
        d = chaseOptions.phase2.diagnostic;
        pid.commandSlew = pid.commandSlew * d.commandFactor;
        p.motorTorqueSlew = p.motorTorqueSlew * d.motorFactor;
        p.motorTimeConstant = p.motorTimeConstant * d.lagFactor;
    end
    model = struct('equilibrium', equilibrium, ...
        'holdController', @holdController, ...
        'plant', runtimePlant, 'command', @stepTandemCommand, ...
        'actuators', @(raw, cmd, actual, ctrl, plant, x) ...
            stepTandemActuators(raw, cmd, actual, ctrl, plant, x), ...
        'torqueBounds', @(x) tandemTorqueBounds(p, x), ...
        'forces', @(x, torque) tireForces(x(4), x(5), x(6), torque, p), ...
        'bodyDerivative', @(x, torque) bodyOde(x, torque, p), ...
        'integrate', @(x, torque, dt) rk4Step( ...
        @(q) bodyOde(q, torque, p), x, dt));
    if strcmpi(mode, "orbit")
        simulateTandem = @simulate_tandem_orbit;
    else
        simulateTandem = @simulate_figure8_chase;
    end
    result = simulateTandem(chaseOptions, rootDir, p, pid, sensor, model);
    return;
end
openBetaMode = startsWith(lower(mode), "open_beta");
if openBetaMode
    outDir = fullfile(rootDir, 'results_figure8_open_beta');
else
    outDir = fullfile(rootDir, 'results_figure8_drift');
end
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

p = vehicleParams();
sensor = sensorParams();
base = controllerParams(p, ~openBetaMode);
if openBetaMode
    % Open-beta control must complete the initiation impulse instead of
    % relying on the beta loop after a yaw-triggered early pulse exit.
    base.pulse1YawExitFraction = 10.0;
end

if strcmpi(mode, "open_beta_check")
    yawRates = 2.80;
    pulseDurations = 0.18;
    pulseScales = 0.80;
    switchDurations = 0.30;
    switchScales = 0.90;
    switchYawExitFractions = 10.0;
    holdBetaDesignDeg = 32;
    holdBlends = 1.00;
elseif strcmpi(mode, "open_beta")
    % With beta feedback disconnected, the pulse alone must place the
    % vehicle inside the basin of the fixed high-sideslip hold equilibrium.
    % Keep the hardware-proven inner speed/yaw PID and tune only the two
    % open-loop pulses around the existing 0.8 Nm actuator limit.
    % The hardware-proven single-circle controller uses speed/radius =
    % 2.0 rad/s. Search around that reference and allow a modest fixed
    % overdrive of the offline hold equilibrium; beta is still not read by
    % the controller.
    yawRates = [2.00, 2.20, 2.40, 2.60, 2.80];
    pulseDurations = 0.18;
    pulseScales = 0.80;
    switchDurations = 0.30;
    switchScales = 0.90;
    switchYawExitFractions = 10.0;
    holdBetaDesignDeg = [24, 28, 32, 36, 40];
    holdBlends = [0.80, 1.00, 1.20, 1.40];
elseif strcmpi(mode, "quick")
    yawRates = [1.7, 2.0];
    pulseDurations = [0.22, 0.28];
    pulseScales = [1.00, 1.15];
    switchDurations = [0.35, 0.50];
    switchScales = [0.90, 1.05];
    switchYawExitFractions = [0.40, 0.60, 0.80];
    holdBetaDesignDeg = [34, 38];
    holdBlends = 1.00;
elseif strcmpi(mode, "tune")
    yawRates = [1.40, 1.50];
    pulseDurations = [0.18, 0.22];
    pulseScales = [0.75, 0.85];
    switchDurations = [0.20, 0.25];
    switchScales = [0.95, 1.05];
    switchYawExitFractions = [0.80, 1.00];
    holdBetaDesignDeg = [32, 33];
    holdBlends = 1.00;
else
    error(['Unknown mode "%s". Use "quick", "tune", ' ...
        '"open_beta_check", "open_beta", "chase", or "orbit".'], mode);
end

fprintf('Figure-eight drift tuning at nominal mu=%.2f\n', p.mu);
fprintf('Beta feedback enabled: %d\n', base.betaFeedbackEnabled);
fprintf('Target body-x speed %.2f m/s and |beta| %.1f deg\n', ...
    base.speedRef, rad2deg(base.betaTarget));

equilibria = cell(numel(yawRates), numel(holdBetaDesignDeg));
equilibriumInfo = cell(numel(yawRates), numel(holdBetaDesignDeg));
for ir = 1:numel(yawRates)
    for ib = 1:numel(holdBetaDesignDeg)
        [equilibria{ir, ib}, equilibriumInfo{ir, ib}] = ...
            solveEquilibrium(p, base.speedRef, ...
            deg2rad(holdBetaDesignDeg(ib)), yawRates(ir), base);
        fprintf(['  yaw %.2f rad/s, design beta %.1f deg: hold FF ' ...
            '[%+.3f %+.3f %+.3f %+.3f], max residual %.2e\n'], ...
            yawRates(ir), holdBetaDesignDeg(ib), equilibria{ir, ib}, ...
            equilibriumInfo{ir, ib}.maxResidual);
    end
end

nCandidates = numel(yawRates) * numel(pulseDurations) * ...
    numel(pulseScales) * numel(switchDurations) * ...
    numel(switchScales) * numel(switchYawExitFractions) * ...
    numel(holdBetaDesignDeg) * numel(holdBlends);
rows = repmat(emptyCandidate(), nCandidates, 1);
row = 0;
searchSensor = sensor;
searchSensor.gyroNoiseStd = 0.006;
searchSensor.speedNoiseStd = 0.008;

for ir = 1:numel(yawRates)
    for ib = 1:numel(holdBetaDesignDeg)
        for pulseDuration = pulseDurations
            for pulseScale = pulseScales
                for switchDuration = switchDurations
                    for switchScale = switchScales
                        for switchYawExitFraction = switchYawExitFractions
                            for holdBlend = holdBlends
                                row = row + 1;
                                ctrl = configureController( ...
                                    base, equilibria{ir, ib}, ...
                                    yawRates(ir), holdBetaDesignDeg(ib), ...
                                    pulseDuration, pulseScale, ...
                                    switchDuration, switchScale, ...
                                    switchYawExitFraction, holdBlend);
                                sim = simulateCase( ...
                                    p, ctrl, searchSensor, 8100 + row);
                                rows(row) = candidateRow(sim, ctrl);
                            end
                        end
                    end
                end
            end
        end
    end
end

candidateTable = sortrows(struct2table(rows), 'score', 'ascend');
candidateTable.robust_score = inf(height(candidateTable), 1);
candidateTable.robust_completion_rate = zeros(height(candidateTable), 1);
candidateTable.robust_worst_beta_error_deg = inf(height(candidateTable), 1);
candidateTable.robust_worst_late_beta_error_deg = inf(height(candidateTable), 1);
candidateTable.robust_max_abs_yaw_radps = inf(height(candidateTable), 1);
candidateTable.robust_max_abs_hold_beta_deg = inf(height(candidateTable), 1);
candidateTable.robust_max_command_saturation = ones(height(candidateTable), 1);
candidateTable.robust_minimum_body_x_speed_mps = -inf(height(candidateTable), 1);

% Re-rank a compact nominal shortlist across the measured friction range.
shortlistCount = min(60, height(candidateTable));
robustMus = [0.70, 0.75, 0.80, 0.85];
for ic = 1:shortlistCount
    q = candidateTable(ic, :);
    ir = find(yawRates == q.yaw_reference_radps, 1);
    ib = find(holdBetaDesignDeg == q.hold_equilibrium_beta_deg, 1);
    ctrl = configureController(base, equilibria{ir, ib}, ...
        q.yaw_reference_radps, q.hold_equilibrium_beta_deg, ...
        q.pulse1_duration_s, q.pulse1_scale, ...
        q.switch_pulse_duration_s, q.switch_pulse_scale, ...
        q.switch_yaw_exit_fraction, q.hold_blend);
    robustSims = cell(numel(robustMus), 1);
    for im = 1:numel(robustMus)
        pi = p;
        pi.mu = robustMus(im);
        pi = refreshTireParams(pi);
        robustSims{im} = simulateCase( ...
            pi, ctrl, searchSensor, 12000 + 20 * ic + im);
    end
    completionRate = mean(cellfun(@(s) s.completed, robustSims));
    betaError = max([cellfun(@(s) abs(s.meanBeta1Deg + ...
        rad2deg(ctrl.betaTarget)), robustSims); ...
        cellfun(@(s) abs(s.meanBeta2Deg - ...
        rad2deg(ctrl.betaTarget)), robustSims)], [], 'all', 'omitnan');
    lateBetaError = max([cellfun(@(s) abs(s.lateMeanBeta1Deg + ...
        rad2deg(ctrl.betaTarget)), robustSims); ...
        cellfun(@(s) abs(s.lateMeanBeta2Deg - ...
        rad2deg(ctrl.betaTarget)), robustSims)], [], 'all', 'omitnan');
    maxYaw = max(cellfun(@(s) s.maxAbsYawRate, robustSims));
    maxHoldBeta = max(cellfun(@(s) s.maxAbsHoldBetaDeg, robustSims));
    maxSat = max(cellfun(@(s) s.commandSaturationFraction, robustSims));
    minSpeed = min(cellfun(@(s) s.minimumBodyXSpeed, robustSims));
    robustScore = betaError + 0.5 * lateBetaError + ...
        250 * (1 - completionRate) + ...
        80 * maxSat + 25 * max(0, maxYaw - base.maxAbsYawRate) + ...
        4 * max(0, maxHoldBeta - 48) + ...
        20 * max(0, 0.65 - minSpeed) + 0.25 * q.score;
    candidateTable.robust_score(ic) = robustScore;
    candidateTable.robust_completion_rate(ic) = completionRate;
    candidateTable.robust_worst_beta_error_deg(ic) = betaError;
    candidateTable.robust_worst_late_beta_error_deg(ic) = lateBetaError;
    candidateTable.robust_max_abs_yaw_radps(ic) = maxYaw;
    candidateTable.robust_max_abs_hold_beta_deg(ic) = maxHoldBeta;
    candidateTable.robust_max_command_saturation(ic) = maxSat;
    candidateTable.robust_minimum_body_x_speed_mps(ic) = minSpeed;
end

writetable(candidateTable, fullfile(outDir, 'candidate_search.csv'));
robustShortlist = sortrows(candidateTable(1:shortlistCount, :), ...
    'robust_score', 'ascend');
writetable(robustShortlist, ...
    fullfile(outDir, 'top_candidates.csv'));

if openBetaMode
    % A fixed open-loop sideslip design cannot regulate the same beta over
    % every friction coefficient. Select for the measured nominal mu=0.85,
    % then report the other mu values honestly as sensitivity cases.
    valid = candidateTable.completed & ...
        candidateTable.beta1_error_deg <= 6.0 & ...
        candidateTable.beta2_error_deg <= 6.0 & ...
        candidateTable.late_beta1_error_deg <= 8.0 & ...
        candidateTable.late_beta2_error_deg <= 8.0 & ...
        candidateTable.max_abs_yaw_radps <= base.maxAbsYawRate & ...
        candidateTable.minimum_body_x_speed_mps >= 0.65;
    handoff = candidateTable(valid, :);
    if isempty(handoff)
        warning(['No open-beta candidate met the nominal handoff ' ...
            'conditions. The nominal-score winner is retained for ' ...
            'diagnosis.']);
        winner = candidateTable(1, :);
    else
        winner = handoff(1, :);
    end
else
    valid = robustShortlist.completed & ...
        robustShortlist.beta1_error_deg <= 5.0 & ...
        robustShortlist.beta2_error_deg <= 5.0 & ...
        robustShortlist.late_beta1_error_deg <= 6.0 & ...
        robustShortlist.late_beta2_error_deg <= 6.0 & ...
        robustShortlist.max_abs_yaw_radps <= 4.70 & ...
        robustShortlist.minimum_body_x_speed_mps >= 0.65 & ...
        robustShortlist.robust_completion_rate >= 0.999 & ...
        robustShortlist.robust_max_abs_yaw_radps <= ...
        base.maxAbsYawRate & ...
        robustShortlist.robust_max_abs_hold_beta_deg <= 52.0 & ...
        robustShortlist.robust_max_command_saturation <= 0.75;
    handoff = robustShortlist(valid, :);
    if isempty(handoff)
        warning(['No candidate met every handoff condition. ' ...
            'The robust-score winner is retained for diagnosis.']);
        winner = robustShortlist(1, :);
    else
        winner = handoff(1, :);
    end
end

winnerYawIndex = find(yawRates == winner.yaw_reference_radps, 1);
winnerBetaIndex = find(holdBetaDesignDeg == ...
    winner.hold_equilibrium_beta_deg, 1);
bestCtrl = configureController(base, ...
    equilibria{winnerYawIndex, winnerBetaIndex}, ...
    winner.yaw_reference_radps, winner.hold_equilibrium_beta_deg, ...
    winner.pulse1_duration_s, winner.pulse1_scale, ...
    winner.switch_pulse_duration_s, winner.switch_pulse_scale, ...
    winner.switch_yaw_exit_fraction, winner.hold_blend);

% Use the full measured-noise model for the reported nominal run.
bestSim = simulateCase(p, bestCtrl, sensor, 20260723);
mus = [0.70, 0.75, 0.80, 0.85];
seeds = 20260724:20260728;
robustness = robustnessStudy(p, bestCtrl, sensor, mus, seeds);
pLow = p;
pLow.mu = min(mus);
pLow = refreshTireParams(pLow);
lowMuDiagnostic = simulateCase(pLow, bestCtrl, sensor, seeds(1));
lowMuTable = table(lowMuDiagnostic.t, lowMuDiagnostic.beta, ...
    lowMuDiagnostic.betaEstimate, lowMuDiagnostic.betaControl, ...
    lowMuDiagnostic.yawReference, lowMuDiagnostic.x(:, 6), ...
    lowMuDiagnostic.phase, 'VariableNames', ...
    {'time_s', 'beta_rad', 'beta_estimate_rad', ...
    'beta_control_filtered_rad', 'yaw_ref_radps', ...
    'yaw_rate_radps', 'phase'});
writetable(lowMuTable, fullfile(outDir, 'low_mu_diagnostic.csv'));

writeOutputs(outDir, p, sensor, bestCtrl, bestSim, candidateTable, ...
    robustness, equilibriumInfo{winnerYawIndex, winnerBetaIndex});
makePlots(outDir, p, bestCtrl, bestSim, robustness);

result = struct('controller', bestCtrl, 'simulation', bestSim, ...
    'candidateTable', candidateTable, 'robustness', robustness, ...
    'lowMuDiagnostic', lowMuDiagnostic);
save(fullfile(outDir, 'figure8_drift_result.mat'), 'result');
disp(fileread(fullfile(outDir, 'summary.txt')));
end


function p = vehicleParams()
p.g = 9.81;
p.m = 7.0;
p.Iz = 0.18;
p.lf = 0.175;
p.lr = 0.175;
p.track = 0.310;
p.wheelRadius = 0.048;
p.motorTorqueMax = 0.80;
% Design at the upper end of the measured floor range.  Lower-mu cases are
% reported independently and are never used to hide a nominal failure.
p.mu = 0.85;
p.Calpha = 46 * ones(4, 1);
p.motorTimeConstant = 0.035;
p.motorTorqueSlew = 5.0;
p.rollForce = 0.80;
p.dragCoeff = 0.10;
p.xw = [p.lf; p.lf; -p.lr; -p.lr];
p.yw = [p.track / 2; -p.track / 2; p.track / 2; -p.track / 2];
p = refreshTireParams(p);
end


function sensor = sensorParams()
sensor.gyroBias = 0.012;
sensor.gyroNoiseStd = 0.015;
sensor.speedBias = 0.0;
sensor.speedNoiseStd = 0.020;
sensor.accelXBias = 0.025;
sensor.accelYBias = -0.030;
sensor.accelNoiseStd = 0.050;
end


function ctrl = controllerParams(p, betaFeedbackEnabled)
% Hardware-proven values inherited from commit 6e50a74.
ctrl.dt = 0.01;
ctrl.calibrationTime = 0.40;
ctrl.accelTime = 0.78;
ctrl.accelTorqueMax = 0.54;
ctrl.accelMaxYawCorrection = 0.08;
ctrl.pulseBase = [-0.32; 0.65; -0.24; 0.62];
ctrl.legacyHoldFF = [-0.0847406096744224; 0.147028287360532; ...
    -0.142627453057868; 0.454569644219509];
ctrl.speedWeights = [1.77008112606801; 1.76275243840561; ...
    0.233583217763192; 0.233583217763192];
ctrl.yawVector = [-1.76641678223681; 1.76641678223681; ...
    -0.233583217763192; 0.233583217763192];
ctrl.speedKp = 0.24;
ctrl.speedKi = 0.10;
ctrl.speedKd = 0.012;
ctrl.maxSpeedCorrection = 0.22;
ctrl.speedIntegralLimit = 1.2;
ctrl.yawKp = 0.30;
ctrl.yawKi = 0.080;
ctrl.yawKd = 0.025;
ctrl.maxYawCorrection = 0.30;
ctrl.yawIntegralLimit = 2.0;
ctrl.transitionBlendTime = 0.24;
ctrl.commandSlew = 4.0;
ctrl.softwareTorqueMax = min(0.80, p.motorTorqueMax);
ctrl.stopTime = 0.60;
ctrl.speedRef = 2.00;
ctrl.betaTarget = deg2rad(30.0);
ctrl.betaFeedbackEnabled = logical(betaFeedbackEnabled);
% Strong beta loop: directly track 30 deg using the estimated beta.  The
% pulse/hold structure and the hardware-proven speed/yaw inner loop remain
% unchanged; beta changes the yaw reference of that inner loop.
ctrl.betaYawKp = 5.00;
ctrl.betaYawKi = 0.00;
ctrl.maxBetaYawCorrection = 1.20;
ctrl.betaIntegralLimit = 0.25;
ctrl.betaControlDeadband = 0;
ctrl.betaOuterLoopDelay = 0.45;
ctrl.betaOuterLoopRamp = 0.35;
ctrl.betaControlFilterTau = 0.25;
ctrl.betaControlRateLimit = deg2rad(60.0);
ctrl.betaControlValidMax = deg2rad(75.0);
ctrl.betaEmergencyThreshold = deg2rad(35.0);
ctrl.betaEmergencyKp = 10.00;
ctrl.maxBetaEmergencyYawReduction = 1.40;
ctrl.minEmergencyYawReferenceMagnitude = 0.20;
ctrl.betaEmergencyDelay = 0.15;
ctrl.betaEmergencyRamp = 0.25;
ctrl.betaEstimateMinSpeed = 0.35;
ctrl.betaEstimateMinYaw = 0.80;
ctrl.betaAccelCorrectionDelay = 0.75;
ctrl.betaAccelCorrectionGain = 3.0;
ctrl.betaEstimateMin = deg2rad(-75);
ctrl.betaEstimateMax = deg2rad(75);
ctrl.betaHoldBlendKp = 8.00;
ctrl.betaHoldBlendDeadband = deg2rad(5.0);
ctrl.betaHoldBlendDelay = 0.35;
ctrl.betaHoldBlendRamp = 0.35;
ctrl.loopAngle = 4 * pi;
ctrl.maxAbsYawRate = 5.0;
ctrl.maxVehicleSpeed = 4.0;
ctrl.maxTime = 35.0;
ctrl.pulse1MinDuration = 0.10;
ctrl.pulse1YawExitFraction = 0.70;
end


function ctrl = configureController(base, equilibriumFF, yawRate, ...
        holdBetaDesignDeg, pulseDuration, pulseScale, switchDuration, ...
        switchScale, switchYawExitFraction, holdBlend)
ctrl = base;
ctrl.yawRefMagnitude = yawRate;
ctrl.holdEquilibriumBetaDeg = holdBetaDesignDeg;
ctrl.pulse1Duration = pulseDuration;
ctrl.pulse1Scale = pulseScale;
ctrl.pulse1 = clamp(pulseScale * base.pulseBase, ...
    -base.softwareTorqueMax, base.softwareTorqueMax);
ctrl.switchPulseDuration = switchDuration;
ctrl.switchPulseScale = switchScale;
ctrl.switchPulseMinDuration = 0.12;
ctrl.switchYawExitFraction = switchYawExitFraction;
ctrl.switchPulse = clamp(switchScale * mirrorWheels(base.pulseBase), ...
    -base.softwareTorqueMax, base.softwareTorqueMax);
ctrl.holdBlend = holdBlend;
ctrl.hold1LegacyFF = base.legacyHoldFF;
ctrl.hold1EquilibriumFF = equilibriumFF;
ctrl.hold1FF = (1 - holdBlend) * base.legacyHoldFF + ...
    holdBlend * equilibriumFF;
ctrl.hold2LegacyFF = mirrorWheels(ctrl.hold1LegacyFF);
ctrl.hold2EquilibriumFF = mirrorWheels(ctrl.hold1EquilibriumFF);
ctrl.hold2FF = mirrorWheels(ctrl.hold1FF);
ctrl.speedWeights1 = base.speedWeights;
ctrl.speedWeights2 = mirrorWheels(base.speedWeights);
end


function [tau, info] = solveEquilibrium(p, u, betaMagnitude, yawRate, base, ...
        targetDerivative, warmStart)
beta = -betaMagnitude;
legacy = base.legacyHoldFF;
starts = [legacy, base.pulseBase, ...
    [-0.25; -0.50; 0.70; 0.58], ...
    [-0.40; -0.30; 0.75; 0.65], ...
    [0.00; -0.60; 0.72; 0.62]];
lb = -p.motorTorqueMax * ones(4, 1);
ub = p.motorTorqueMax * ones(4, 1);
if nargin < 6
    targetDerivative = zeros(3, 1);
    warmStart = [];
end
if ~isempty(warmStart)
    starts = [warmStart, starts];
end

if exist('fmincon', 'file') ~= 2
    error(['Optimization Toolbox/fmincon is required to solve the ' ...
        '30-degree drift equilibrium.']);
end

options = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', ...
    'MaxIterations', 800, 'MaxFunctionEvaluations', 30000, ...
    'ConstraintTolerance', 1e-9, 'OptimalityTolerance', 1e-8, ...
    'StepTolerance', 1e-11);
bestMerit = inf;
best = struct();
for i = 1:size(starts, 2)
    z0 = clamp(starts(:, i), lb + 1e-6, ub - 1e-6);
    objective = @(z) equilibriumObjective( ...
        z, beta, u, yawRate, p, legacy);
    nonlcon = @(z) equilibriumConstraint(z, beta, u, yawRate, p, targetDerivative);
    [z, fval, exitflag] = fmincon(objective, z0, [], [], [], [], ...
        lb, ub, nonlcon, options);
    residual = equilibriumResidual(z, beta, u, yawRate, p) - targetDerivative;
    merit = fval + 1e7 * sum(residual .^ 2);
    if merit < bestMerit
        bestMerit = merit;
        best.tau = z;
        best.residual = residual;
        best.exitflag = exitflag;
    end
    if ~isempty(warmStart) && max(abs(residual)) < 1e-5
        break;
    end
end
tau = best.tau;
v = u * tan(beta);
[~, ~, utilization] = tireForces(u, v, yawRate, tau, p);
info = struct('maxResidual', max(abs(best.residual)), ...
    'residual', best.residual, 'exitflag', best.exitflag, ...
    'utilization', utilization);
end


function value = equilibriumObjective(tau, beta, u, yawRate, p, legacy)
v = u * tan(beta);
[~, ~, utilization] = tireForces(u, v, yawRate, tau, p);
value = 0.25 * sum((tau / p.motorTorqueMax) .^ 2) + ...
    0.50 * sum(utilization .^ 6) + ...
    0.05 * sum(((tau - legacy) / 0.40) .^ 2);
end


function [c, ceq] = equilibriumConstraint(tau, beta, u, yawRate, p, targetDerivative)
c = [];
ceq = equilibriumResidual(tau, beta, u, yawRate, p) - targetDerivative;
end


function residual = equilibriumResidual(tau, beta, u, yawRate, p)
v = u * tan(beta);
[Fx, Fy] = tireForces(u, v, yawRate, tau, p);
FxSum = sum(Fx) - bodyDrag(u, p);
FySum = sum(Fy);
Mz = sum(p.xw .* Fy - p.yw .* Fx);
residual = [FxSum / p.m + v * yawRate; ...
    FySum / p.m - u * yawRate; Mz / p.Iz];
end


function sim = simulateCase(p, ctrl, sensor, seed)
rng(seed);
dt = ctrl.dt;
nMax = floor(ctrl.maxTime / dt) + 1;
t = (0:nMax - 1)' * dt;
X = zeros(nMax, 6);
command = zeros(nMax, 4);
actualTorque = zeros(nMax, 4);
speedMeasured = zeros(nMax, 1);
yawMeasured = zeros(nMax, 1);
yawReference = zeros(nMax, 1);
beta = zeros(nMax, 1);
betaEstimate = zeros(nMax, 1);
betaControlHistory = zeros(nMax, 1);
phase = strings(nMax, 1);
loop1History = zeros(nMax, 1);
loop2History = zeros(nMax, 1);

x = zeros(6, 1);
previousCommand = zeros(4, 1);
tauActual = zeros(4, 1);
previousSpeed = 0;
previousYaw = 0;
speedIntegral = 0;
yawIntegral = 0;
betaOuterIntegral = 0;
gyroBiasEstimate = 0;
accelXBiasEstimate = 0;
accelYBiasEstimate = 0;
biasSamples = 0;
betaEst = 0;
betaControl = 0;
state = "calibrate";
stateStart = 0;
loop1Angle = 0;
loop2Angle = 0;
stopStart = nan;
completed = false;

for k = 1:nMax
    ti = t(k);
    rawYaw = x(6) + sensor.gyroBias + sensor.gyroNoiseStd * randn;
    rawSpeed = max(0, x(4) + sensor.speedBias + ...
        sensor.speedNoiseStd * randn);
    [FxSense, FySense] = tireForces( ...
        x(4), x(5), x(6), tauActual, p);
    accelXTrue = (sum(FxSense) - bodyDrag(x(4), p)) / p.m;
    accelYTrue = sum(FySense) / p.m;
    rawAccelX = accelXTrue + sensor.accelXBias + ...
        sensor.accelNoiseStd * randn;
    rawAccelY = accelYTrue + sensor.accelYBias + ...
        sensor.accelNoiseStd * randn;
    if state == "calibrate"
        biasSamples = biasSamples + 1;
        gyroBiasEstimate = gyroBiasEstimate + ...
            (rawYaw - gyroBiasEstimate) / biasSamples;
        accelXBiasEstimate = accelXBiasEstimate + ...
            (rawAccelX - accelXBiasEstimate) / biasSamples;
        accelYBiasEstimate = accelYBiasEstimate + ...
            (rawAccelY - accelYBiasEstimate) / biasSamples;
        yawMeas = 0;
        betaEst = 0;
        betaControl = 0;
    else
        yawMeas = rawYaw - gyroBiasEstimate;
        accelX = rawAccelX - accelXBiasEstimate;
        accelY = rawAccelY - accelYBiasEstimate;
        if rawSpeed >= ctrl.betaEstimateMinSpeed
            speedMagnitudeEstimate = rawSpeed / ...
                max(cos(betaEst), 0.50);
            betaDot = (accelY * cos(betaEst) - ...
                accelX * sin(betaEst)) / ...
                max(speedMagnitudeEstimate, 0.35) - yawMeas;
            holdForEstimate = state == "hold1" || state == "hold2";
            if holdForEstimate && ...
                    ti - stateStart >= ctrl.betaAccelCorrectionDelay && ...
                    abs(yawMeas) >= ctrl.betaEstimateMinYaw
                direction = sign(yawMeas);
                betaFromAccel = atan2( ...
                    -direction * accelX, direction * accelY);
                betaDot = betaDot + ctrl.betaAccelCorrectionGain * ...
                    angleDifference(betaFromAccel, betaEst);
            end
            betaEst = clamp(betaEst + dt * betaDot, ...
                ctrl.betaEstimateMin, ctrl.betaEstimateMax);
        end
        filterStep = dt / (ctrl.betaControlFilterTau + dt) * ...
            angleDifference(betaEst, betaControl);
        filterStep = clamp(filterStep, ...
            -ctrl.betaControlRateLimit * dt, ...
            ctrl.betaControlRateLimit * dt);
        betaControl = clamp(betaControl + filterStep, ...
            ctrl.betaEstimateMin, ctrl.betaEstimateMax);
    end
    speedDot = (rawSpeed - previousSpeed) / dt;
    yawDot = (yawMeas - previousYaw) / dt;
    previousSpeed = rawSpeed;
    previousYaw = yawMeas;

    % State transitions use elapsed time and integrated IMU yaw only.
    if state == "calibrate" && ti - stateStart >= ctrl.calibrationTime
        state = "accelerate";
        stateStart = ti;
    elseif state == "accelerate" && ti - stateStart >= ctrl.accelTime
        state = "pulse1";
        stateStart = ti;
        speedIntegral = 0;
        yawIntegral = 0;
        betaOuterIntegral = 0;
    elseif state == "pulse1" && ...
            ((ti - stateStart >= ctrl.pulse1MinDuration && ...
            yawMeas >= ctrl.pulse1YawExitFraction * ...
            ctrl.yawRefMagnitude) || ...
            ti - stateStart >= ctrl.pulse1Duration)
        state = "hold1";
        stateStart = ti;
        loop1Angle = 0;
        speedIntegral = 0;
        yawIntegral = 0;
        betaOuterIntegral = 0;
    elseif state == "hold1" && loop1Angle >= ctrl.loopAngle
        state = "switch_pulse";
        stateStart = ti;
        loop2Angle = 0;
        speedIntegral = 0;
        yawIntegral = 0;
        betaOuterIntegral = 0;
    elseif state == "switch_pulse" && ...
            ((ti - stateStart >= ctrl.switchPulseMinDuration && ...
            yawMeas <= -ctrl.switchYawExitFraction * ...
            ctrl.yawRefMagnitude) || ...
            ti - stateStart >= ctrl.switchPulseDuration)
        state = "hold2";
        stateStart = ti;
        loop2Angle = 0;
        speedIntegral = 0;
        yawIntegral = 0;
        betaOuterIntegral = 0;
    elseif state == "hold2" && loop2Angle <= -ctrl.loopAngle
        state = "stop";
        stateStart = ti;
        stopStart = ti;
        completed = true;
        speedIntegral = 0;
        yawIntegral = 0;
        betaOuterIntegral = 0;
    end

    if state == "hold1"
        loop1Angle = loop1Angle + yawMeas * dt;
    elseif state == "hold2"
        loop2Angle = loop2Angle + yawMeas * dt;
    end

    [rawCommand, speedRef, yawRef, speedError, yawError, integrate] = ...
        controller(state, ti - stateStart, rawSpeed, speedDot, ...
        yawMeas, yawDot, betaControl, betaEst, speedIntegral, ...
        yawIntegral, betaOuterIntegral, ctrl);
    if integrate
        speedIntegral = clamp(speedIntegral + speedError * dt, ...
            -ctrl.speedIntegralLimit, ctrl.speedIntegralLimit);
        yawIntegral = clamp(yawIntegral + yawError * dt, ...
            -ctrl.yawIntegralLimit, ctrl.yawIntegralLimit);
        if state == "hold1"
            betaDirection = 1;
        else
            betaDirection = -1;
        end
        [betaEffectiveError, betaValid] = betaTrackingError( ...
            betaDirection, betaControl, ctrl);
        if ctrl.betaFeedbackEnabled && betaValid && ...
                ti - stateStart >= ctrl.betaOuterLoopDelay
            if abs(betaEffectiveError) < 1e-12
                betaOuterIntegral = 0;
            else
                betaOuterIntegral = clamp(betaOuterIntegral + ...
                    betaEffectiveError * dt, -ctrl.betaIntegralLimit, ...
                    ctrl.betaIntegralLimit);
            end
        end
    end

    [cmd, tauActual] = stepActuators( ...
        rawCommand, previousCommand, tauActual, ctrl, p);
    previousCommand = cmd;

    X(k, :) = x';
    command(k, :) = cmd';
    actualTorque(k, :) = tauActual';
    speedMeasured(k) = rawSpeed;
    yawMeasured(k) = yawMeas;
    yawReference(k) = yawRef;
    beta(k) = betaFromUv(x(4), x(5));
    betaEstimate(k) = betaEst;
    betaControlHistory(k) = betaControl;
    phase(k) = state;
    loop1History(k) = loop1Angle;
    loop2History(k) = loop2Angle;

    if k < nMax
        x = rk4Step(@(q) bodyOde(q, tauActual, p), x, dt);
    end
    if any(~isfinite(x)) || hypot(x(4), x(5)) > ctrl.maxVehicleSpeed || ...
            abs(x(6)) > 1.15 * ctrl.maxAbsYawRate || hypot(x(1), x(2)) > 20
        break;
    end
    if state == "stop" && ti - stopStart >= ctrl.stopTime
        break;
    end
end

last = k;
t = t(1:last);
X = X(1:last, :);
command = command(1:last, :);
actualTorque = actualTorque(1:last, :);
speedMeasured = speedMeasured(1:last);
yawMeasured = yawMeasured(1:last);
yawReference = yawReference(1:last);
beta = beta(1:last);
betaEstimate = betaEstimate(1:last);
betaControlHistory = betaControlHistory(1:last);
phase = phase(1:last);
loop1History = loop1History(1:last);
loop2History = loop2History(1:last);

eval1 = settledPhaseMask(t, phase, "hold1", 0.70);
eval2 = settledPhaseMask(t, phase, "hold2", 0.70);
late1 = lastPhaseWindowMask(t, phase, "hold1", 0.80);
late2 = lastPhaseWindowMask(t, phase, "hold2", 0.80);
lap11 = phase == "hold1" & loop1History <= 2 * pi;
lap12 = phase == "hold1" & loop1History > 2 * pi;
lap21 = phase == "hold2" & abs(loop2History) <= 2 * pi;
lap22 = phase == "hold2" & abs(loop2History) > 2 * pi;
circle1 = phase == "pulse1" | phase == "hold1";
circle2 = phase == "switch_pulse" | phase == "hold2";
[center1, radius1, residual1] = fitCircle(X(circle1, 1), X(circle1, 2));
[center2, radius2, residual2] = fitCircle(X(circle2, 1), X(circle2, 2));
active = phase ~= "calibrate" & phase ~= "stop";
holdActive = phase == "hold1" | phase == "hold2";

sim = struct();
sim.t = t;
sim.x = X;
sim.command = command;
sim.actualTorque = actualTorque;
sim.speedMeasured = speedMeasured;
sim.yawMeasured = yawMeasured;
sim.yawReference = yawReference;
sim.beta = beta;
sim.betaEstimate = betaEstimate;
sim.betaControl = betaControlHistory;
sim.phase = phase;
sim.loop1Angle = loop1History;
sim.loop2Angle = loop2History;
sim.completed = completed;
sim.eval1 = eval1;
sim.eval2 = eval2;
sim.meanBeta1Deg = safeMean(rad2deg(beta(eval1)));
sim.stdBeta1Deg = safeStd(rad2deg(beta(eval1)));
sim.meanBeta2Deg = safeMean(rad2deg(beta(eval2)));
sim.stdBeta2Deg = safeStd(rad2deg(beta(eval2)));
sim.lateMeanBeta1Deg = safeMean(rad2deg(beta(late1)));
sim.lateStdBeta1Deg = safeStd(rad2deg(beta(late1)));
sim.lateMeanBeta2Deg = safeMean(rad2deg(beta(late2)));
sim.lateStdBeta2Deg = safeStd(rad2deg(beta(late2)));
sim.lapMeanBetaDeg = [safeMean(rad2deg(beta(lap11))), ...
    safeMean(rad2deg(beta(lap12))); ...
    safeMean(rad2deg(beta(lap21))), ...
    safeMean(rad2deg(beta(lap22)))];
sim.lapStdBetaDeg = [safeStd(rad2deg(beta(lap11))), ...
    safeStd(rad2deg(beta(lap12))); ...
    safeStd(rad2deg(beta(lap21))), ...
    safeStd(rad2deg(beta(lap22)))];
sim.lapMeanYawRate = [safeMean(X(lap11, 6)), ...
    safeMean(X(lap12, 6)); safeMean(X(lap21, 6)), ...
    safeMean(X(lap22, 6))];
sim.betaEstimatorRmse1Deg = safeRms(rad2deg( ...
    angleDifference(betaEstimate(eval1), beta(eval1))));
sim.betaEstimatorRmse2Deg = safeRms(rad2deg( ...
    angleDifference(betaEstimate(eval2), beta(eval2))));
sim.meanYaw1 = safeMean(X(eval1, 6));
sim.meanYaw2 = safeMean(X(eval2, 6));
sim.yawRmse1 = safeRms(X(eval1, 6) - ctrl.yawRefMagnitude);
sim.yawRmse2 = safeRms(X(eval2, 6) + ctrl.yawRefMagnitude);
sim.meanSpeed1 = safeMean(X(eval1, 4));
sim.meanSpeed2 = safeMean(X(eval2, 4));
sim.speedRmse1 = safeRms(X(eval1, 4) - ctrl.speedRef);
sim.speedRmse2 = safeRms(X(eval2, 4) - ctrl.speedRef);
sim.maxAbsYawRate = max(abs(X(:, 6)));
sim.maxAbsHoldBetaDeg = safeMax( ...
    abs(rad2deg(beta(holdActive))), inf);
postAccel = phase ~= "calibrate" & phase ~= "accelerate";
sim.minimumBodyXSpeed = safeMin(X(postAccel, 4), -inf);
sim.maximumGroundSpeed = max(hypot(X(:, 4), X(:, 5)));
if any(active)
    sim.commandSaturationFraction = mean(any( ...
        abs(command(active, :)) >= ...
        0.99 * ctrl.softwareTorqueMax, 2));
else
    sim.commandSaturationFraction = 1;
end
sim.center1 = center1;
sim.center2 = center2;
sim.radius1 = radius1;
sim.radius2 = radius2;
sim.circleResidual1 = residual1;
sim.circleResidual2 = residual2;
sim.loop1Final = loop1History(end);
sim.loop2Final = loop2History(end);
end


function [tau, speedRef, yawRef, speedError, yawError, integrate] = ...
        controller(state, elapsed, speed, speedDot, yaw, yawDot, ...
        betaEstimate, betaSafetyEstimate, speedIntegral, yawIntegral, ...
        betaOuterIntegral, ctrl)
speedRef = 0;
yawRef = 0;
integrate = false;
tau = zeros(4, 1);

if state == "accelerate"
    s = clamp(elapsed / ctrl.accelTime, 0, 1);
    speedRef = ctrl.speedRef * smoothstep(s);
    speedRefDot = ctrl.speedRef / ctrl.accelTime * dsmoothstep(s);
    speedError = speedRef - speed;
    yawError = -yaw;
    accelerationFF = 7.0 * speedRefDot * 0.048 / 4;
    speedCorrection = ctrl.speedKp * speedError - ctrl.speedKd * speedDot;
    yawCorrection = clamp(ctrl.yawKp * yawError - ctrl.yawKd * yawDot, ...
        -ctrl.accelMaxYawCorrection, ctrl.accelMaxYawCorrection);
    base = clamp(accelerationFF + speedCorrection, 0, ctrl.accelTorqueMax);
    tau = base * ones(4, 1) + yawCorrection * ctrl.yawVector;
elseif state == "pulse1"
    speedRef = ctrl.speedRef;
    yawRef = ctrl.yawRefMagnitude * smoothstep(elapsed / ctrl.pulse1Duration);
    tau = ctrl.pulse1;
elseif state == "hold1"
    speedRef = ctrl.speedRef;
    yawRef = betaAdjustedYawReference( ...
        1, elapsed, betaEstimate, betaSafetyEstimate, ...
        betaOuterIntegral, ctrl);
    holdFF = betaAdjustedHoldFeedforward( ...
        1, elapsed, betaSafetyEstimate, ctrl);
    [holdTorque, speedError, yawError] = holdController( ...
        speedRef, yawRef, speed, speedDot, yaw, yawDot, ...
        speedIntegral, yawIntegral, holdFF, ...
        ctrl.speedWeights1, ctrl);
    blend = smoothstep(elapsed / ctrl.transitionBlendTime);
    tau = (1 - blend) * ctrl.pulse1 + blend * holdTorque;
    integrate = true;
elseif state == "switch_pulse"
    speedRef = ctrl.speedRef;
    yawRef = -ctrl.yawRefMagnitude * ...
        smoothstep(elapsed / ctrl.switchPulseDuration);
    tau = ctrl.switchPulse;
elseif state == "hold2"
    speedRef = ctrl.speedRef;
    yawRef = betaAdjustedYawReference( ...
        -1, elapsed, betaEstimate, betaSafetyEstimate, ...
        betaOuterIntegral, ctrl);
    holdFF = betaAdjustedHoldFeedforward( ...
        -1, elapsed, betaSafetyEstimate, ctrl);
    [holdTorque, speedError, yawError] = holdController( ...
        speedRef, yawRef, speed, speedDot, yaw, yawDot, ...
        speedIntegral, yawIntegral, holdFF, ...
        ctrl.speedWeights2, ctrl);
    blend = smoothstep(elapsed / ctrl.transitionBlendTime);
    tau = (1 - blend) * ctrl.switchPulse + blend * holdTorque;
    integrate = true;
elseif state == "stop"
    speedError = -speed;
    yawError = -yaw;
    scale = max(0, 1 - elapsed / ctrl.stopTime);
    tau = scale * ctrl.hold2FF;
else
    speedError = -speed;
    yawError = -yaw;
end

speedError = speedRef - speed;
yawError = yawRef - yaw;
end


function holdFF = betaAdjustedHoldFeedforward( ...
        direction, elapsed, betaEstimate, ctrl)
if ~ctrl.betaFeedbackEnabled
    holdFF = directionSpecificHoldFF(direction, ctrl);
    return;
end
enable = smoothstep((elapsed - ctrl.betaHoldBlendDelay) / ...
    ctrl.betaHoldBlendRamp);
estimatedBetaMagnitude = -direction * betaEstimate;
if estimatedBetaMagnitude < 0 || ...
        estimatedBetaMagnitude > ctrl.betaControlValidMax
    holdFF = directionSpecificHoldFF(direction, ctrl);
    return;
end
excessBeta = max(estimatedBetaMagnitude - ctrl.betaTarget - ...
    ctrl.betaHoldBlendDeadband, 0);
adaptiveBlend = clamp(ctrl.holdBlend - enable * ...
    ctrl.betaHoldBlendKp * excessBeta, 0, 1);
if direction > 0
    legacy = ctrl.hold1LegacyFF;
    equilibrium = ctrl.hold1EquilibriumFF;
else
    legacy = ctrl.hold2LegacyFF;
    equilibrium = ctrl.hold2EquilibriumFF;
end
holdFF = (1 - adaptiveBlend) * legacy + ...
    adaptiveBlend * equilibrium;
end


function holdFF = directionSpecificHoldFF(direction, ctrl)
if direction > 0
    holdFF = ctrl.hold1FF;
else
    holdFF = ctrl.hold2FF;
end
end


function yawRef = betaAdjustedYawReference( ...
        direction, elapsed, betaEstimate, betaSafetyEstimate, ...
        betaOuterIntegral, ctrl)
if ~ctrl.betaFeedbackEnabled
    yawRef = direction * ctrl.yawRefMagnitude;
    return;
end
normalEnable = smoothstep((elapsed - ctrl.betaOuterLoopDelay) / ...
    ctrl.betaOuterLoopRamp);
emergencyEnable = smoothstep((elapsed - ctrl.betaEmergencyDelay) / ...
    ctrl.betaEmergencyRamp);
[effectiveError, betaValid, ~] = betaTrackingError( ...
    direction, betaEstimate, ctrl);
if ~betaValid || abs(effectiveError) < 1e-12
    correction = 0;
else
    correction = clamp(ctrl.betaYawKp * effectiveError + ...
        ctrl.betaYawKi * betaOuterIntegral, ...
        -ctrl.maxBetaYawCorrection, ctrl.maxBetaYawCorrection);
end
emergencyExcess = max( ...
    -direction * betaSafetyEstimate - ctrl.betaEmergencyThreshold, 0);
emergencyReduction = clamp(ctrl.betaEmergencyKp * emergencyExcess, ...
    0, ctrl.maxBetaEmergencyYawReduction);
yawMagnitude = max(ctrl.minEmergencyYawReferenceMagnitude, ...
    ctrl.yawRefMagnitude + normalEnable * correction - ...
    emergencyEnable * emergencyReduction);
yawRef = direction * yawMagnitude;
end


function [effectiveError, valid, estimatedBetaMagnitude] = ...
        betaTrackingError(direction, betaEstimate, ctrl)
estimatedBetaMagnitude = -direction * betaEstimate;
valid = estimatedBetaMagnitude >= 0 && ...
    estimatedBetaMagnitude <= ctrl.betaControlValidMax;
if ~valid
    effectiveError = 0;
    return;
end
betaError = ctrl.betaTarget - estimatedBetaMagnitude;
effectiveError = sign(betaError) * max( ...
    abs(betaError) - ctrl.betaControlDeadband, 0);
end


function [tau, speedError, yawError] = holdController( ...
        speedRef, yawRef, speed, speedDot, yaw, yawDot, ...
        speedIntegral, yawIntegral, holdFF, speedWeights, ctrl)
speedError = speedRef - speed;
yawError = yawRef - yaw;
speedCorrection = clamp(ctrl.speedKp * speedError + ...
    ctrl.speedKi * speedIntegral - ctrl.speedKd * speedDot, ...
    -ctrl.maxSpeedCorrection, ctrl.maxSpeedCorrection);
yawCorrection = clamp(ctrl.yawKp * yawError + ...
    ctrl.yawKi * yawIntegral - ctrl.yawKd * yawDot, ...
    -ctrl.maxYawCorrection, ctrl.maxYawCorrection);
tau = holdFF + speedCorrection * speedWeights + ...
    yawCorrection * ctrl.yawVector;
end


function [command, actual] = stepActuators(raw, previous, actual, ctrl, p)
limited = clamp(raw, -ctrl.softwareTorqueMax, ctrl.softwareTorqueMax);
maxStep = ctrl.commandSlew * ctrl.dt;
command = previous + clamp(limited - previous, -maxStep, maxStep);
torqueRate = clamp((command - actual) / p.motorTimeConstant, ...
    -p.motorTorqueSlew, p.motorTorqueSlew);
actual = clamp(actual + ctrl.dt * torqueRate, ...
    -p.motorTorqueMax, p.motorTorqueMax);
end


function [command, actual] = stepTandemActuators(raw, previous, actual, ctrl, p, x)
if ~isfield(p, 'motorSpeed_radps')
    [command, actual] = stepActuators(raw, previous, actual, ctrl, p);
    return;
end
cap = tandemTorqueBounds(p, x);
command = stepTandemCommand(raw, previous, ctrl, p, x);
rate = clamp((command - actual) / p.motorTimeConstant, -p.motorTorqueSlew, p.motorTorqueSlew);
actual = clamp(actual + ctrl.dt * rate, -cap, cap);
end


function command = stepTandemCommand(raw, previous, ctrl, p, x)
cap = tandemTorqueBounds(p, x);
limited = clamp(raw, -cap, cap);
maxStep = ctrl.commandSlew * ctrl.dt;
command = clamp(previous + clamp(limited - previous, -maxStep, maxStep), -cap, cap);
end


function cap = tandemTorqueBounds(p, x)
cap = p.motorTorqueMax * ones(4, 1);
if isfield(p, 'motorSpeed_radps')
    spin = abs(x(4) - x(6) * p.yw) / p.wheelRadius;
    spin = clamp(spin, p.motorSpeed_radps(1), p.motorSpeed_radps(end));
    cap = interp1(p.motorSpeed_radps, p.motorEnvelope, spin);
end
end


function [tau, info] = approximateEquilibrium(p, u, betaMagnitude, r, pid, derivative, previous)
% Residual form keeps a physically clipped seed even when a trim is infeasible.
beta = -betaMagnitude;
cap = min(tandemTorqueBounds(p, [0;0;0;u;u*tan(beta);r]), ...
    0.995 * p.mu * p.Fz * p.wheelRadius);
if isempty(previous), previous = pid.legacyHoldFF; end
seeds = [previous, cap .* [0.95;0.90;-0.95;-0.95], ...
    cap .* [-0.95;-0.90;0.95;0.95], cap .* [0.90;-0.95;-0.95;0.90], ...
    cap .* [-0.95;0.90;0.90;-0.95], cap * 0.75, ...
    cap .* [-0.75;0.85;-0.65;0.9], cap .* [0.85;-0.75;0.9;-0.65]];
options = optimoptions('lsqnonlin', 'Display', 'off', 'MaxIterations', 25);
best = inf;
for i = 1:size(seeds, 2)
    equation = @(z) [equilibriumResidual(z, beta, u, r, p) - derivative; ...
        0.08 * (z - previous)];
    [trial, errorSquared] = lsqnonlin(equation, clamp(seeds(:, i), -cap, cap), -cap, cap, options);
    if errorSquared < best
        best = errorSquared;
        tau = trial;
    end
    if best < 1e-6, break; end
end
info.maxResidual = norm(equilibriumResidual(tau, beta, u, r, p) - derivative, inf);
end


function mask = settledPhaseMask(t, phase, phaseName, settleTime)
mask = phase == phaseName;
firstIndex = find(mask, 1, 'first');
if isempty(firstIndex)
    mask = false(size(mask));
    return;
end
mask = mask & t >= t(firstIndex) + settleTime;
if nnz(mask) < 10
    mask = phase == phaseName;
end
end


function mask = lastPhaseWindowMask(t, phase, phaseName, windowTime)
mask = phase == phaseName;
lastIndex = find(mask, 1, 'last');
if isempty(lastIndex)
    mask = false(size(mask));
    return;
end
mask = mask & t >= t(lastIndex) - windowTime;
if nnz(mask) < 10
    mask = phase == phaseName;
end
end


function row = emptyCandidate()
row = struct('score', inf, 'completed', false, ...
    'yaw_reference_radps', nan, 'hold_equilibrium_beta_deg', nan, ...
    'pulse1_duration_s', nan, ...
    'pulse1_scale', nan, 'switch_pulse_duration_s', nan, ...
    'switch_pulse_scale', nan, 'switch_yaw_exit_fraction', nan, ...
    'hold_blend', nan, ...
    'mean_beta1_deg', nan, 'mean_beta2_deg', nan, ...
    'beta1_error_deg', inf, 'beta2_error_deg', inf, ...
    'late_mean_beta1_deg', nan, 'late_mean_beta2_deg', nan, ...
    'late_beta1_error_deg', inf, 'late_beta2_error_deg', inf, ...
    'mean_yaw1_radps', nan, 'mean_yaw2_radps', nan, ...
    'yaw1_rmse_radps', inf, 'yaw2_rmse_radps', inf, ...
    'mean_body_x_speed1_mps', nan, 'mean_body_x_speed2_mps', nan, ...
    'minimum_body_x_speed_mps', nan, 'max_abs_yaw_radps', inf, ...
    'max_abs_hold_beta_deg', inf, ...
    'command_saturation_fraction', 1, 'radius1_m', nan, ...
    'radius2_m', nan, 'circle1_fit_rmse_m', inf, ...
    'circle2_fit_rmse_m', inf);
end


function row = candidateRow(sim, ctrl)
row = emptyCandidate();
row.completed = sim.completed;
row.yaw_reference_radps = ctrl.yawRefMagnitude;
row.hold_equilibrium_beta_deg = ctrl.holdEquilibriumBetaDeg;
row.pulse1_duration_s = ctrl.pulse1Duration;
row.pulse1_scale = ctrl.pulse1Scale;
row.switch_pulse_duration_s = ctrl.switchPulseDuration;
row.switch_pulse_scale = ctrl.switchPulseScale;
row.switch_yaw_exit_fraction = ctrl.switchYawExitFraction;
row.hold_blend = ctrl.holdBlend;
row.mean_beta1_deg = sim.meanBeta1Deg;
row.mean_beta2_deg = sim.meanBeta2Deg;
row.beta1_error_deg = abs(sim.meanBeta1Deg + rad2deg(ctrl.betaTarget));
row.beta2_error_deg = abs(sim.meanBeta2Deg - rad2deg(ctrl.betaTarget));
row.late_mean_beta1_deg = sim.lateMeanBeta1Deg;
row.late_mean_beta2_deg = sim.lateMeanBeta2Deg;
row.late_beta1_error_deg = abs(sim.lateMeanBeta1Deg + ...
    rad2deg(ctrl.betaTarget));
row.late_beta2_error_deg = abs(sim.lateMeanBeta2Deg - ...
    rad2deg(ctrl.betaTarget));
row.mean_yaw1_radps = sim.meanYaw1;
row.mean_yaw2_radps = sim.meanYaw2;
row.yaw1_rmse_radps = sim.yawRmse1;
row.yaw2_rmse_radps = sim.yawRmse2;
row.mean_body_x_speed1_mps = sim.meanSpeed1;
row.mean_body_x_speed2_mps = sim.meanSpeed2;
row.minimum_body_x_speed_mps = sim.minimumBodyXSpeed;
row.max_abs_yaw_radps = sim.maxAbsYawRate;
row.max_abs_hold_beta_deg = sim.maxAbsHoldBetaDeg;
row.command_saturation_fraction = sim.commandSaturationFraction;
row.radius1_m = sim.radius1;
row.radius2_m = sim.radius2;
row.circle1_fit_rmse_m = sim.circleResidual1;
row.circle2_fit_rmse_m = sim.circleResidual2;

invalidPenalty = 1000 * (~sim.completed || ...
    ~isfinite(sim.meanBeta1Deg) || ~isfinite(sim.meanBeta2Deg));
row.score = invalidPenalty + row.beta1_error_deg + ...
    row.beta2_error_deg + 1.5 * (row.late_beta1_error_deg + ...
    row.late_beta2_error_deg) + ...
    8 * (sim.yawRmse1 + sim.yawRmse2) + ...
    4 * (sim.speedRmse1 + sim.speedRmse2) + ...
    50 * sim.commandSaturationFraction + ...
    20 * max(0, sim.maxAbsYawRate - ctrl.maxAbsYawRate) + ...
    20 * max(0, 0.65 - sim.minimumBodyXSpeed) + ...
    4 * (sim.circleResidual1 + sim.circleResidual2);
if ~isfinite(row.score)
    row.score = inf;
end
end


function tableOut = robustnessStudy(pBase, ctrl, sensor, mus, seeds)
rows = repmat(struct('mu', nan, 'completion_rate', nan, ...
    'beta1_mean_deg', nan, 'beta1_worst_error_deg', nan, ...
    'beta2_mean_deg', nan, 'beta2_worst_error_deg', nan, ...
    'late_beta1_mean_deg', nan, 'late_beta1_worst_error_deg', nan, ...
    'late_beta2_mean_deg', nan, 'late_beta2_worst_error_deg', nan, ...
    'yaw1_mean_radps', nan, 'yaw2_mean_radps', nan, ...
    'minimum_body_x_speed_mps', nan, 'maximum_abs_yaw_radps', nan, ...
    'maximum_abs_hold_beta_deg', nan, ...
    'maximum_command_saturation_fraction', nan), numel(mus), 1);
for im = 1:numel(mus)
    p = pBase;
    p.mu = mus(im);
    p = refreshTireParams(p);
    sims = cell(numel(seeds), 1);
    for is = 1:numel(seeds)
        sims{is} = simulateCase(p, ctrl, sensor, seeds(is));
    end
    beta1 = cellfun(@(s) s.meanBeta1Deg, sims);
    beta2 = cellfun(@(s) s.meanBeta2Deg, sims);
    lateBeta1 = cellfun(@(s) s.lateMeanBeta1Deg, sims);
    lateBeta2 = cellfun(@(s) s.lateMeanBeta2Deg, sims);
    rows(im).mu = mus(im);
    rows(im).completion_rate = mean(cellfun(@(s) s.completed, sims));
    rows(im).beta1_mean_deg = mean(beta1, 'omitnan');
    rows(im).beta1_worst_error_deg = max(abs(beta1 + ...
        rad2deg(ctrl.betaTarget)), [], 'omitnan');
    rows(im).beta2_mean_deg = mean(beta2, 'omitnan');
    rows(im).beta2_worst_error_deg = max(abs(beta2 - ...
        rad2deg(ctrl.betaTarget)), [], 'omitnan');
    rows(im).late_beta1_mean_deg = mean(lateBeta1, 'omitnan');
    rows(im).late_beta1_worst_error_deg = max(abs(lateBeta1 + ...
        rad2deg(ctrl.betaTarget)), [], 'omitnan');
    rows(im).late_beta2_mean_deg = mean(lateBeta2, 'omitnan');
    rows(im).late_beta2_worst_error_deg = max(abs(lateBeta2 - ...
        rad2deg(ctrl.betaTarget)), [], 'omitnan');
    rows(im).yaw1_mean_radps = mean(cellfun(@(s) s.meanYaw1, sims), 'omitnan');
    rows(im).yaw2_mean_radps = mean(cellfun(@(s) s.meanYaw2, sims), 'omitnan');
    rows(im).minimum_body_x_speed_mps = min(cellfun( ...
        @(s) s.minimumBodyXSpeed, sims));
    rows(im).maximum_abs_yaw_radps = max(cellfun( ...
        @(s) s.maxAbsYawRate, sims));
    rows(im).maximum_abs_hold_beta_deg = max(cellfun( ...
        @(s) s.maxAbsHoldBetaDeg, sims));
    rows(im).maximum_command_saturation_fraction = max(cellfun( ...
        @(s) s.commandSaturationFraction, sims));
end
tableOut = struct2table(rows);
end


function writeOutputs(outDir, p, sensor, ctrl, sim, candidates, ...
        robustness, eqInfo)
timeSeries = table(sim.t, sim.x(:, 1), sim.x(:, 2), sim.x(:, 3), ...
    sim.x(:, 4), sim.x(:, 5), sim.x(:, 6), ...
    rad2deg(sim.beta), rad2deg(sim.betaEstimate), ...
    rad2deg(sim.betaControl), ...
    sim.speedMeasured, sim.yawMeasured, ...
    sim.yawReference, sim.command(:, 1), sim.command(:, 2), ...
    sim.command(:, 3), sim.command(:, 4), sim.loop1Angle, ...
    sim.loop2Angle, sim.phase, 'VariableNames', ...
    {'time_s', 'x_m', 'y_m', 'heading_rad', 'body_u_mps', ...
    'body_v_mps', 'yaw_rate_radps', 'beta_deg', 'beta_estimate_deg', ...
    'beta_control_filtered_deg', ...
    'odom_body_x_mps', 'imu_yaw_rate_radps', 'yaw_ref_radps', ...
    'tau_FL_Nm', 'tau_FR_Nm', 'tau_RL_Nm', 'tau_RR_Nm', ...
    'loop1_yaw_angle_rad', 'loop2_yaw_angle_rad', 'phase'});
writetable(timeSeries, fullfile(outDir, 'best_timeseries.csv'));
writetable(robustness, fullfile(outDir, 'robustness_mu.csv'));

fid = fopen(fullfile(outDir, 'summary.txt'), 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, 'Figure-eight drift MATLAB design\n\n');
fprintf(fid, ['ROS 2 migration status: NOT performed; this output is ' ...
    'MATLAB-only pending user approval.\n']);
if ctrl.betaFeedbackEnabled
    fprintf(fid, ['Controller observations: body-x odometry speed + IMU ' ...
        'yaw rate, with estimated-beta outer-loop feedback. True beta ' ...
        'is scoring only.\n\n']);
else
    fprintf(fid, ['Controller observations: body-x odometry speed + IMU ' ...
        'yaw rate only.\n']);
    fprintf(fid, ['Beta feedback: DISABLED. Estimated and true beta are ' ...
        'diagnostic/scoring signals only and cannot change yaw ' ...
        'reference, hold feedforward, or wheel torque.\n\n']);
end
fprintf(fid, 'Vehicle: m=%.2f kg, wheel radius=%.3f m, nominal mu=%.2f\n', ...
    p.m, p.wheelRadius, p.mu);
fprintf(fid, 'Torque limit: %.2f Nm; command slew %.2f Nm/s\n', ...
    ctrl.softwareTorqueMax, ctrl.commandSlew);
fprintf(fid, 'Target: body-x speed %.2f m/s, yaw +/-%.2f rad/s, beta -/+%.1f deg\n', ...
    ctrl.speedRef, ctrl.yawRefMagnitude, rad2deg(ctrl.betaTarget));
fprintf(fid, 'Hold feedforward equilibrium was solved at |beta|=%.1f deg\n', ...
    ctrl.holdEquilibriumBetaDeg);
fprintf(fid, 'Each hold duration: %.1f drift laps (integrated yaw %.2f rad)\n', ...
    ctrl.loopAngle / (2 * pi), ctrl.loopAngle);
if ctrl.betaFeedbackEnabled
    fprintf(fid, ['Strong beta outer loop: deadband=+/-%.1f deg, Kp=%.2f ' ...
        '(rad/s)/rad, Ki=%.2f (rad/s)/(rad*s), max yaw correction ' ...
        '%.2f rad/s\n'], ...
        rad2deg(ctrl.betaControlDeadband), ctrl.betaYawKp, ...
        ctrl.betaYawKi, ctrl.maxBetaYawCorrection);
    fprintf(fid, ['Beta control conditioning: low-pass tau=%.2f s, rate ' ...
        'limit=%.1f deg/s, enable delay/ramp=%.2f/%.2f s\n'], ...
        ctrl.betaControlFilterTau, rad2deg(ctrl.betaControlRateLimit), ...
        ctrl.betaOuterLoopDelay, ctrl.betaOuterLoopRamp);
    fprintf(fid, ['High-beta safety: threshold %.1f deg, Kp=%.2f, ' ...
        'additional max yaw reduction %.2f rad/s, delay/ramp ' ...
        '%.2f/%.2f s\n'], ...
        rad2deg(ctrl.betaEmergencyThreshold), ctrl.betaEmergencyKp, ...
        ctrl.maxBetaEmergencyYawReduction, ctrl.betaEmergencyDelay, ...
        ctrl.betaEmergencyRamp);
    fprintf(fid, ['Beta hold-FF scheduler: Kp=%.2f per rad, delay/ramp ' ...
        '%.2f/%.2f s, high-beta deadband %.1f deg\n'], ...
        ctrl.betaHoldBlendKp, ctrl.betaHoldBlendDelay, ...
        ctrl.betaHoldBlendRamp, rad2deg(ctrl.betaHoldBlendDeadband));
end
fprintf(fid, 'Pulse 1: duration %.3f s, scale %.2f, [%+.3f %+.3f %+.3f %+.3f] Nm\n', ...
    ctrl.pulse1Duration, ctrl.pulse1Scale, ctrl.pulse1);
if ctrl.betaFeedbackEnabled
    fprintf(fid, ['Pulse 1 exit: after %.2f s minimum, when yaw >= %.2f ' ...
        'of positive reference; %.2f s hard timeout\n'], ...
        ctrl.pulse1MinDuration, ctrl.pulse1YawExitFraction, ...
        ctrl.pulse1Duration);
else
    fprintf(fid, ['Pulse 1 exit: fixed duration %.2f s; yaw-triggered ' ...
        'early exit disabled\n'], ctrl.pulse1Duration);
end
fprintf(fid, ['Switch pulse: duration %.3f s, scale %.2f, ' ...
    '[%+.3f %+.3f %+.3f %+.3f] Nm\n'], ...
    ctrl.switchPulseDuration, ctrl.switchPulseScale, ctrl.switchPulse);
if ctrl.betaFeedbackEnabled
    fprintf(fid, ['Switch exit: after %.2f s minimum, when yaw <= %.2f ' ...
        'of negative reference; %.2f s hard timeout\n'], ...
        ctrl.switchPulseMinDuration, ctrl.switchYawExitFraction, ...
        ctrl.switchPulseDuration);
else
    fprintf(fid, ['Switch exit: fixed duration %.2f s; yaw-triggered ' ...
        'early exit disabled\n'], ctrl.switchPulseDuration);
end
fprintf(fid, 'Hold 1 FF: [%+.5f %+.5f %+.5f %+.5f] Nm\n', ctrl.hold1FF);
fprintf(fid, 'Hold 2 FF: [%+.5f %+.5f %+.5f %+.5f] Nm\n', ctrl.hold2FF);
fprintf(fid, 'Equilibrium residual [udot vdot rdot]: [%+.2e %+.2e %+.2e]\n', ...
    eqInfo.residual);
fprintf(fid, 'Equilibrium tyre utilization: [%.3f %.3f %.3f %.3f]\n\n', ...
    eqInfo.utilization);

fprintf(fid, 'Nominal full-noise run:\n');
fprintf(fid, '  completed=%d, final loop angles=[%.3f %.3f] rad\n', ...
    sim.completed, sim.loop1Final, sim.loop2Final);
fprintf(fid, '  circle 1: beta=%+.2f +/- %.2f deg, yaw=%+.3f rad/s, body-u=%.3f m/s\n', ...
    sim.meanBeta1Deg, sim.stdBeta1Deg, sim.meanYaw1, sim.meanSpeed1);
fprintf(fid, '  circle 2: beta=%+.2f +/- %.2f deg, yaw=%+.3f rad/s, body-u=%.3f m/s\n', ...
    sim.meanBeta2Deg, sim.stdBeta2Deg, sim.meanYaw2, sim.meanSpeed2);
fprintf(fid, ['  last 0.8 s beta: circle 1=%+.2f +/- %.2f deg, ' ...
    'circle 2=%+.2f +/- %.2f deg\n'], ...
    sim.lateMeanBeta1Deg, sim.lateStdBeta1Deg, ...
    sim.lateMeanBeta2Deg, sim.lateStdBeta2Deg);
fprintf(fid, ['  per-lap beta circle 1: lap 1=%+.2f +/- %.2f deg, ' ...
    'lap 2=%+.2f +/- %.2f deg\n'], ...
    sim.lapMeanBetaDeg(1, 1), sim.lapStdBetaDeg(1, 1), ...
    sim.lapMeanBetaDeg(1, 2), sim.lapStdBetaDeg(1, 2));
fprintf(fid, ['  per-lap beta circle 2: lap 1=%+.2f +/- %.2f deg, ' ...
    'lap 2=%+.2f +/- %.2f deg\n'], ...
    sim.lapMeanBetaDeg(2, 1), sim.lapStdBetaDeg(2, 1), ...
    sim.lapMeanBetaDeg(2, 2), sim.lapStdBetaDeg(2, 2));
fprintf(fid, ['  per-lap yaw circle 1=[%+.3f %+.3f], ' ...
    'circle 2=[%+.3f %+.3f] rad/s\n'], ...
    sim.lapMeanYawRate(1, 1), sim.lapMeanYawRate(1, 2), ...
    sim.lapMeanYawRate(2, 1), sim.lapMeanYawRate(2, 2));
fprintf(fid, '  beta estimator RMSE=[%.2f %.2f] deg\n', ...
    sim.betaEstimatorRmse1Deg, sim.betaEstimatorRmse2Deg);
fprintf(fid, '  yaw RMSE=[%.3f %.3f] rad/s, speed RMSE=[%.3f %.3f] m/s\n', ...
    sim.yawRmse1, sim.yawRmse2, sim.speedRmse1, sim.speedRmse2);
fprintf(fid, '  fitted radii=[%.3f %.3f] m, fit RMSE=[%.3f %.3f] m\n', ...
    sim.radius1, sim.radius2, sim.circleResidual1, sim.circleResidual2);
fprintf(fid, '  peak |yaw|=%.3f rad/s, minimum body-u=%.3f m/s, peak ground speed=%.3f m/s\n', ...
    sim.maxAbsYawRate, sim.minimumBodyXSpeed, sim.maximumGroundSpeed);
fprintf(fid, '  peak |beta| during holds=%.2f deg\n', sim.maxAbsHoldBetaDeg);
fprintf(fid, '  command saturation=%.1f%%\n\n', ...
    100 * sim.commandSaturationFraction);

fprintf(fid, 'Independent five-seed check with one fixed controller:\n');
for i = 1:height(robustness)
    q = robustness(i, :);
    fprintf(fid, ['  mu=%.2f complete=%.0f%% beta=[%+.1f %+.1f]deg ' ...
        'late=[%+.1f %+.1f]deg ' ...
        'worst beta error=[%.1f %.1f]deg yaw=[%+.2f %+.2f]rad/s ' ...
        'min-u=%.2f peak-yaw=%.2f peak-beta=%.1fdeg sat=%.1f%%\n'], ...
        q.mu, 100 * q.completion_rate, q.beta1_mean_deg, ...
        q.beta2_mean_deg, q.late_beta1_mean_deg, ...
        q.late_beta2_mean_deg, q.beta1_worst_error_deg, ...
        q.beta2_worst_error_deg, q.yaw1_mean_radps, ...
        q.yaw2_mean_radps, q.minimum_body_x_speed_mps, ...
        q.maximum_abs_yaw_radps, ...
        q.maximum_abs_hold_beta_deg, ...
        100 * q.maximum_command_saturation_fraction);
end

fprintf(fid, '\nSearch: %d candidates; top score %.3f\n', ...
    height(candidates), candidates.score(1));
fprintf(fid, 'Sensor model: gyro noise %.3f rad/s, speed noise %.3f m/s\n', ...
    sensor.gyroNoiseStd, sensor.speedNoiseStd);
end


function makePlots(outDir, p, ctrl, sim, robustness)
colors = lines(4);
f = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1250 900]);
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile;
plot(sim.t, sim.x(:, 4), 'LineWidth', 1.2); hold on;
yline(ctrl.speedRef, 'k--');
grid on; ylabel('body u (m/s)');
nexttile;
plot(sim.t, sim.x(:, 6), 'LineWidth', 1.2); hold on;
plot(sim.t, sim.yawReference, 'k--', 'LineWidth', 1.0);
grid on; ylabel('yaw rate (rad/s)'); legend('true', 'reference');
nexttile;
plot(sim.t, rad2deg(sim.beta), 'LineWidth', 1.2); hold on;
plot(sim.t, rad2deg(sim.betaEstimate), 'LineWidth', 0.9);
plot(sim.t, rad2deg(sim.betaControl), 'LineWidth', 0.9);
yline(-rad2deg(ctrl.betaTarget), 'k--');
yline(rad2deg(ctrl.betaTarget), 'k--');
grid on; ylabel('\beta (deg)');
if ctrl.betaFeedbackEnabled
    legend('true', 'raw estimate', 'filtered control', 'targets');
else
    legend('true', 'unused raw estimate', ...
        'unused filtered estimate', '30 deg guides');
end
nexttile;
plot(sim.t, sim.command, 'LineWidth', 1.0); hold on;
yline(p.motorTorqueMax, 'k--'); yline(-p.motorTorqueMax, 'k--');
grid on; ylabel('torque (Nm)'); xlabel('time (s)');
legend('FL', 'FR', 'RL', 'RR', 'Location', 'eastoutside');
title(tiledlayoutTitle(ctrl, sim));
exportgraphics(f, fullfile(outDir, 'states_and_commands.png'), ...
    'Resolution', 180);
close(f);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1000 760]);
hold on; axis equal; grid on;
m1 = sim.phase == "pulse1" | sim.phase == "hold1";
m2 = sim.phase == "switch_pulse" | sim.phase == "hold2";
other = ~(m1 | m2);
plot(sim.x(other, 1), sim.x(other, 2), '-', 'Color', [0.5 0.5 0.5]);
plot(sim.x(m1, 1), sim.x(m1, 2), '-', 'Color', colors(1, :), ...
    'LineWidth', 1.7);
plot(sim.x(m2, 1), sim.x(m2, 2), '-', 'Color', colors(2, :), ...
    'LineWidth', 1.7);
switchIndex = find(sim.phase == "switch_pulse", 1, 'first');
if ~isempty(switchIndex)
    plot(sim.x(switchIndex, 1), sim.x(switchIndex, 2), 'ko', ...
        'MarkerFaceColor', 'y', 'MarkerSize', 7);
end
quiver(sim.x(1:30:end, 1), sim.x(1:30:end, 2), ...
    cos(sim.x(1:30:end, 3)), sin(sim.x(1:30:end, 3)), ...
    0.18, 'Color', [0.25 0.25 0.25]);
xlabel('x (m)'); ylabel('y (m)');
legend('accel/stop', 'circle 1', 'switch + circle 2', ...
    'direction switch', 'Location', 'best');
title(sprintf('Figure-eight drift trajectory, fitted radii %.2f / %.2f m', ...
    sim.radius1, sim.radius2));
exportgraphics(f, fullfile(outDir, 'trajectory.png'), 'Resolution', 180);
close(f);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [120 120 1000 520]);
plot(robustness.mu, robustness.beta1_mean_deg, '-o', ...
    'LineWidth', 1.4); hold on;
plot(robustness.mu, robustness.beta2_mean_deg, '-o', ...
    'LineWidth', 1.4);
yline(-rad2deg(ctrl.betaTarget), 'k--');
yline(rad2deg(ctrl.betaTarget), 'k--');
grid on; xlabel('\mu'); ylabel('mean hold \beta (deg)');
legend('circle 1', 'circle 2', '-30 deg target', '+30 deg target', ...
    'Location', 'best');
title('One fixed controller across friction values');
exportgraphics(f, fullfile(outDir, 'robustness_mu.png'), ...
    'Resolution', 180);
close(f);
end


function textOut = tiledlayoutTitle(ctrl, sim)
textOut = sprintf(['Figure-eight: beta %.1f / %.1f deg, ' ...
    'yaw reference +/-%.2f rad/s'], ...
    sim.meanBeta1Deg, sim.meanBeta2Deg, ctrl.yawRefMagnitude);
end


function p = refreshTireParams(p)
p.Fz = p.m * p.g / 4 * ones(4, 1);
end


function dx = bodyOde(x, torque, p)
[Fx, Fy] = tireForces(x(4), x(5), x(6), torque, p);
psi = x(3);
u = x(4);
v = x(5);
r = x(6);
dx = zeros(6, 1);
dx(1) = u * cos(psi) - v * sin(psi);
dx(2) = u * sin(psi) + v * cos(psi);
dx(3) = r;
dx(4) = (sum(Fx) - bodyDrag(u, p)) / p.m + v * r;
dx(5) = sum(Fy) / p.m - u * r;
dx(6) = sum(p.xw .* Fy - p.yw .* Fx) / p.Iz;
end


function [Fx, Fy, utilization] = tireForces(u, v, r, torque, p)
muFz = p.mu * p.Fz;
Fx = clamp(torque(:) / p.wheelRadius, -0.995 * muFz, 0.995 * muFz);
vx = u - r * p.yw;
vy = v + r * p.xw;
alpha = atan2(vy, max(abs(vx), 0.08));
lateralCapacity = sqrt(max(muFz .^ 2 - Fx .^ 2, 0));
Fy = clamp(-p.Calpha .* alpha, -lateralCapacity, lateralCapacity);
utilization = sqrt(Fx .^ 2 + Fy .^ 2) ./ max(muFz, 1e-9);
end


function value = bodyDrag(u, p)
value = p.rollForce * tanh(u / 0.08) + p.dragCoeff * u * abs(u);
end


function next = rk4Step(f, x, dt)
k1 = f(x);
k2 = f(x + 0.5 * dt * k1);
k3 = f(x + 0.5 * dt * k2);
k4 = f(x + dt * k3);
next = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end


function [center, radius, residual] = fitCircle(x, y)
x = x(:);
y = y(:);
good = isfinite(x) & isfinite(y);
x = x(good);
y = y(good);
if numel(x) < 3
    center = [nan; nan];
    radius = nan;
    residual = nan;
    return;
end
q = [2 * x, 2 * y, ones(size(x))] \ (x .^ 2 + y .^ 2);
center = q(1:2);
radius = sqrt(max(q(3) + sum(center .^ 2), 0));
residual = sqrt(mean((hypot(x - center(1), y - center(2)) - radius) .^ 2));
end


function beta = betaFromUv(u, v)
if hypot(u, v) < 0.03
    beta = 0;
else
    beta = atan2(v, max(u, 0.02));
end
end


function difference = angleDifference(a, b)
difference = atan2(sin(a - b), cos(a - b));
end


function mirrored = mirrorWheels(values)
mirrored = values([2, 1, 4, 3]);
end


function y = smoothstep(x)
x = clamp(x, 0, 1);
y = x .^ 2 .* (3 - 2 * x);
end


function y = dsmoothstep(x)
x = clamp(x, 0, 1);
y = 6 * x .* (1 - x);
end


function y = clamp(x, lower, upper)
y = min(max(x, lower), upper);
end


function value = safeMean(x)
if isempty(x)
    value = nan;
else
    value = mean(x, 'omitnan');
end
end


function value = safeStd(x)
if isempty(x)
    value = nan;
else
    value = std(x, 'omitnan');
end
end


function value = safeRms(x)
if isempty(x)
    value = inf;
else
    value = sqrt(mean(x .^ 2, 'omitnan'));
end
end


function value = safeMax(x, defaultValue)
if isempty(x)
    value = defaultValue;
else
    value = max(x, [], 'all', 'omitnan');
end
end


function value = safeMin(x, defaultValue)
if isempty(x)
    value = defaultValue;
else
    value = min(x, [], 'all', 'omitnan');
end
end
