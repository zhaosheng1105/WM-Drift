function result = chase_closed_loop(cfg, route, schedule, p, pid, sensor, model)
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


options=chase_control_options(cfg.phase2);
planarTires = isempty(model.plant) && ~isempty(options.nativeTire);
ctx=struct('cfg',cfg,'route',route,'schedule',schedule,'p',p,'pid',pid,'sensor',sensor,'model',model,...
 'arcGap',arcGap,'tireTorque',tireTorque,'trimOptions',trimOptions,'options',options,'native',~isempty(model.plant));
ctx.model.plant=[];
ctx.cfg=rmfield(ctx.cfg,{'profile','duration','slowdownDepth','slowdownCenter_s','slowdownWidth_s',...
 'leadMeanSpeed','leadVariation','crossoverSpeedDrop','leadSpeedProfile',...
 'cachedSchedule','phase2','outputDir','saveResults','leadDwell'});
if isfield(ctx.cfg,'leadPulsePasses'),ctx.cfg=rmfield(ctx.cfg,'leadPulsePasses');end
state.x = x;
state.cmd = cmd;
state.actual = actual;
state.previousSpeed = previousSpeed;
state.previousYaw = previousYaw;
state.speedIntegral = speedIntegral;
state.yawIntegral = yawIntegral;
state.previousLobe = previousLobe;
state.referenceSpeed = referenceSpeed;
state.trim = trim;
state.chaseS = chaseS;
state.lambda=1; state.lastReference=referenceSpeed;
state.rngState=stream.State;
packets=cell(n,1);receivedPackets=cell(n,1); lastPacket=[]; lastSequence=-1; prediction=cell(n,1);
states=cell(n,1); controlLog=cell(n,1); timing=zeros(n,3); messageLog=zeros(n,5); coordinatorLog=zeros(n,6);
isNext=false;
isMpc=options.method=="NMPC";
if isNext || isMpc
    phase3Log=cell(n,1); screenLog=false(n,1); plan=[]; planStart=0;
    assert(ctx.native && ~isempty(options.nativeTire),'Stage 3 requires native tire telemetry.');
end
if ctx.native
 names=string(model.plant.exportNames);actualChannels=startsWith(names,'M_Mtr');
 assert(nnz(actualChannels)==4,'Native actual motor channels missing');
 state.actual=native(1,actualChannels)'/options.torqueScale;
 if ~isempty(options.nativeTire)
     assert(abs(options.nativeTire.dt-dt*options.physicalTimeScale)<1e-10,...
         'Native tire model sample time differs from CarSim.');
     measured=carsim_tire_state(native(1,:),names);
     state.tire=carsim_tire_initialize(measured,state.x,options.nativeTire);
 end
elseif planarTires
    state.tire = initializePlanarTires(x, cmd, options.nativeTire);
end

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
    packets{k}=struct('seq',k,'sample_time_s',t,'receive_time_s',t+options.delaySteps*dt,...
      'frame_id',"world_CG",'position',leaderPos,'velocity',leaderSpeed*leadTangent,...
      'yaw',leaderYaw,'yaw_rate',leaderSpeed*leadCurvature,'acceleration',leaderAccel,...
      'acceleration_source',"current_environment_measurement",'acceleration_filter_delay_s',0,...
      'station',leadS,'speed',leaderSpeed,'branch',floor(leadS/route.halfLength));
    if k==1
        packets{1}.receive_time_s=t; % synchronized initial packet precedes delayed delivery
        lastPacket=packets{1};lastSequence=1; % same initial synchronized message for all methods
        if options.runTests
            testReport=chase_core_tests(state,lastPacket,ctx,stream.State);
        end
    end
    controlStart=tic;
    incoming=[]; index=k-options.delaySteps;
    if index>0 && mod(index-1,options.messageEvery)==0, incoming=packets{index};end
    [lastPacket,lastSequence,packetInfo]=chase_receive_packet(lastPacket,lastSequence,incoming,t);
    receivedPackets{k}=lastPacket;
    leader=chase_forecast_leader(lastPacket,t,0,ctx);
    state.rngState=stream.State;states{k}=state;
    decision=struct('lambda',state.lambda,'fallback',false,'feasible',true,'evaluated',0,'cost',NaN,'noFeasible',false,'timeout',false);
    if any(options.method==["R","P"]) && mod(k-1,options.coordinateEvery)==0
        [decision,prediction{k},screened]=chase_coordinate_reference(state,lastPacket,t,ctx,stream.State);
        state.lambda=decision.lambda;
        if isNext
            planStart=k;
            screenLog(k)=screened;
            if ~screened
                phase3Log{k}=struct('sample',k,'measuredAt_s',t*options.physicalTimeScale,...
                    'plannedMultiplier',prediction{k}.referenceMultiplier,'plannedFirstCommand',prediction{k}.command(1,:)');
            end
        end
    elseif isMpc && mod(k-1,options.phase3.mpcEvery)==0
        [plan,phase3Log{k}]=chase_nmpc(state,lastPacket,t,ctx,plan);
        planStart=k;
    elseif options.shadowEvery>0 && mod(k-1,options.shadowEvery)==0
        shadowStart=tic;
        [~,prediction{k}]=chase_rollout(state,lastPacket,t,ctx,1,stream.State);
        timing(k,3)=toc(shadowStart);
    end
    noise=[randn(stream);randn(stream)];
    applied=state.lambda;
    if isNext,applied=chase_release_reference(applied,k-planStart+1,options.phase3);end
    [state,log]=chase_control_step(state,leader,ctx,applied,noise);
    if isMpc && ~log.protect && ~isempty(plan)
        index=k-planStart+1;
        planned=plan(:,index);
        state.cmd=ctx.model.command(planned,log.previousCommand,ctx.pid,ctx.p,state.x);
        log.mpcCommandProjection_Nm=norm(state.cmd-planned,inf)*options.torqueScale;
        w=[log.weights,ctx.pid.yawVector];
        trim=w\(state.cmd-log.nominalCommand);
        state.speedIntegral=bound(state.speedIntegral+ctx.pid.dt*options.awGain*trim(1)/ctx.pid.speedKi,...
            -ctx.pid.speedIntegralLimit,ctx.pid.speedIntegralLimit);
        state.yawIntegral=bound(state.yawIntegral+ctx.pid.dt*options.awGain*trim(2)/ctx.pid.yawKi,...
            -ctx.pid.yawIntegralLimit,ctx.pid.yawIntegralLimit);
    end
    state.rngState=stream.State;
    timing(k,1)=toc(controlStart)-timing(k,3);controlLog{k}=log;
    messageLog(k,:)=[lastSequence,t-lastPacket.sample_time_s,packetInfo.accepted,packetInfo.rejected,leader.valid];
    coordinatorLog(k,:)=[applied,decision.noFeasible,decision.feasible,decision.evaluated,decision.cost,decision.timeout];
    x = state.x;
    cmd = state.cmd;
    actual = state.actual;
    previousSpeed = state.previousSpeed;
    previousYaw = state.previousYaw;
    speedIntegral = state.speedIntegral;
    yawIntegral = state.yawIntegral;
    previousLobe = state.previousLobe;
    referenceSpeed = state.referenceSpeed;
    trim = state.trim;
    chaseS = state.chaseS;
    chaseSpeed=log.chaseSpeed;
    beta=log.beta;
    course=log.course;
    position=log.position;
    trackError=log.trackError;
    betaRef=log.betaRef;
    betaGradient=log.betaGradient;
    gap=log.gap;
    gapRate=log.gapRate;
    rectGap=log.rectGap;
    protect=log.protect;
    referenceYaw=log.referenceYaw;
    targetRate=log.targetRate;
    trimStatus=log.trimStatus;
    raw=log.raw;
    holdFF=log.holdFF;
    weights=log.weights;
    speedError=log.speedError;
    yawError=log.yawError;
    bodySpeedRef=log.bodySpeedRef;
    referenceSpeed=log.referenceSpeed;
    nominalRequestedSpeed=log.nominalRequestedSpeed;
    integralBefore=log.integralBefore;
    measuredDerivative=log.measuredDerivative;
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
    previousCommand = log.previousCommand;
    previousTorque = log.previousTorque;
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
        integrationStart=tic;
        if planarTires
            [x, state.tire] = carsim_tire_predict(x, state.tire, cmd, options.nativeTire, 1);
            state.tire.kappaInstant = wheelSlip(x, state.tire, options.nativeTire);
            state.actual = state.tire.motor / options.torqueScale;
            observed = [];
        else
            [x, observed] = tandem_plant_advance(model, x, cmd, actual, dt);
        end
        timing(k,2)=toc(integrationStart);state.x=x;
        if ctx.native
            state.actual=observed(actualChannels)'/options.torqueScale;
            if isfield(state,'tire')
                measured=carsim_tire_state(observed,names);
                state.tire=carsim_tire_initialize(measured,x,options.nativeTire);
            end
        end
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
result.phase2=struct('options',options,'states',{states},'controller',{controlLog},'predictions',{prediction},...
 'timing',timing,'messages',messageLog,'coordinator',coordinatorLog,'context',ctx);
result.phase2.context.model=[]; % no serialized function handles or native instances
result.phase2.sentPackets=packets;result.phase2.receivedPackets=receivedPackets;
if isNext || isMpc
    result.phase3.decisions=phase3Log;
    result.phase3.screenedReference=screenLog;
end
result.phase2.context.trimOptions=[];
if options.offlineReplay
    result.phase2.offlineTruthReplay=chase_offline_replay(states,packets,ctx);
end
if options.runTests,result.phase2.testReport=testReport;end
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


function tire = initializePlanarTires(x, command, model)
b = model.vehicle;
s = b.scale;
z = zeros(4, 1);
tire = struct('steer', z, 'offsetX', z, 'offsetY', z, 'fxOffset', z, ...
    'fyOffset', z, 'mz', z, 'fz', b.staticLoads_N, ...
    'radius', repmat(b.wheelRadius_m, 4, 1), 'elapsed', 0);
tire.rollingMoment = -b.rollingCoefficient * tire.fz .* tire.radius;
tire.motor = command * s.torque;
vx = max(x(4) * s.speed - model.yWheel * x(6) / s.time, 2/3.6);
vy = x(5) * s.speed + model.xWheel * x(6) / s.time;
tire.tanAlpha = vy ./ vx;
candidates = repmat(linspace(-0.25, 0.25, 101), 4, 1);
forces = carsim_tire_force_map(candidates, tire.tanAlpha, tire.fz, model);
desiredForce = (tire.motor + tire.rollingMoment) ./ tire.radius;
[~, best] = min(abs(forces - desiredForce), [], 2);
tire.kappa = candidates(sub2ind(size(candidates), (1:4)', best));
tire.kappaInstant = tire.kappa;
tire.omega = vx .* (1 + tire.kappa) ./ tire.radius;
end


function kappa = wheelSlip(x, tire, model)
s = model.vehicle.scale;
vx = max(x(4) * s.speed - model.yWheel * x(6) / s.time, 2/3.6);
kappa = tire.radius .* tire.omega ./ vx - 1;
end



function [speed, acceleration] = leadSpeed(t, station, route, cfg)
if ~isempty(cfg.leadDwell)
    [speed, acceleration] = leader_dwell_speed(t, cfg.leadDwell);
    return
end
if ~isempty(cfg.leadSpeedProfile)
    pass=round(station / route.halfLength);
    if isfield(cfg,'leadPulsePasses') && ~isempty(cfg.leadPulsePasses) && ~ismember(pass,cfg.leadPulsePasses)
        speed=cfg.leadMeanSpeed;
        acceleration=0;
        return
    end
    values=cfg.leadSpeedProfile;
    assert(numel(values)==size(route.points,1)+1);
    sample=min(mod(station,route.length)/route.step,numel(values)-1-1e-9);
    left=floor(sample)+1;
    fraction=sample-floor(sample);
    rise=values(left+1)-values(left);
    speed=values(left)+fraction*rise;
    acceleration=speed*rise/route.step;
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


function value = wrap(value)
value = atan2(sin(value), cos(value));
end


function value = bound(value, low, high)
value = min(max(value, low), high);
end
