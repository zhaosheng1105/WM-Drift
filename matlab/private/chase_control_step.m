function [state, log] = chase_control_step(state, leader, ctx, lambda, noise)
% Pure, copied-state implementation of the existing feedforward and PID.
% The context contains a map, not the environment's future speed function.
cfg=ctx.cfg; route=ctx.route; schedule=ctx.schedule; p=ctx.p; pid=ctx.pid;
sensor=ctx.sensor; model=ctx.model;dt=pid.dt;arcGap=ctx.arcGap;
    % Classify sustained cruise from the received leader acceleration, in
    % physical units. A recent nonzero measurement retains the varying-lead
    % settings for one prediction horizon. No programmed future input is read.
    atCruise=abs(leader.acceleration)<.001;
    horizon=ctx.options.phase3.wm.H;
    if ~isfield(state,'cruiseCount'),state.cruiseCount=(horizon-1)*atCruise;end
    if atCruise,state.cruiseCount=min(state.cruiseCount+1,horizon);else,state.cruiseCount=0;end
    if state.cruiseCount==horizon
        cfg.gapGain=.75;cfg.closingGain=.65;cfg.speedFeedforwardGain=3.0;
    end

tireTorque=ctx.tireTorque;trimOptions=ctx.trimOptions;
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
leaderSpeed=leader.speed;leaderAccel=leader.acceleration;leaderPos=leader.position;
leadTangent=leader.tangent;leadCurvature=leader.curvature;leaderYaw=leader.yaw;leadS=leader.station;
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
    wm=ctx.options.phase3.wm; s=ctx.options.nativeTire.vehicle.scale;
    if ~isfield(state,'wm'), state.wm=struct('hidden',[],'z',zeros(2,1),'var',wm.R,'cursor',1,'count',0,'queue',zeros(2,wm.H),'a',zeros(2,1)); end
    obs=[(gap-cfg.targetGap)*s.length;trackError*s.length;gapRate*s.speed;leaderAccel*s.speed/s.time;beta;betaRef;x(6)/s.time;chaseSpeed*s.speed;state.actual*s.torque];
    travel=[cos(course),sin(course)]; normal=[-travel(2),travel(1)];
    chord=offset/max(gap,eps); roadNormal=[-pathTangent(2),pathTangent(1)];
    state.wm.projection=[-dot(chord,travel),-dot(chord,normal);dot(roadNormal,travel),dot(roadNormal,normal)];
    [state.wm,dv,dc]=wm_control(obs,state.wm,wm,ctx.options.phase3.policy);
    if isfield(wm,'leader')
      if ~isfield(state.wm,'leadHidden'),state.wm.leadHidden=[];end
      [lf,state.wm.leadHidden]=wm_leader_features(leader.speed*s.speed,obs(4),state.wm.leadHidden,wm.dt);
      state.wm.leadIncrement=wm.leader.weights'*lf;
      if ~isfield(ctx.options.phase3.policy,'persistenceOnly'),dv=dv+ctx.options.phase3.policy.leaderGain*min(max(state.wm.leadIncrement,-.20),.20);end
    end
    if isfield(wm,'phasePrior')
      [vf,cf]=wm_phase_action(wm.phasePrior,chaseS*s.length,chaseSpeed*s.speed,ctx.options.phase3.policy.phaseGain);dv=dv+vf;dc=dc+cf;
    end
    requestedSpeed=requestedSpeed+dv/s.speed+ctx.options.phase3.policy.geometry*wm_gap_feedforward(leader,state,ctx);
    maxSpeed=cfg.maxSpeed;
    if isfinite(cfg.chaseLateralBudget_mps2)
        aheadStation=chaseS+cfg.chasePreview_s*chaseSpeed/s.time;
        [~,~,aheadCurvature]=sampleRoute(route,aheadStation);
        maxCurvature=max(abs(curvature),abs(aheadCurvature))/s.length;
        curveSpeed=sqrt(cfg.chaseLateralBudget_mps2/max(maxCurvature,.001))/s.speed;
        maxSpeed=max(cfg.minSpeed,min(maxSpeed,curveSpeed));
    end
    if cfg.devWrench>=11 && cfg.devWrench<=14
        q=abs(betaGradient)*cfg.switchHalfLength/(deg2rad(cfg.betaDegrees)*15/8);
        caps=[7.35 7.15 7.65 7.55]*sqrt(ctx.options.nativeTire.vehicle.roadMu/0.64);
        crossSpeed=caps(cfg.devWrench-10);
        maxSpeed=min(maxSpeed,cfg.maxSpeed-(cfg.maxSpeed-crossSpeed/s.speed)*min(q,1)^2);
    end
    nominalRequestedSpeed = bound(requestedSpeed, cfg.minSpeed, maxSpeed);
    requestedSpeed = bound(lambda * nominalRequestedSpeed, cfg.minSpeed, maxSpeed);
    referenceSpeed = referenceSpeed + (requestedSpeed - referenceSpeed) * ...
        dt / (cfg.speedRefFilter + dt);
    [rectGap, overlap] = tandem_rectangle_clearance(offset, leaderYaw, x(3), cfg);
    % Include one torque slew reversal plus motor lag before peak braking.
    brakingDistance = 0.45 * closingSpeed + closingSpeed^2 / (2 * cfg.brakingDecel);
    protect = overlap || rectGap <= cfg.minClearance + brakingDistance || ...
        stationGap <= 0;

    courseRef = pathCourse + dc - atan2(cfg.crossTrackGain * trackError, ...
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
    speedMeasured = max(0, x(4) + sensor.speedNoiseStd * noise(1));
    yawMeasured = x(6) + sensor.gyroNoiseStd * noise(2);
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
        if isfield(ctx.options.phase3.policy,'observer')
            [targetRate,state.wm]=wm_trim_innovation(targetRate,x,state.actual,state.wm,ctx);
        end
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
    integralBefore = [speedIntegral; yawIntegral];
    measuredDerivative = [(speedMeasured - previousSpeed)/dt; (yawMeasured - previousYaw)/dt];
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


previousCommand=cmd;previousTorque=actual;
[nominalCommand, nominalActual]=chase_motor_step(raw,cmd,actual,ctx,x);
allocation=struct('accepted',false,'fallback',false,'costBefore',NaN,'costAfter',NaN,'jacobianNorm',NaN,'envelopeConflict',false);
if cfg.devWrench>0 && ~protect
    [~,~,leftK]=sampleRoute(route,chaseS-.075);
    [~,~,rightK]=sampleRoute(route,chaseS+.075);
    yawAdvance=(rightK-leftK)/.15-betaSecond;
    if cfg.devWrench==15
        sScale=ctx.options.nativeTire.vehicle.scale;
        transition=min(1,abs(betaGradient)*cfg.switchHalfLength/(deg2rad(cfg.betaDegrees)*15/8));
        vNow=hypot(x(4),x(5))*sScale.speed;
        [targetCommand,state]=wm_slip_allocate(state,ctx,referenceSpeed*sScale.speed,courseRef,betaRef,...
            referenceYaw/sScale.time,0.32*leaderAccel*sScale.speed/sScale.time,...
            vNow*curvature*progressSpeed/sScale.time,0.78*yawAdvance*progressSpeed^2/sScale.time^2,1.15+0.65*transition);
    else
        [targetCommand,state]=dwell_wrench_torque(state,ctx,referenceSpeed,courseRef,betaRef,...
            referenceYaw,curvature,progressSpeed,leaderAccel,betaGradient,yawAdvance);
    end
    [cmd,actual]=chase_motor_step(targetCommand,cmd,actual,ctx,x);
elseif any(ctx.options.method==["A","P","P_next"]) && ~protect
 if isfield(state,'tire')
  [cmd,allocation]=carsim_allocate_torque(nominalCommand,cmd,state,bodySpeedRef,betaRef,referenceYaw,ctx);
  if isfield(ctx.options.phase3.policy,'transfer')
    cmd=wm_share_peak(cmd,nominalCommand,previousCommand,state,betaRef,ctx,bodySpeedRef,referenceYaw);
  end
  [~,actual]=chase_motor_step(cmd,cmd,actual,ctx,x);
 else
  [cmd,actual,allocation]=chase_allocate_torque(raw,cmd,actual,x,bodySpeedRef,betaRef,referenceYaw,ctx,targetRate);
 end
else
 cmd=nominalCommand;actual=nominalActual;
end
awCorrection=zeros(2,1);awResidual=zeros(4,1);
if any(ctx.options.method==["A","P","P_next","B0+AW"])
 W=[weights,pid.yawVector];residual=cmd-raw;
 projected=(W'*W+1e-10*eye(2))\(W'*residual);
 awResidual=residual-W*projected;
 awCorrection=ctx.options.awGain*projected./[pid.speedKi;pid.yawKi];
 if ~protect,speedIntegral=bound(speedIntegral+dt*awCorrection(1),-pid.speedIntegralLimit,pid.speedIntegralLimit);end
 yawIntegral=bound(yawIntegral+dt*awCorrection(2),-pid.yawIntegralLimit,pid.yawIntegralLimit);
end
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
state.lastReference=referenceSpeed;
log.cruiseSettings=(state.cruiseCount==horizon);
log.leaderSpeed=leaderSpeed;
log.leaderAccel=leaderAccel;
log.leaderPos=leaderPos;
log.leaderYaw=leaderYaw;
log.leadCurvature=leadCurvature;
log.leadS=leadS;
log.chaseSpeed=chaseSpeed;
log.beta=beta;
log.course=course;
log.position=position;
log.trackError=trackError;
log.betaRef=betaRef;
log.betaGradient=betaGradient;
log.gap=gap;
log.gapRate=gapRate;
log.rectGap=rectGap;
log.protect=protect;
log.referenceYaw=referenceYaw;
log.targetRate=targetRate;
log.trimStatus=trimStatus;
log.raw=raw;
log.holdFF=holdFF;
log.weights=weights;
log.speedError=speedError;
log.yawError=yawError;
log.bodySpeedRef=bodySpeedRef;
log.referenceSpeed=referenceSpeed;
log.nominalRequestedSpeed=nominalRequestedSpeed;
log.integralBefore=integralBefore;
log.measuredDerivative=measuredDerivative;
log.previousCommand=previousCommand;log.previousTorque=previousTorque;
log.nominalCommand=nominalCommand;log.nominalActual=nominalActual;
log.allocation=allocation;log.awCorrection=awCorrection;log.awResidual=awResidual;
log.pidTerms=[pid.speedKp*speedError,pid.speedKi*integralBefore(1),-pid.speedKd*measuredDerivative(1),...
 pid.yawKp*yawError,pid.yawKi*integralBefore(2),-pid.yawKd*measuredDerivative(2)];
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
