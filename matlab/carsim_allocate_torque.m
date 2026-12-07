function [command,info]=carsim_allocate_torque(nominal,previous,state,uRef,betaRef,rRef,ctx)
% Preserve the PID's requested sum and each side's torque while assigning
% the front/rear share using the predicted short-horizon tire response.
model=ctx.options.nativeTire;
s=model.vehicle.scale;
cap=ctx.model.torqueBounds(state.x)*s.torque;
rate=ctx.pid.commandSlew*ctx.pid.dt*s.torque;
nom=nominal*s.torque;
prev=previous*s.torque;
wheelLow=max(-cap,prev-rate);
wheelHigh=min(cap,prev+rate);
conflict=wheelLow>wheelHigh;
wheelLow(conflict)=-cap(conflict);
wheelHigh(conflict)=cap(conflict);
wheelLow=min(wheelLow,nom);
wheelHigh=max(wheelHigh,nom);
trust=ctx.options.nativeAllocationTrust_Nm;
guard=isfield(ctx.options,'nativeAllocationGuard') && ctx.options.nativeAllocationGuard;
if guard
    % The PID owns lobe changes. Recover front/rear allocation authority
    % smoothly as the geometric drift reference settles into a lobe.
    level=abs(betaRef)/deg2rad(ctx.cfg.betaDegrees);
    authority=min(max((level-.82)/.18,0),1);
    trust=trust*authority^2;
end
if trust<.05
    command=nominal;
    info=struct('accepted',false,'fallback',true,'costBefore',NaN,'costAfter',NaN,...
        'jacobianNorm',NaN,'envelopeConflict',any(conflict),'transition_guard',true);
    return;
end
low=max(max(wheelLow(1:2)-nom(1:2),nom(3:4)-wheelHigh(3:4)),-trust);
high=min(min(wheelHigh(1:2)-nom(1:2),nom(3:4)-wheelLow(3:4)),trust);
split=[eye(2);-eye(2)];
target=[uRef*s.speed;betaRef;rRef/s.time];
scale=[.30;deg2rad(4);.15];
steps=ctx.options.nativeAllocationSteps;

perturb=min(high,2); useBackward=perturb<.01;
perturb(useBackward)=max(low(useBackward),-2);
pred=response(nom+split*[zeros(2,1),diag(perturb)]);
nominalResidual=pred(:,1);
G=zeros(3,2);
active=abs(perturb)>.01;
G(:,active)=(pred(:,find(active)+1)-nominalResidual)./perturb(active)';
reg=ctx.options.allocationRegularization;
H=G'*G+(reg/trust^2)*eye(2);
gradient=G'*nominalResidual;
weight=ctx.options.phase3.policy.balance*max(0,(max(abs(nom))-.82*max(cap))/(.18*max(cap)))^2/trust^2;
desire=min(max((nom(3:4)-nom(1:2))/2,-trust),trust);
H=H+weight*eye(2);gradient=gradient-weight*desire;
delta=min(max(-H\gradient,low),high);
% Evaluate the unconstrained candidate and each face of the 2-D box.
choices=[delta,zeros(2,1)];
for i=1:2
    j=3-i;
    for bound=[low(i),high(i)]
        z=zeros(2,1); z(i)=bound;
        z(j)=min(max(-(gradient(j)+H(j,i)*bound)/H(j,j),low(j)),high(j));
        choices(:,end+1)=z; %#ok<AGROW>
    end
end
objective=sum(choices.*(H*choices),1)+2*gradient'*choices;
[~,index]=min(objective);
delta=choices(:,index);
if guard, increments=delta*[1 .5 .25]; else, increments=delta*[1 .5]; end
trial=nom+split*increments;
res=response(trial);
cost0=sum(nominalResidual.^2)+weight*sum(desire.^2);
cost=weight*sum((increments-desire).^2,1)+sum(res.^2,1)+(reg/trust^2)*sum(increments.^2,1);
if guard
    % Keep speed and yaw recovery within one model-error deadband of
    % the unchanged PID prediction. A reduction in beta error alone
    % cannot buy an arbitrarily large speed or yaw error increase.
    tolerated=[.003;.004]./scale([1 3]);
    ok=all(abs(res([1 3],:))<=abs(nominalResidual([1 3]))+tolerated,1);
    cost(~ok)=Inf;
end
[best,index]=min(cost);
accepted=isfinite(best) && best<cost0-1e-8;
command=nominal;
if accepted, command=trial(:,index)/s.torque; end
info=struct('accepted',accepted,'fallback',~accepted,'costBefore',cost0,...
    'costAfter',min(cost0,best),'jacobianNorm',norm(G,'fro'),...
    'envelopeConflict',any(conflict),'nominalNextResidual',nominalResidual,...
    'allocatedNextResidual',res(:,index),'horizon_s',steps*model.dt,...
    'motionTarget',target,'motionScale',scale);

    function err=response(commands)
        if ~isfield(ctx.options,'nativeAllocationPlant') || ctx.options.nativeAllocationPlant=="tire"
            x=carsim_tire_predict(state.x,state.tire,commands/s.torque,model,steps);
        else
            % Matched ablation: keep the search, limits and target identical.
            x=repmat(state.x,1,size(commands,2));
            for scenario=1:size(commands,2)
                motor=state.actual;
                held=commands(:,scenario)/s.torque;
                for k=1:steps
                    motor=held+(motor-held)*exp(-model.dt/model.motorTau);
                    x(:,scenario)=ctx.model.integrate(x(:,scenario),motor,ctx.pid.dt);
                end
            end
        end
        err=[x(4,:)*s.speed;atan2(x(5,:),x(4,:));x(6,:)/s.time]-target;
        err(2,:)=atan2(sin(err(2,:)),cos(err(2,:)));
        err=err./scale;
    end
end
