function [command,actual,info]=chase_allocate_torque(raw,previous,oldActual,x,uRef,betaRef,rRef,ctx,targetRate)
% Motor COMMAND is the decision variable. Actual motor and full tire/body
% dynamics are evaluated for each candidate. One trust-region Gauss-Newton
% step is accepted only against the nonlinear objective and nominal command.
[nominal,nominalActual]=chase_motor_step(raw,previous,oldActual,ctx,x);
cap=min(ctx.model.torqueBounds(x),ctx.pid.softwareTorqueMax);
rate=ctx.pid.commandSlew*ctx.pid.dt;
lo=max(-cap,previous-rate);hi=min(cap,previous+rate);
conflict=lo>hi; lo(conflict)=-cap(conflict);hi(conflict)=cap(conflict);
trust=ctx.options.allocationTrustFraction*cap;
lo=max(lo,nominal-trust);hi=min(hi,nominal+trust);
target=[uRef;betaRef;rRef];scale=[.3;.15;.5];
if isfield(ctx.options,'allocationTargetMode') && ctx.options.allocationTargetMode=="derivative"
 if nargin<10||any(~isfinite(targetRate)),targetRate=[0;0;ctx.cfg.yawResponseGain*(rRef-x(6))];end
 beta=atan2(x(5),x(4));V2=max(x(4)^2+x(5)^2,.25);
 betaRate=(x(4)*targetRate(2)-x(5)*targetRate(1))/V2;
 % Feasible short-time motion target: reuse the baseline feedforward rates,
 % then add finite-bandwidth state-error recovery. Do not demand the entire
 % reference step within one actuator sample.
 target=[x(4);beta;x(6)]+ctx.pid.dt*[targetRate(1)+(uRef-x(4))/.20;...
  betaRate+atan2(sin(betaRef-beta),cos(betaRef-beta))/.25;targetRate(3)];
 scale=ctx.pid.dt*[1.5;.8;4];
end
reg=ctx.options.allocationRegularization;
[res,actual]=response(nominal); cost0=sum((res./scale).^2);
J=zeros(3,4);
for j=1:4
 step=min(.001*max(cap(j),.1),hi(j)-nominal(j));
 if step<1e-8,step=-min(.001*max(cap(j),.1),nominal(j)-lo(j));end
 if abs(step)<1e-10,continue;end
 pert=nominal;pert(j)=pert(j)+step;
 trial=response(pert);J(:,j)=(trial-res)/step;
end
G=J./scale;D=diag(1./max(cap,.01));
delta=-(G'*G+reg*(D'*D)+1e-10*eye(4))\(G'*(res./scale));
candidate=min(max(nominal+delta,lo),hi);
[candidateResidual,candidateActual]=response(candidate);
cost1=sum((candidateResidual./scale).^2)+reg*sum(((candidate-nominal)./max(cap,.01)).^2);
accepted=isfinite(cost1)&&cost1<cost0-1e-12;
command=nominal;actual=nominalActual;
if accepted,command=candidate;actual=candidateActual;end
info=struct('accepted',accepted,'fallback',~accepted,'costBefore',cost0,'costAfter',min(cost0,cost1),...
 'jacobianNorm',norm(J,'fro'),'envelopeConflict',any(conflict),...
 'secondarySlewViolation',max(max(abs(command-previous)-rate,0)),...
 'nominalNextResidual',res,'allocatedNextResidual',candidateResidual);
 function [error,a]=response(c)
  [~,a]=chase_motor_step(c,previous,oldActual,ctx,x);
  y=ctx.model.integrate(x,a,ctx.pid.dt);
  error=[y(4);atan2(y(5),y(4));y(6)]-target;
  error(2)=atan2(sin(error(2)),cos(error(2)));
 end
end
