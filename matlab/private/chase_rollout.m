function [assessment,trace]=chase_rollout(state,packet,now,ctx,lambda,randomState)
% No native solver handles; all states and RNG are copied by value.
assert(isempty(ctx.model.plant));
stream=RandStream('mt19937ar','Seed',0);stream.State=randomState;
N=max(1,round(ctx.options.horizon_s/ctx.pid.dt));
trace=struct('time',now+(0:N)'*ctx.pid.dt,'x',zeros(N+1,6),...
 'actual',zeros(N+1,4),'command',zeros(N,4),'gap',zeros(N+1,1),...
 'betaReference',zeros(N,1),'lambda',lambda,'feasible',true);
trace.x(1,:)=state.x';trace.actual(1,:)=state.actual';
cost=0;feasible=true;minClearance=Inf;initialStation=state.chaseS;
joint=ctx.options.method=="P_next";
if joint
 trace.referenceMultiplier=ones(N,1);
 stage=zeros(N,1); jointStation=state.chaseS;
end
for j=1:N
 leader=chase_forecast_leader(packet,now,(j-1)*ctx.pid.dt,ctx);
 applied=lambda;
 if joint
  applied=chase_release_reference(lambda,j,ctx.options.phase3);
  trace.referenceMultiplier(j)=applied;
 end
 [state,log]=chase_control_step(state,leader,ctx,applied,[randn(stream);randn(stream)]);
 trace.gap(j)=log.gap;trace.betaReference(j)=log.betaRef;
 trace.command(j,:)=state.cmd';
 cap=min(ctx.model.torqueBounds(state.x),ctx.pid.softwareTorqueMax);
 feasible=feasible && leader.valid && log.rectGap>=ctx.cfg.minClearance && ...
  leader.station-state.chaseS>0 && all(abs(state.cmd)<=cap+1e-9) && all(isfinite(state.x));
 minClearance=min(minClearance,log.rectGap);
 betaError=atan2(sin(log.beta-log.betaRef),cos(log.beta-log.betaRef));
 cost=cost+((log.gap-ctx.cfg.targetGap)/.15)^2+.4*(betaError/deg2rad(10))^2+...
  .1*((state.x(6)-log.referenceYaw)/.5)^2+.1*((log.referenceSpeed-log.nominalRequestedSpeed)/.2)^2;
 if isfield(state,'tire')
  [state.x,state.tire]=carsim_tire_predict(state.x,state.tire,state.cmd,ctx.options.nativeTire,1);
  state.actual=state.tire.motor/ctx.options.torqueScale;
 else
  state.x=ctx.model.integrate(state.x,state.actual,ctx.pid.dt);
 end
 trace.x(j+1,:)=state.x';trace.actual(j+1,:)=state.actual';
 if any(~isfinite(state.x)) || norm(state.x(4:6))>100,feasible=false;cost=Inf;break;end
 if joint
  nextLeader=chase_forecast_leader(packet,now,j*ctx.pid.dt,ctx);
  [error,allowed,jointStation]=chase_tracking_residual(state.x,jointStation,nextLeader,ctx);
  stage(j)=sum(error.^2);
  feasible=feasible&&allowed;
 end
end
leader=chase_forecast_leader(packet,now,N*ctx.pid.dt,ctx);
trace.gap(end)=norm(leader.position-state.x(1:2)');
[terminalClearance,terminalOverlap]=tandem_rectangle_clearance(leader.position-state.x(1:2)',leader.yaw,state.x(3),ctx.cfg);
feasible=feasible&&~terminalOverlap&&terminalClearance>=ctx.cfg.minClearance;
feasible=feasible&&state.chaseS>initialStation && norm(state.x(4:5))>.5;
trace.feasible=feasible;
if joint && isfinite(cost)
 cost=sum(stage)+ctx.options.phase3.terminalWeight*stage(end);
 trace.taskCost=cost/N;
end
assessment=struct('cost',cost/N+ctx.options.referencePenalty*((lambda-1)/.05)^2,'feasible',feasible,'minClearance',minClearance);
end
