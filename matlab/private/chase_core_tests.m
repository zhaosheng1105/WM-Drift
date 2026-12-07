function report=chase_core_tests(state,packet,ctx,randomState)
names=strings(0,1);passed=false(0,1);
leader=chase_forecast_leader(packet,0,0,ctx); saved=state; rngBefore=rng;
[one,~]=chase_control_step(state,leader,ctx,1,[0;0]);
[two,~]=chase_control_step(state,leader,ctx,1,[0;0]);
check('pure_state_and_determinism',isequaln(state,saved)&&isequaln(one,two));
[~,trace]=chase_rollout(state,packet,0,ctx,1,randomState);
check('rollout_rng_and_state_isolation',isequaln(rng,rngBefore)&&isequaln(state,saved));
check('one_step_closed_loop_equality',max(abs(trace.x(2,:)'-ctx.model.integrate(...
 stepWithMatchingNoise(state), matchingActual(state),ctx.pid.dt)))<1e-10);
for method=["A","P","B0+AW"]
 coupled=ctx;coupled.options.method=method;
 stream=RandStream('mt19937ar','Seed',0);stream.State=randomState;
 [next,~]=chase_control_step(state,leader,coupled,1,[randn(stream);randn(stream)]);
 [~,forecast]=chase_rollout(state,packet,0,coupled,1,randomState);
 check("same_execution_and_rollout_"+method,max(abs(forecast.x(2,:)'-ctx.model.integrate(next.x,next.actual,ctx.pid.dt)))<1e-10 && ...
  max(abs(forecast.actual(2,:)'-next.actual))<1e-10 && max(abs(forecast.command(1,:)'-next.cmd))<1e-10);
end
[a,~]=chase_coordinate_reference(state,packet,0,ctx,randomState);
reversed=ctx;reversed.options.candidates=fliplr(ctx.options.candidates);
[b,~]=chase_coordinate_reference(state,packet,0,reversed,randomState);
check('candidate_order_invariant',isequaln(a,b));
values=[.95,1,1.05];forward=cell(1,3);backward=cell(1,3);
for z=1:3,[~,forward{z}]=chase_rollout(state,packet,0,ctx,values(z),randomState);end
for z=3:-1:1,[~,backward{z}]=chase_rollout(state,packet,0,ctx,values(z),randomState);end
check('actual_rollout_order_invariant',isequaln(forward,backward));
check('environment_future_not_in_controller_interface',~any(isfield(ctx.cfg,...
 {'slowdownDepth','slowdownCenter_s','slowdownWidth_s','leadMeanSpeed','leadVariation','crossoverSpeedDrop'})));
future=packet;future.seq=2;future.sample_time_s=1;future.receive_time_s=1;
historyA=[packet,future];future.position=future.position+[100,-200];future.speed=99;
future.acceleration=-25;future.station=future.station+100;historyB=[packet,future];
[ca,sa]=causalCall(historyA,0);[cb,sb]=causalCall(historyB,0);
check('changed_future_messages_same_current_command',isequaln(ca,cb)&&isequaln(sa,sb));
delayed=packet;delayed.receive_time_s=.02;delayed.seq=2;
[~,seq,info]=chase_receive_packet(packet,1,delayed,.01);
check('whole_packet_not_delivered_early',seq==1&&info.rejected);
[received,seq,info]=chase_receive_packet(packet,1,delayed,.02);
check('whole_packet_delivery',seq==2&&info.accepted&&isequaln(received,delayed));
old=packet;[received2,seq,info]=chase_receive_packet(received,seq,old,.03);
check('out_of_order_rejected',seq==2&&info.rejected&&isequaln(received2,received));
[received2,seq,info]=chase_receive_packet(received,seq,[],.04);
check('missing_packet_holds_last',seq==2&&info.missing&&isequaln(received2,received));
missing=rmfield(packet,'acceleration');f=chase_forecast_leader(missing,.02,.1,ctx);
check('missing_acceleration_cv_age',f.age==.02&&f.acceleration==0&&abs(f.station-packet.station-.12*packet.speed)<1e-12);
f=chase_forecast_leader(packet,.02,.1,ctx);
check('map_prediction_unwrapped_branch',f.station>packet.station&&f.branch==floor(f.station/ctx.route.halfLength));
cap=min(ctx.model.torqueBounds(state.x),ctx.pid.softwareTorqueMax);
raw=10*cap;[cmd,actual]=chase_motor_step(raw,state.cmd,state.actual,ctx,state.x);
check('command_amplitude_and_slew',all(abs(cmd)<=cap+1e-10)&&all(abs(cmd-state.cmd)<=ctx.pid.commandSlew*ctx.pid.dt+1e-10));
if ~ctx.native
 check('actual_motor_slew',all(abs(actual-state.actual)<=ctx.p.motorTorqueSlew*ctx.pid.dt+1e-10));
end
actx=ctx;actx.options.method="A";
[aa,al]=chase_control_step(state,leader,actx,1,[0;0]);
check('allocation_nonlinear_acceptance',~al.allocation.accepted||al.allocation.costAfter<al.allocation.costBefore);
check('allocation_constraints',all(abs(aa.cmd)<=cap+1e-10)&&all(abs(aa.cmd-state.cmd)<=ctx.pid.commandSlew*ctx.pid.dt+1e-10));
% Synthetic envelope contraction: amplitude has priority; a zero local
% Jacobian must retain a bounded command, not claim physical infeasibility.
contracted=ctx;contracted.p.motorSpeed_radps=[0;10000];contracted.p.motorEnvelope=[.1;.1];
contracted.p.motorTorqueMax=.1;contracted.pid.softwareTorqueMax=.1;
contracted.model.torqueBounds=@(unused).1*ones(4,1);
[cc,~,ci]=chase_allocate_torque(.5*ones(4,1),.5*ones(4,1),.5*ones(4,1),state.x,...
 leader.speed,atan2(state.x(5),state.x(4)),state.x(6),contracted,[0;0;0]);
check('envelope_contraction_priority_and_fallback',all(abs(cc)<=.1+1e-10)&&ci.envelopeConflict&&ci.secondarySlewViolation>0&&isfinite(ci.costAfter));
W=[al.weights,ctx.pid.yawVector];corr=al.awCorrection./ctx.options.awGain.*[ctx.pid.speedKi;ctx.pid.yawKi];
check('antiwindup_units_and_projection',norm(W*corr+al.awResidual-(aa.cmd-al.raw))<1e-8);
[sep,overlap]=tandem_rectangle_clearance([10,0],0,0,ctx.cfg);
[inside,overlapInside]=tandem_rectangle_clearance([0,0],0,0,ctx.cfg);
check('rectangle_separation_and_overlap',sep>0&&~overlap&&inside<=0&&overlapInside);
[touch,~]=tandem_rectangle_clearance([ctx.cfg.bodyLength,0],0,0,ctx.cfg);
[diagonal,~]=tandem_rectangle_clearance([ctx.cfg.bodyLength+1,ctx.cfg.bodyWidth+1],0,0,ctx.cfg);
[rotated,~]=tandem_rectangle_clearance([2,1],.4,-.2,ctx.cfg);
[swapped,~]=tandem_rectangle_clearance([-2,-1],-.2,.4,ctx.cfg);
check('rectangle_touch_diagonal_and_rotation',abs(touch)<1e-10&&diagonal<=sqrt(2)&&abs(rotated-swapped)<1e-10);
report=table(names,passed);assert(all(passed),'Phase 2 core test failed');
 function check(name,value)
  names(end+1,1)=string(name);passed(end+1,1)=logical(value);
  assert(value,'Phase2Test:%s',name);
 end
 function x=stepWithMatchingNoise(s)
  stream=RandStream('mt19937ar','Seed',0);stream.State=randomState;
  [q,~]=chase_control_step(s,leader,ctx,1,[randn(stream);randn(stream)]);x=q.x;
 end
 function tau=matchingActual(s)
  stream=RandStream('mt19937ar','Seed',0);stream.State=randomState;
  [q,~]=chase_control_step(s,leader,ctx,1,[randn(stream);randn(stream)]);tau=q.actual;
 end
 function [decision,next]=causalCall(environmentMessages,now)
  % Environment-side delivery; future arrays never cross the controller API.
  received=[];sequence=-1;
  for z=1:numel(environmentMessages)
   message=environmentMessages(z);
   if message.receive_time_s<=now
    [received,sequence]=chase_receive_packet(received,sequence,message,now);
   end
  end
  [decision,~]=chase_coordinate_reference(state,received,now,ctx,randomState);
  observed=chase_forecast_leader(received,now,0,ctx);
  [next,~]=chase_control_step(state,observed,ctx,decision.lambda,[0;0]);
 end
end
