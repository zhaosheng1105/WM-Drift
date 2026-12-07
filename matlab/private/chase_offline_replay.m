function report=chase_offline_replay(states,packets,ctx)
% OFFLINE DIAGNOSTIC ONLY: future recorded leader messages are intentionally
% replayed to separate predictor-model error from unknown future lead motion.
% This function is never called by the online coordinator or allocator.
assert(ctx.options.method=="B0" && ctx.options.delaySteps==0);
N=round(ctx.options.horizon_s/ctx.pid.dt);rows=[];
for first=1:200:numel(states)-N
 state=states{first};stream=RandStream('mt19937ar','Seed',0);stream.State=state.rngState;
 for j=1:N
  k=first+j-1;leader=chase_forecast_leader(packets{k},packets{k}.sample_time_s,0,ctx);
  [state,~]=chase_control_step(state,leader,ctx,1,[randn(stream);randn(stream)]);
  state.x=ctx.model.integrate(state.x,state.actual,ctx.pid.dt);
 end
 truth=states{first+N};
 s=struct('start_s',packets{first}.sample_time_s,'horizon_s',N*ctx.pid.dt,...
  'state_max_error',max(abs(state.x-truth.x)),'actual_max_error',max(abs(state.actual-truth.actual)),...
  'command_max_error',max(abs(state.cmd-truth.cmd)),...
  'integral_max_error',max(abs([state.speedIntegral-truth.speedIntegral,state.yawIntegral-truth.yawIntegral])));
 if isempty(rows),rows=s;else,rows(end+1)=s;end %#ok<AGROW>
end
report=struct2table(rows);
end
