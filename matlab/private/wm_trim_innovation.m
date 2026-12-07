function [target,mem]=wm_trim_innovation(target,x,actual,mem,ctx)
% The nominal inverse-dynamics model supplies a one-step prior for body
% acceleration. Compare it with the next measured motion before computing
% the current feedforward trim. Both rates use the original model units.
rates=ctx.model.bodyDerivative(x,actual);dt=ctx.pid.dt;
if ~isfield(mem,'lastBody') || mem.count~=mem.lastRateCount+1
 mem.rateBias=zeros(3,1);
else
 mismatch=mem.priorRate-(x(4:6)-mem.lastBody)/dt;
 mem.rateBias=.94*mem.rateBias+.06*min(max(mismatch,[-2;-3;-6]),[2;3;6]);
end
mem.lastBody=x(4:6);mem.priorRate=rates(4:6);mem.lastRateCount=mem.count;
target=target+ctx.options.phase3.policy.observer.*mem.rateBias;
end
