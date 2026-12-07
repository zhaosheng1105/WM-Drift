function cmd=wm_share_peak(cmd,nom,prev,state,betaRef,ctx,uRef,rRef)
% During reversals the nominal tire-response allocator withdraws. Predict
% motor torque over 0.10 s and balance same-side front/rear loads on demand.
% Preserve side sums, the original wheel limits, rates and total trust box.
o=ctx.options;s=o.torqueScale;cfg=ctx.cfg;cap=ctx.model.torqueBounds(state.x)*s;
T=cmd*s;nom=nom*s;prev=prev*s;rate=ctx.pid.commandSlew*ctx.pid.dt*s;
alpha=1-exp(-.10/o.nativeTire.motorTau);
pred=alpha*T+(1-alpha)*state.actual*s;
q=min(max((abs(betaRef)/deg2rad(cfg.betaDegrees)-.82)/.18,0),1);
use=1-q^2;trust=o.nativeAllocationTrust_Nm;
lo=max(max(-cap,prev-rate),nom-trust);hi=min(min(cap,prev+rate),nom+trust);
for j=1:2
 f=j;r=j+2;
 loadFactor=max(abs(pred([f r]))./max(cap([f r]),1));
 blend=use*min(max((loadFactor-.85)/.12,0),1);
 a=max(lo(f)-T(f),T(r)-hi(r));b=min(hi(f)-T(f),T(r)-lo(r));
 if a<=0 && b>=0
   shift=blend*min(max((pred(r)-pred(f))/(2*alpha),a),b);
   if isfield(o.phase3.policy,'headroom')
     % Minimal redistribution above a soft load target. Both hard motor
     % envelopes stay intact and the feasible transfer may be zero.
     excess=max(abs(pred([f r]))-o.phase3.policy.headroom*cap([f r]),0);
     shift=sign(shift)*min(abs(shift),max(excess)/alpha);
   end
   shift=min(max(shift,-ctx.options.phase3.policy.transfer),ctx.options.phase3.policy.transfer);
   T(f)=T(f)+shift;T(r)=T(r)-shift;
 end
end
proposal=T/s;
if isfield(o.phase3.policy,'leaderGain') && norm(proposal-cmd,inf)>1e-9
  scale=o.nativeTire.vehicle.scale;
  x=carsim_tire_predict(state.x,state.tire,[cmd,proposal],o.nativeTire,o.nativeAllocationSteps);
  response=[x(4,:)*scale.speed;atan2(x(5,:),x(4,:));x(6,:)/scale.time];
  target=[uRef*scale.speed;betaRef;rRef/scale.time];err=abs(response-target);
  if any(err(:,2)>err(:,1)+[.003;deg2rad(.10);.003]),return;end
end
cmd=proposal;
end
