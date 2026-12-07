function dv=wm_gap_feedforward(leader,state,ctx)
% Invert the desired Euclidean gap on the known route. Branch identity is
% inherited from the leader's unwrapped station. Differentiate the chord.
r=ctx.route; dt=ctx.options.phase3.wm.H*ctx.pid.dt;
sl=leader.station+leader.speed*dt+.5*leader.acceleration*dt^2;
[pl,tl]=point(sl);sc=sl-ctx.arcGap;
for k=1:3
 [pc,tc]=point(sc); chord=pl-pc;d=norm(chord);
 c=dot(chord,tc)/max(d,eps);if c<.45,dv=0;return;end
 sc=sc+min(max((d-ctx.cfg.targetGap)/c,-.35),.35);
end
[pc,tc]=point(sc);chord=pl-pc;
v=leader.speed+leader.acceleration*dt;
dv=min(max(v*dot(chord,tl)/max(dot(chord,tc),eps)-leader.speed,-.15),.15);
if norm(state.x(1:2)'-leader.position)<ctx.cfg.minClearance,dv=0;end
    function [p,t]=point(s)
        a=mod(s,r.length)/r.step; j=floor(a); w=a-j;
        i1=mod(j,size(r.points,1))+1;i2=mod(j+1,size(r.points,1))+1;
        p=(1-w)*r.points(i1,:)+w*r.points(i2,:);
        t=(1-w)*r.tangents(i1,:)+w*r.tangents(i2,:);t=t/norm(t);
    end
end
