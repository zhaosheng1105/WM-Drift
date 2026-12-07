function [mem,dv,dc]=wm_control(o,mem,m,s)
% Task-space world model. The deterministic recurrent state encodes measured
% motion. A two-state Gaussian bias updates from a *matured* prediction only.
[f,h]=wm_features(o,mem.hidden);mem.hidden=h;
q=mem.cursor;
if mem.count>=m.H
    prior=m.rho*mem.z;
    var=m.rho^2*mem.var+.10*m.R;
    gain=var./(var+m.R);
    mem.z=prior+gain.*(o(1:2)-mem.queue(:,q)-prior);
    mem.var=(1-gain).*var;
end
d=m.W'*f;
d=min(max(d,[-.7;-.55]),[.7;.55]);
if isfield(s,'lateralBlend')
 if ~isfield(mem,'lastLateral'), mem.lastLateral=o(2);mem.lateralRate=0;end
 mem.lateralRate=.80*mem.lateralRate+.20*(o(2)-mem.lastLateral)/m.dt;
 mem.lastLateral=o(2);
 d(2)=(1-s.lateralBlend)*d(2)+s.lateralBlend*min(max(m.H*m.dt*mem.lateralRate,-.55),.55);
end
base=o(1:2)+d;
forecast=base+m.rho*min(max(mem.z,[-.4;-.3]),[.4;.3]);
if isfield(s,'persistenceOnly') && s.persistenceOnly,forecast=o(1:2);end
% First-order action effect over a finite horizon: speed closes range,
% course changes lateral travel. Penalize reference effort with diagonal R_u.
T=m.H*m.dt; B=[-T;T*max(o(8),1)]; reg=s.reg(:);
J=T*mem.projection*diag([1,max(o(8),1)]);
action=wm_box_reference(J,reg,forecast,s.limits(:));
mem.a=.78*mem.a+.22*action;
dv=mem.a(1);dc=mem.a(2);
mem.queue(:,q)=base+J*mem.a;
mem.cursor=mod(q,m.H)+1;mem.count=mem.count+1;
mem.forecast=forecast;mem.open=base;mem.postVar=mem.var;
end
