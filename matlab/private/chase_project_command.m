function command=chase_project_command(raw,last,x,ctx)
% Batched evaluation of the same state-dependent command projection as PID.
p=ctx.p;
spin=abs(x(4,:)-p.yw*x(6,:))/p.wheelRadius;
spin=min(max(spin,p.motorSpeed_radps(1)),p.motorSpeed_radps(end));
cap=interp1(p.motorSpeed_radps,p.motorEnvelope,spin);
limited=min(max(raw,-cap),cap);
rate=ctx.pid.commandSlew*ctx.pid.dt;
command=min(max(last+min(max(limited-last,-rate),rate),-cap),cap);
end
