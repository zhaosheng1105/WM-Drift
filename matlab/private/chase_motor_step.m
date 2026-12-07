function [command,actual]=chase_motor_step(raw,previous,actual,ctx,x)
if ~ctx.native
 [command,actual]=ctx.model.actuators(raw,previous,actual,ctx.pid,ctx.p,x);
else
 % Native motor lag exists inside CarSim. This is a shadow proxy only;
 % the real solver receives command once, without an external lag cascade.
 command=ctx.model.command(raw,previous,ctx.pid,ctx.p,x);
 actual=command+(actual-command)*exp(-ctx.pid.dt/ctx.p.motorTimeConstant);
end
end
