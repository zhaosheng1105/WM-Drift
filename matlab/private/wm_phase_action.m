function [dv,dc]=wm_phase_action(prior,station,speed,gains)
% Invert the nominal error and its spatial gradient at a look-ahead point.
phase=2*pi*(station+.45*speed)/prior.L;
[eg,dg]=profile(prior.kg,prior.wg);[ey,dy]=profile(prior.ky,prior.wy);
dv=gains(1)*min(max(speed*dg+.62*eg,-.29),.29);
dc=-gains(2)*min(max(dy+.55*ey/max(speed,1),-.075),.075);
 function [e,de]=profile(k,w)
   co=cos(phase*k);si=sin(phase*k);e=[co,si]*w;
   de=2*pi/prior.L*[-si.*k,co.*k]*w;
 end
end
