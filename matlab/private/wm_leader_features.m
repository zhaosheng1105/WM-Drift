function [f,h]=wm_leader_features(speed,accel,h,dt)
% Causal leader dynamics in SI units, using two filtered accelerations.
if isempty(h),h=[accel;accel];end
w=exp(-dt./[.12;.43]);h=w.*h+(1-w)*accel;
j=(accel-h(1))/.12;j2=(h(1)-h(2))/.31;
f=[1;speed;accel;h;j;j2;accel*speed;j*speed;accel*abs(accel)];
end
