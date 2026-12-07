function [f,hidden]=wm_features(o,hidden)
% Input in SI: distance, lateral error, relative speed, lead acceleration,
% slip angle, reference slip, yaw rate, speed, previous four motor torques.
v=o(:)./[.6;.5;1;1;.5;.5;.6;5;280;280;280;280];
v=min(max(v,-4),4);
if isempty(hidden),hidden=v;else,hidden=.89*hidden+.11*v;end
d=v-hidden;
f=[1;v;hidden;d(1:7).*abs(v(6));v(6:7).*v(8);v(1:2).*abs(v(6));...
    tanh(2*v(5:7));v(5)*v(7);v(9:12).*v(6)];
end
