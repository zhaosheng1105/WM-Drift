function tire=carsim_tire_initialize(tire,x,model)
% Reanchor a prediction at the current measured solver state.
s=model.vehicle.scale;
vel=[x(4:5)*s.speed;x(6)/s.time];
[cx,cy]=wheelVelocity(vel,tire.steer,model);
vxAnchor=tire.radius.*tire.omega./(1+tire.kappaInstant);
use=isfinite(vxAnchor) & vxAnchor>.55 & abs(vxAnchor-cx)<.50;
vxAnchor(~use)=cx(~use);
tire.offsetX=vxAnchor-cx;
tire.offsetY=max(min(vxAnchor.*tire.tanAlphaInstant-cy,.50),-.50);
[fx,fy]=carsim_tire_force_map(tire.kappa,tire.tanAlpha,tire.fz,model);
tire.fxOffset=tire.fx-fx;
tire.fyOffset=tire.fy-fy;
tire.rollingMoment=tire.my+tire.radius.*tire.fx;
tire.elapsed=0;
end

function [cx,cy]=wheelVelocity(vel,steer,model)
u=vel(1)-model.yWheel*vel(3);
v=vel(2)+model.xWheel*vel(3);
cx=cos(steer).*u+sin(steer).*v;
cy=-sin(steer).*u+cos(steer).*v;
end
