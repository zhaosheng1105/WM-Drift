function [residual,feasible,station]=chase_tracking_residual(x,guess,leader,ctx)
% Shared dimensionless stage residual. Each column is a predicted state.
s=ctx.options.nativeTire.vehicle.scale;
cfg=ctx.cfg;
r=ctx.route;
index=round(guess/r.step)+(-ceil(.55/r.step):ceil(.55/r.step))';
lookup=mod(index,size(r.points,1))+1;
px=reshape(r.points(lookup(:),1),size(lookup));
py=reshape(r.points(lookup(:),2),size(lookup));
[~,row]=min((px-x(1,:)).^2+(py-x(2,:)).^2,[],1);
selected=sub2ind(size(index),row,1:size(x,2));
anchor=lookup(selected);
point=r.points(anchor,:)'; tangent=r.tangents(anchor,:)';
station=index(selected)*r.step+min(max(sum((x(1:2,:)-point).*tangent,1),-r.step),r.step);
beta=atan2(x(5,:),x(4,:));
course=x(3,:)+beta;
world=hypot(x(4,:),x(5,:)).*[cos(course);sin(course)];
offset=leader.position'-x(1:2,:);
gap=vecnorm(offset,2,1);
closing=sum(offset.*(leader.velocity'-world),1)./max(gap,.01);
track=sum((x(1:2,:)-point).*[-tangent(2,:);tangent(1,:)],1);
half=r.halfLength;
advance=station+cfg.betaSwitchAdvance;
crossing=round(advance/half);
q=min(max((advance-crossing*half)/cfg.switchHalfLength,-1),1);
level=-deg2rad(cfg.betaDegrees)*(1-2*mod(crossing,2));
ref=level.*q.*(15-10*q.^2+3*q.^4)/8;
headingError=course-atan2(tangent(2,:),tangent(1,:));
yawRate=x(6,:)/s.time;
expectedYaw=(reshape(r.curvature(anchor),1,[])-level.*(15/8).*(1-q.^2).^2/cfg.switchHalfLength).*...
    hypot(x(4,:),x(5,:))/s.time;
clearance=zeros(1,size(x,2));
for i=1:size(x,2)
 clearance(i)=tandem_rectangle_clearance(offset(:,i)',leader.yaw,x(3,i),cfg);
end
progress=leader.station-station;
residual=[(gap-cfg.targetGap)*s.length/.75; .65*closing*s.speed/.45;...
    .70*track*s.length/.45; .75*atan2(sin(beta-ref),cos(beta-ref))/deg2rad(6);...
    .55*atan2(sin(headingError),cos(headingError))/.20; .30*(yawRate-expectedYaw)/.22;...
    6*max(0,(cfg.minClearance-clearance)*s.length); 6*max(0,-progress*s.length)];
feasible=clearance>=cfg.minClearance & progress>0 & x(4,:)>.3 & all(isfinite(x),1);
end
