function leader=chase_forecast_leader(packet,now,h,ctx)
% Causal bounded-acceleration prediction in unwrapped map progress.
eta=max(0,now-packet.sample_time_s)+h;
acc=0; source="missing_acceleration_CV";
if isfield(packet,'acceleration') && isfinite(packet.acceleration)
 acc=min(max(packet.acceleration,-ctx.options.accelerationBound),ctx.options.accelerationBound);
 source=packet.acceleration_source;
end
speed=max(0,packet.speed+acc*eta);
if acc<0, movingTime=min(eta,packet.speed/max(-acc,eps));else,movingTime=eta;end
station=packet.station+packet.speed*movingTime+.5*acc*movingTime^2;
r=ctx.route; sample=mod(station,r.length)/r.step; lower=floor(sample);f=sample-lower;
i=mod(lower,size(r.points,1))+1;j=mod(lower+1,size(r.points,1))+1;
position=(1-f)*r.points(i,:)+f*r.points(j,:);
tangent=(1-f)*r.tangents(i,:)+f*r.tangents(j,:);
curvature=(1-f)*r.curvature(i)+f*r.curvature(j);
% At zero age preserve the received ground truth exactly (B0 regression).
if eta==0
 position=packet.position;speed=packet.speed;
 tangent=packet.velocity/max(speed,eps);
 if isfield(packet,'acceleration') && isfinite(packet.acceleration),acc=packet.acceleration;end
end
leader=struct('time',now+h,'position',position,'tangent',tangent,'velocity',speed*tangent,...
 'curvature',curvature,'speed',speed,'acceleration',acc,'yaw',atan2(tangent(2),tangent(1)),...
 'station',station,'branch',floor(station/r.halfLength),'valid',all(isfinite([position,speed,station])),...
 'age',now-packet.sample_time_s,'acceleration_source',source);
end
