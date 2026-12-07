function [packet,sequence,info]=chase_receive_packet(packet,sequence,incoming,now)
% Packet-atomic reception: never combine current position with old speed.
info=struct('accepted',false,'rejected',false,'missing',isempty(incoming));
if isempty(incoming),return;end
required={'seq','sample_time_s','receive_time_s','frame_id','position','velocity','yaw','station','speed'};
valid=all(isfield(incoming,required));
if valid
 valid=incoming.seq>sequence && incoming.sample_time_s<=now+1e-12 && ...
 incoming.receive_time_s<=now+1e-12 && incoming.frame_id=="world_CG" && ...
 all(isfinite([incoming.position,incoming.velocity,incoming.yaw,incoming.station,incoming.speed]));
 if ~isempty(packet),valid=valid && incoming.sample_time_s>=packet.sample_time_s;end
end
if valid,packet=incoming;sequence=incoming.seq;info.accepted=true;
else,info.rejected=true;end
end
