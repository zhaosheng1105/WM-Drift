function [quiet,direction]=chase_screen_reference(state,packet,now,ctx)
% Skip quiet corrections or shortlist one direction using radial kinematics.
% Every remaining candidate still uses the complete PID/allocator rollout.
leader=chase_forecast_leader(packet,now,0,ctx);
x=state.x;
scale=ctx.options.nativeTire.vehicle.scale;
course=x(3)+atan2(x(5),x(4));
heading=[cos(course),sin(course)];
offset=leader.position-x(1:2)';
gap=norm(offset);
unit=offset/max(gap,.01);
radial=dot(unit,leader.velocity-hypot(x(4),x(5))*heading)*scale.speed;
error=(gap-ctx.cfg.targetGap)*scale.length;
clearance=tandem_rectangle_clearance(offset,leader.yaw,x(3),ctx.cfg)*scale.length;
margin=clearance-ctx.cfg.minClearance*scale.length;
quiet=leader.valid && margin>1 && abs(error)<.14 && abs(radial)<.21;
direction=0;
alignment=dot(unit,heading);
anticipation=error+.20*radial;
if margin>1 && abs(alignment)>.55 && abs(anticipation)>.18
    direction=sign(alignment*anticipation);
end
end
