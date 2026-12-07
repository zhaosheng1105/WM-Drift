function [speed, acceleration] = leader_dwell_speed(t, cfg)
% Two constant-speed plateaus of equal duration, with smooth speed transitions.
period = 2*(cfg.dwell + cfg.ramp);
phase = mod(t, period);
speed = cfg.low;
acceleration = 0;
if phase < cfg.dwell
    return
end
if phase < cfg.dwell + cfg.ramp
    [speed, acceleration] = transition((phase - cfg.dwell)/cfg.ramp, cfg.low, cfg.high, cfg.ramp);
elseif phase < 2*cfg.dwell + cfg.ramp
    speed = cfg.high;
else
    [speed, acceleration] = transition((phase - 2*cfg.dwell - cfg.ramp)/cfg.ramp, cfg.high, cfg.low, cfg.ramp);
end
end

function [speed, acceleration] = transition(u, startSpeed, endSpeed, duration)
delta = endSpeed - startSpeed;
speed = startSpeed + delta*u^3*(10-15*u+6*u^2);
acceleration = delta*30*u^2*(1-u)^2/duration;
end
