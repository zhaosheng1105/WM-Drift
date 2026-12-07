function [separation, overlap] = tandem_rectangle_clearance(offset, yawLead, yawChase, cfg)
% SAT overlap test. A positive value bounds the true clearance from below.
heading = [cos([yawLead; yawChase]), sin([yawLead; yawChase])];
left = [-heading(:, 2), heading(:, 1)];
axes = [heading; left];
extent = 0.5 * (cfg.bodyLength * sum(abs(axes * heading'), 2) + ...
    cfg.bodyWidth * sum(abs(axes * left'), 2));
separation = max(abs(axes * offset') - extent);
overlap = separation <= 0;
end
