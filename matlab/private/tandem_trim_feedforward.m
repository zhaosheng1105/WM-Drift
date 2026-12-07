function [trim, status] = tandem_trim_feedforward(model, x, targetRate, previous, scheduled, ...
        tireTorque, options)
if nargout > 1
    timer = tic;
end
[trim, ~, ~, exitFlag] = lsqnonlin(@(torque) residual(model, x, torque, targetRate, previous, scheduled), ...
    min(max(previous, -tireTorque), tireTorque), -tireTorque, tireTorque, options);
if nargout > 1
    status = [exitFlag, toc(timer)];
end
end


function error = residual(model, x, torque, targetRate, previous, scheduled)
dx = model.bodyDerivative(x, torque);
error = [[0.90; 1.0; 0.38] .* (dx(4:6) - targetRate); ...
    1.3 * (torque - previous); 0.7 * (torque - scheduled)];
end
