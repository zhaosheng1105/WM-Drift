function [command, actual] = tandem_plant_command(model, request, command, actual, pid, p, x)
if isempty(model.plant) || model.plant.externalMotor
    [command, actual] = model.actuators(request, command, actual, pid, p, x);
else
    command = model.command(request, command, pid, p, x);
end
end
