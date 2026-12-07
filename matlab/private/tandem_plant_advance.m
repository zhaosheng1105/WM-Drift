function [x, observed] = tandem_plant_advance(model, x, command, actual, dt)
if isempty(model.plant)
    x = model.integrate(x, actual, dt);
    observed = [];
    return;
end
if model.plant.externalMotor
    command = actual;
end
[x, observed] = model.plant.advance(command);
end
