function [x, native] = tandem_plant_start(model, x, command, samples)
native = [];
if isempty(model.plant)
    return;
end
native = zeros(samples, numel(model.plant.exportNames));
[x, native(1, :)] = model.plant.start(x, command);
end
