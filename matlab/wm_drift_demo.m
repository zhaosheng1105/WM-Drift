function [samples, metrics] = wm_drift_demo(outputDir, duration_s)
%WM_DRIFT_DEMO Run WM-PRTA figure-eight leader following in MATLAB.
%   [SAMPLES, METRICS] = WM_DRIFT_DEMO() saves SI-unit data and a plot.
%   Pass an output folder and a duration in seconds to customize the run.
arguments
    outputDir (1,1) string = fullfile(pwd, 'results', 'figure-eight')
    duration_s (1,1) double {mustBeFinite, mustBePositive} = 87.2025
end

root = fileparts(mfilename('fullpath'));
fit = load(fullfile(root, 'models', 'figure_eight.mat'), 'wm', 'policy', 'tire');
vehicle = bclass_vehicle_profile(0.32);
vehicle.motorCurve = vehicle.motorCurve .* [1.55, 2.45];
vehicle.commandSlew_Nmps = vehicle.commandSlew_Nmps * 2.45;
vehicle.motorSlew_Nmps = vehicle.motorSlew_Nmps * 2.45;
s = vehicle.scale;
fit.tire.vehicle = vehicle;

phase3 = struct('wm', fit.wm, 'policy', fit.policy);
phase2 = struct('engine', true, 'method', "P_next", 'shadowEvery', 0, ...
    'torqueScale', s.torque, 'physicalTimeScale', s.time, 'awGain', 0.005, ...
    'nativeTire', fit.tire, 'phase3', phase3);
config = struct('saveResults', false, 'profile', "variable", ...
    'duration', duration_s / s.time, 'targetGap', 1.65, 'radius', 1.70, ...
    'bodyLength', vehicle.bodyLength_m / s.length, ...
    'bodyWidth', vehicle.bodyWidth_m / s.length, 'startStation', 2.60, ...
    'leadMu', vehicle.roadMu, 'leadMeanSpeed', 5.25 / s.speed, ...
    'leadVariation', 0, 'crossoverSpeedDrop', 0, ...
    'minSpeed', 3.5 / s.speed, 'maxSpeed', 7.0 / s.speed, ...
    'cornerSmoothing', 0.62, 'switchHalfLength', 3.8, ...
    'betaDegrees', 24, 'betaYawGain', 2.5, 'betaSwitchAdvance', 0.22, ...
    'gapGain', 0.88, 'stationGain', 0.25, 'closingGain', 0.58, ...
    'headingGain', 1.8, 'crossTrackGain', 2.6, 'actualBetaWeight', 1, ...
    'speedFeedforwardGain', 2.4, 'yawResponseGain', 6, 'dynamicTrim', false, ...
    'chaseLateralBudget_mps2', 0.992 * vehicle.roadMu * 9.81, ...
    'chasePreview_s', 0.20, 'brakingDecel', 0.16 * 9.81, ...
    'devWrench', 15, 'phase2', phase2);

run = simulate_figure8_drift("chase", config, vehicle);
samples = run.samples;
units = string(samples.Properties.VariableNames);
conversions = {endsWith(units, '_s'), s.time; endsWith(units, '_m'), s.length; ...
    endsWith(units, '_mps'), s.speed; endsWith(units, '_mps2'), s.speed/s.time; ...
    endsWith(units, '_radps'), 1/s.time; endsWith(units, '_Nm'), s.torque};
for i = 1:size(conversions, 1)
    columns = conversions{i, 1};
    samples{:, columns} = samples{:, columns} * conversions{i, 2};
end
samples.gapError_m = samples.gap_m - config.targetGap * s.length;
metrics = table(samples.time_s(end), run.metrics.chaseFigureEights, ...
    rms(samples.gapError_m), rms(samples.crossTrack_m), min(samples.clearance_m), ...
    run.metrics.holdDrifting_pct, 'VariableNames', {'duration_s', 'figureEights', ...
    'spacingRMSE_m', 'crossTrackRMSE_m', 'minClearance_m', 'driftingInHold_pct'});
assert(all(isfinite(samples{:, vartype('numeric')}), 'all'), 'Simulation returned nonfinite samples.');

if ~isfolder(outputDir)
    mkdir(outputDir);
end
writetable(samples, fullfile(outputDir, 'samples.csv'));
writetable(metrics, fullfile(outputDir, 'metrics.csv'));
save(fullfile(outputDir, 'figure_eight.mat'), 'samples', 'metrics');
savePlot(samples, outputDir);
disp(metrics);
end


function savePlot(samples, outputDir)
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100 100 1040 460]);
cleanup = onCleanup(@() close(fig)); %#ok<NASGU>
layout = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(layout, 1, [2 1]);
plot(ax, samples.leadX_m, samples.leadY_m, '--', 'Color', [0.85 0.33 0.10]);
hold(ax, 'on');
plot(ax, samples.chaseX_m, samples.chaseY_m, 'Color', [0 0.45 0.74]);
axis(ax, 'equal'); grid(ax, 'on');
xlabel(ax, 'World x (m)'); ylabel(ax, 'World y (m)');
legend(ax, 'Leader', 'Chase vehicle', 'Location', 'best');

ax = nexttile(layout, 2);
plot(ax, samples.time_s, samples.gapError_m); grid(ax, 'on');
ylabel(ax, 'Spacing error (m)');
ax = nexttile(layout, 4);
plot(ax, samples.time_s, [samples.beta_deg, samples.betaTarget_deg]); grid(ax, 'on');
xlabel(ax, 'Time (s)'); ylabel(ax, 'Sideslip (deg)');
legend(ax, 'Chase vehicle', 'Reference', 'Location', 'best');
exportgraphics(fig, fullfile(outputDir, 'figure-eight.png'), 'Resolution', 150);
end
