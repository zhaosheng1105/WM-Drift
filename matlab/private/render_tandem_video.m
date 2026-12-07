function outputPath = render_tandem_video(result, outputPath)
% Animate the simulated vehicles and telemetry against a common time cursor.
outDir = fileparts(outputPath);
if strlength(outDir) > 0 && ~isfolder(outDir)
    mkdir(outDir);
end

d = result.samples;
target = result.config.targetGap;
isOrbit = isfield(result, 'scenario') && result.scenario == "orbit";
isVariableOrbit = isOrbit && isfield(result.config, 'leadProfile') && ...
    result.config.leadProfile == "variable";
errorCm = 100 * (d.gap_m - target);
fps = 25;
frameTimes = (0:1/fps:d.time_s(end))';
samples = interp1(d.time_s, 1:height(d), frameTimes, 'nearest');
leadColor = [0.08 0.34 0.65];
chaseColor = [0.80 0.27 0.13];
referenceColor = [0.32 0.39 0.48];
textColor = [0.11 0.17 0.24];
mutedColor = [0.35 0.41 0.48];
wheelColors = [0.12 0.37 0.68; 0.80 0.30 0.13; 0.10 0.55 0.42; 0.52 0.32 0.65];

windowSize = [1440 810];
videoTitle = 'Figure-eight tandem drift';
titleSize = 24;
firstChart = 'Center gap error  (cm)';
distanceName = 'Target';
toleranceCm = 15;
if isOrbit
    windowSize = [1200 675];
    videoTitle = 'Tandem drift around a moving lead';
    firstChart = 'Orbit radius error  (cm)';
    distanceName = 'Target radius';
    toleranceCm = 5;
end
if isVariableOrbit
    videoTitle = 'Tandem orbit  |  Variable-speed lead';
    titleSize = 20;
end
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', ...
    'Position', [24 54 windowSize], 'MenuBar', 'none', 'ToolBar', 'none', ...
    'NumberTitle', 'off', 'Name', 'Tandem drift replay', ...
    'DefaultAxesFontName', 'Arial', 'DefaultAxesFontSize', 11);
closeFigure = onCleanup(@() close(fig)); %#ok<NASGU>
label(fig, [0.045 0.937 0.75 0.05], videoTitle, titleSize, textColor, true);
clockLabel = label(fig, [0.78 0.942 0.178 0.032], '', 16, textColor, true);
clockLabel.HorizontalAlignment = 'right';
leadLabel = label(fig, [0.047 0.884 0.17 0.035], 'LEAD   /   GRIP', 11, leadColor, true);
label(fig, [0.225 0.884 0.19 0.035], 'CHASE   /   DRIFT', 11, chaseColor, true);

closedRoute = [result.route; result.route(1, :)];
mapPositions = {[d.leadX_m, d.leadY_m, d.chaseX_m, d.chaseY_m]};
if isOrbit
    world = axes(fig, 'Position', [0.058 0.575 0.363 0.237]);
    hold(world, 'on');
    plot(world, d.leadX_m, d.leadY_m, ':', ...
        'Color', 0.48 + 0.52 * leadColor, 'LineWidth', 1.3);
    movingCircle = drawRoute(world, nan, nan);
    maps(1) = setupMap(world, leadColor, chaseColor, mutedColor);
    horizontalMargin = target + 0.46;
    xlim(world, [min(d.leadX_m) - horizontalMargin, max(d.leadX_m) + horizontalMargin]);
    verticalMargin = max(target, max(abs(d.chaseY_m))) + 0.30;
    ylim(world, [-verticalMargin verticalMargin]);
    title(world, 'Ground frame', 'Color', textColor);
    xlabel(world, 'Ground x (m)');

    centered = axes(fig, 'Position', [0.075 0.228 0.335 0.264]);
    hold(centered, 'on');
    drawRoute(centered, closedRoute(:, 1), closedRoute(:, 2));
    maps(2) = setupMap(centered, leadColor, chaseColor, mutedColor);
    limit = max(d.gap_m) + 0.34;
    xlim(centered, [-limit limit]);
    ylim(centered, [-limit limit]);
    title(centered, 'Lead-centered frame', 'Color', textColor);
    xlabel(centered, 'Relative x (m)');
    mapPositions{2} = [zeros(height(d), 2), d.relativeX_m, d.relativeY_m];
    orbitLabel = label(fig, [0.318 0.461 0.114 0.035], '', 10, mutedColor, true);
else
    map = axes(fig, 'Position', [0.065 0.235 0.335 0.625]);
    hold(map, 'on');
    drawRoute(map, closedRoute(:, 1), closedRoute(:, 2));
    maps = setupMap(map, leadColor, chaseColor, mutedColor);
    pad = 0.50;
    xlim(map, [min(closedRoute(:, 1)), max(closedRoute(:, 1))] + [-pad pad]);
    ylim(map, [min(closedRoute(:, 2)), max(closedRoute(:, 2))] + [-pad pad]);
    xlabel(map, 'x (m)');
end
label(fig, [0.049 0.136 0.35 0.026], ...
    'Solid arrows: body heading     Dashed: chase velocity', 10, mutedColor, false);
gapLabel = label(fig, [0.047 0.074 0.36 0.05], '', 18, textColor, true);
clearanceLabel = label(fig, [0.049 0.032 0.39 0.032], '', 11, mutedColor, false);

wheelTorque = d{:, {'FL_Nm', 'FR_Nm', 'RL_Nm', 'RR_Nm'}};
values = {errorCm, ...
    [d.leadSpeed_mps d.chaseSpeed_mps d.chaseSpeedTarget_mps], ...
    [d.beta_deg d.betaTarget_deg], ...
    [d.leadYawRate_radps d.chaseYawRate_radps d.chaseYawTarget_radps], ...
    wheelTorque};
panelColors = {chaseColor, [leadColor; chaseColor; referenceColor], ...
    [chaseColor; referenceColor], [leadColor; chaseColor; referenceColor], wheelColors};
styles = {{'-'}, {'-', '-', '--'}, {'-', '--'}, {'-', '-', '--'}, {'-', '-', '-', '-'}};
names = {firstChart, 'Ground speed  (m/s)', ...
    'Chase sideslip  (deg)', 'Yaw rate  (rad/s)', 'Wheel torque command  (N·m)'};
captions = {strings(0), ["Lead" "Chase" "Chase ref."], ...
    ["Actual" "Reference"], ["Lead" "Chase" "Chase ref."], ["FL" "FR" "RL" "RR"]};
limits = {[-10 10] + [min([-toleranceCm; errorCm]), max([toleranceCm; errorCm])], ...
    [min(values{2}(:))-0.11, max(values{2}(:))+0.15], ...
    [-1 1] * (max(abs(values{3}(:))) + 5), ...
    [-1 1] * (max(abs(values{4}(:))) + 0.6), [-1.02 1.02]};
panels = gobjects(5, 1);
curves = cell(5, 1);
cursors = gobjects(5, 1);
currentError = gobjects(1);
for p = 1:5
    panels(p) = axes(fig, 'Position', [0.492 0.808 - 0.171 * (p-1) 0.455 0.117]);
    ax = panels(p);
    hold(ax, 'on');
    if p == 1
        patch(ax, [0 d.time_s(end) d.time_s(end) 0], toleranceCm * [-1 -1 1 1], ...
            [0.92 0.94 0.96], 'EdgeColor', 'none', 'HandleVisibility', 'off');
        yline(ax, 0, ':', 'Color', mutedColor, 'HandleVisibility', 'off');
    end
    curves{p} = gobjects(1, size(values{p}, 2));
    for lineIndex = 1:numel(curves{p})
        curves{p}(lineIndex) = plot(ax, nan, nan, styles{p}{lineIndex}, ...
            'LineWidth', 1.4, 'Color', panelColors{p}(lineIndex, :));
    end
    cursors(p) = xline(ax, 0, '-', 'Color', [0.64 0.70 0.77], ...
        'HandleVisibility', 'off');
    if p == 1
        currentError = plot(ax, nan, nan, 'o', 'MarkerSize', 5, ...
            'MarkerFaceColor', chaseColor, 'MarkerEdgeColor', 'w');
    end
    xlim(ax, [0 d.time_s(end)]);
    ylim(ax, limits{p});
    title(ax, names{p}, 'FontWeight', 'bold', 'Color', textColor, ...
        'FontSize', 12, 'Interpreter', 'none');
    ax.TitleHorizontalAlignment = 'left';
    styleAxes(ax);
    if ~isempty(captions{p})
        key = legend(ax, curves{p}, captions{p}, 'Location', 'northeast', ...
            'Orientation', 'horizontal', 'FontSize', 8, 'Box', 'off', 'AutoUpdate', 'off');
        if isVariableOrbit
            key.Units = 'normalized';
            keyPosition = key.Position;
            plotPosition = ax.Position;
            keyPosition(1:2) = [plotPosition(1) + plotPosition(3) - keyPosition(3), ...
                plotPosition(2) + plotPosition(4) + 0.002];
            key.Position = keyPosition;
        end
    end
    if p < 5
        ax.XTickLabel = [];
    else
        xlabel(ax, 'Simulation time (s)');
    end
end

writer = VideoWriter(outputPath, 'MPEG-4');
writer.FrameRate = fps;
writer.Quality = 94;
open(writer);
closeVideo = onCleanup(@() close(writer));
useGetframe = true;
for frameIndex = 1:numel(samples)
    k = samples(frameIndex);
    t = d.time_s(k);
    trail = d.time_s >= t - 2.2 & d.time_s <= t;
    if isOrbit
        set(movingCircle, 'XData', d.leadX_m(k) + closedRoute(:, 1), ...
            'YData', d.leadY_m(k) + closedRoute(:, 2));
        laps = (d.orbitAngle_rad(k) - d.orbitAngle_rad(1)) / (2*pi);
        orbitLabel.String = sprintf('%.2f laps', laps);
    end
    if isVariableOrbit
        leadLabel.String = sprintf('LEAD   /   %.2f m/s', d.leadSpeed_mps(k));
    end
    for m = 1:numel(maps)
        updateMap(maps(m), mapPositions{m}, trail, k, d, result.config);
    end
    clockLabel.String = sprintf('%05.2f s  /  %.1f s', t, d.time_s(end));
    gapLabel.String = sprintf('%.2f m    (%+.0f cm)', d.gap_m(k), errorCm(k));
    clearanceLabel.String = sprintf('%s %.2f m     |     Body clearance ≥ %.2f m', ...
        distanceName, target, d.clearance_m(k));
    for p = 1:5
        for lineIndex = 1:numel(curves{p})
            set(curves{p}(lineIndex), 'XData', d.time_s(1:k), ...
                'YData', values{p}(1:k, lineIndex));
        end
        cursors(p).Value = t;
    end
    set(currentError, 'XData', t, 'YData', errorCm(k));
    drawnow nocallbacks;
    if frameIndex == 1
        try
            capturedFrame = getframe(fig);
        catch
            useGetframe = false;
        end
    elseif useGetframe
        capturedFrame = getframe(fig);
    end
    if useGetframe
        image = capturedFrame.cdata;
    else
        image = print(fig, '-RGBImage', '-r96');
    end
    writeVideo(writer, image);
end
clear closeVideo;
fprintf('Wrote %s (%d frames at %d fps).\n', outputPath, numel(samples), fps);
end


function route = drawRoute(ax, x, y)
route = plot(ax, x, y, ':', 'Color', [0.61 0.65 0.70], 'LineWidth', 1.8);
end


function map = setupMap(ax, leadColor, chaseColor, mutedColor)
map.leadTrail = plot(ax, nan, nan, '-', 'Color', 0.54 + 0.46 * leadColor, 'LineWidth', 2);
map.chaseTrail = plot(ax, nan, nan, '-', 'Color', 0.54 + 0.46 * chaseColor, 'LineWidth', 2);
map.gapLine = plot(ax, nan, nan, ':', 'Color', mutedColor, 'LineWidth', 1.4);
map.leadBody = patch(ax, nan(4, 1), nan(4, 1), leadColor, ...
    'FaceAlpha', 0.35, 'EdgeColor', leadColor, 'LineWidth', 1.7);
map.chaseBody = patch(ax, nan(4, 1), nan(4, 1), chaseColor, ...
    'FaceAlpha', 0.35, 'EdgeColor', chaseColor, 'LineWidth', 1.7);
map.leadHeading = quiver(ax, nan, nan, nan, nan, 0, 'Color', leadColor, 'LineWidth', 1.8);
map.chaseHeading = quiver(ax, nan, nan, nan, nan, 0, 'Color', chaseColor, 'LineWidth', 1.8);
map.courseArrow = quiver(ax, nan, nan, nan, nan, 0, '--', ...
    'Color', chaseColor, 'LineWidth', 1.35);
daspect(ax, [1 1 1]);
ylabel(ax, 'y (m)');
styleAxes(ax);
end


function updateMap(map, positions, trail, k, samples, config)
set(map.leadTrail, 'XData', positions(trail, 1), 'YData', positions(trail, 2));
set(map.chaseTrail, 'XData', positions(trail, 3), 'YData', positions(trail, 4));
set(map.gapLine, 'XData', positions(k, [1 3]), 'YData', positions(k, [2 4]));
lead = positions(k, 1:2);
chase = positions(k, 3:4);
moveVehicle(map.leadBody, map.leadHeading, lead, samples.leadYaw_rad(k), config);
moveVehicle(map.chaseBody, map.chaseHeading, chase, samples.chaseYaw_rad(k), config);
moveArrow(map.courseArrow, chase, samples.chaseYaw_rad(k) + ...
    deg2rad(samples.beta_deg(k)), 0.48);
end


function handle = label(fig, position, value, size, color, bold)
handle = annotation(fig, 'textbox', position, 'String', value, ...
    'LineStyle', 'none', 'Margin', 0, 'FontName', 'Arial', ...
    'FontSize', size, 'Color', color, 'Interpreter', 'none', ...
    'VerticalAlignment', 'middle');
if bold
    handle.FontWeight = 'bold';
end
end


function styleAxes(ax)
ax.Layer = 'top';
ax.Box = 'off';
ax.TickDir = 'out';
ax.GridColor = [0.69 0.74 0.80];
ax.GridAlpha = 0.35;
grid(ax, 'on');
end


function moveVehicle(body, heading, position, yaw, config)
shape = 0.5 * [config.bodyLength * [1; -1; -1; 1], ...
    config.bodyWidth * [1; 1; -1; -1]];
outline = shape * [cos(yaw), sin(yaw); -sin(yaw), cos(yaw)] + position;
set(body, 'XData', outline(:, 1), 'YData', outline(:, 2));
moveArrow(heading, position, yaw, 0.40);
end


function moveArrow(arrow, position, yaw, length)
set(arrow, 'XData', position(1), 'YData', position(2), ...
    'UData', length * cos(yaw), 'VData', length * sin(yaw));
end
