function results = simulate_fan_p(options)
%SIMULATE_FAN_P Compare sampled P controllers with a thermal black-box model.
% Example: simulate_fan_p(TargetC=32, Kp=[2 4 8], InitialC=41.8)
% Duty and gains use percentage points (25 means 7.5 s on in a 30 s window).
%
% The December 1 25% trial measured 32.1274 C after starting at 41.1513 C.
% A single exponential fitted to its 16 window means gives tau = 82.90 s.
% The 0.36 C/point nominal gain is the broad 0% to 25% secant; local gain
% near the target is uncertain, so also simulate 0.18 and 0.54 C/point.
% This averaged model does not predict within-window temperature ripple.
arguments
    options.TargetC (1,1) double {mustBeFinite} = 32
    options.Kp (1,:) double {mustBeFinite,mustBeNonnegative,mustBeNonempty} = [2 4 8]
    options.InitialC (1,1) double {mustBeFinite} = 41.8
    options.FanOffC (1,1) double {mustBeFinite,mustBeGreaterThanOrEqual(options.FanOffC,32.1274)} = 41.8
    options.WindowS (1,1) double {mustBeFinite,mustBePositive} = 30
    options.DurationS (1,1) double {mustBeFinite,mustBePositive} = 720
    options.TauS (1,1) double {mustBeFinite,mustBePositive} = 82.90
    options.PlantGain (1,:) double {mustBeFinite,mustBePositive,mustBeNonempty} = [0.18 0.36 0.54]
    options.DrawPlots (1,1) logical = true
end

bias = 25;
nominalC = 32.1274;
fullFanC = 27.13;
fanOffC = options.FanOffC;
n = floor(options.DurationS / options.WindowS);
assert(n >= 4, "Enter a duration of at least four windows.");
edges = (0:n) * options.WindowS;
a = exp(-options.WindowS / options.TauS);
averageFactor = -expm1(-options.WindowS / options.TauS) * options.TauS / options.WindowS;
tail = max(1, n - max(1, floor(180 / options.WindowS)) + 1):n;
colors = lines(numel(options.Kp));
trial = 0;
rows = NaN(numel(options.PlantGain) * numel(options.Kp), 7);

if options.DrawPlots
    figure('Name', 'Fan P control', 'Position', [100 100 1000 730]);
    layout = tiledlayout(numel(options.PlantGain), 2, 'TileSpacing', 'compact');
    title(layout, sprintf('P control at %.1f °C with %.0f%% bias', options.TargetC, bias));
end

for gain = options.PlantGain
    if options.DrawPlots
        temperatureAxes = nexttile(layout);
        dutyAxes = nexttile(layout);
        hold(temperatureAxes, 'on');
        hold(dutyAxes, 'on');
    end
    for k = 1:numel(options.Kp)
        kp = options.Kp(k);
        temperature = options.InitialC;
        inputMean = temperature;
        duty = zeros(1,n);
        windowMean = zeros(1,n);
        for w = 1:n
            duty(w) = min(100, max(0, bias + kp * (inputMean - options.TargetC)));
            equilibriumC = min(fanOffC, max(fullFanC, nominalC - gain * (duty(w) - bias)));
            windowMean(w) = equilibriumC + averageFactor * (temperature - equilibriumC);
            temperature = equilibriumC + a * (temperature - equilibriumC);
            inputMean = windowMean(w);
        end

        inBand = abs(windowMean - options.TargetC) <= 0.5;
        lastOut = find(~inBand, 1, 'last');
        if isempty(lastOut)
            lastOut = 0;
        end
        settlingS = NaN;
        if n - lastOut >= 4
            settlingS = edges(lastOut + 1);
        end
        trial = trial + 1;
        rows(trial,:) = [gain, kp, settlingS, mean(windowMean(tail)) - options.TargetC, ...
                         max(0, options.TargetC - min(windowMean)), duty(1), mean(duty(tail))];

        if options.DrawPlots
            label = sprintf('Kp = %g', kp);
            plot(temperatureAxes, edges(2:end), windowMean, 'o-', 'Color', colors(k,:), ...
                 'DisplayName', label, 'MarkerSize', 3);
            stairs(dutyAxes, edges, [duty, duty(end)], 'Color', colors(k,:), 'LineWidth', 1.3);
        end
    end
    if options.DrawPlots
        yline(temperatureAxes, options.TargetC, '--', 'Color', [0.55 0.55 0.55], ...
              'HandleVisibility', 'off');
        title(temperatureAxes, sprintf('Plant gain %.2f °C per duty point', gain));
        title(dutyAxes, 'Fan command');
        xlabel(temperatureAxes, 'Time since start (s)');
        ylabel(temperatureAxes, 'Window mean (°C)');
        xlabel(dutyAxes, 'Time since start (s)');
        ylabel(dutyAxes, 'Duty (%)');
        xlim(temperatureAxes, [0 edges(end)]);
        xlim(dutyAxes, [0 edges(end)]);
        ylim(dutyAxes, [0 100]);
        grid(temperatureAxes, 'on');
        grid(dutyAxes, 'on');
        legend(temperatureAxes, 'Location', 'northeast');
    end
end

results = array2table(rows, 'VariableNames', ...
    {'PlantGainCPerPoint','Kp','SettlingS','FinalMeanErrorC','ColdOvershootC', ...
     'FirstDutyPct','FinalMeanDutyPct'});
end
