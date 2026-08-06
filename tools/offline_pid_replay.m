%% Offline replay of the currently compiled STM32 PI controller.
% Uses only recorded SD-card data.  It never connects to hardware or sends
% commands.  The feedback trajectory is replayed, so this is a controller
% output comparison, not a prediction of a changed closed-loop mechanism.

clear; clc;

%% 1. Source data and current firmware constants
dataFile = 'C:\Users\15851\Documents\MATLAB\process date\20260806C-2.xlsx';
outputFile = fullfile(fileparts(fileparts(mfilename('fullpath'))), ...
    'Output', '20260806C-2_pid_offline_comparison.png');

Ts = 0.02;                 % TIM6 / PID period, seconds
Kp = 1.0; Ki = 4.0; Pt = 5.0;
targetLimitN = 12.0;       % CONTROL_TARGET_LIMIT_N
tensionTripN = 13.0;      % CONTROL_TENSION_TRIP_N
outputLimit = 300.0;      % CONTROL_OUTPUT_LIMIT
outputStep = 10.0;        % CONTROL_OUTPUT_STEP per 20 ms
diagnosticOutputLimit = 200.0;
% The diagnostic limit is for an offline mathematical trace only.  It is not
% a firmware setting and this branch must never be copied to a control path.

if ~isfile(dataFile)
    error('Data file not found: %s', dataFile);
end

%% 2. Read the headerless SD log
% Columns: time_ms, target_N, filtered_actual_N, logged_output,
%          error, integral_term, PI_term, D_term.
raw = readmatrix(dataFile);
raw = raw(all(isfinite(raw(:, 1:4)), 2), :);
if size(raw, 2) < 8
    error('Expected at least 8 columns in the SD log.');
end

timeMs = raw(:, 1);
targetLog = raw(:, 2);
actualLog = raw(:, 3);
loggedOutput = raw(:, 4);
loggedIntegralTerm = raw(:, 6);

%% 3. Replay each continuous recording separately
% The SD recording timestamp rolls over near the end of this file.  A new
% segment represents a restarted log/controller state, so it is reinitialised.
segmentStart = [1; find(diff(timeMs) < 0) + 1];
segmentEnd = [segmentStart(2:end) - 1; numel(timeMs)];

timePlot = [];
targetPlot = [];
actualPlot = [];
outputPlot = [];
diagnosticOutputPlot = [];
faultPlot = [];
loggedOutputPlot = [];
plotOffset = 0;

for segmentIndex = 1:numel(segmentStart)
    idx = segmentStart(segmentIndex):segmentEnd(segmentIndex);
    localTime = (timeMs(idx) - timeMs(idx(1))) / 1000.0;
    controlTime = (0:Ts:localTime(end))';

    % Targets are held until the next SD sample.  Actual force is linearly
    % interpolated; it has already passed the firmware's sensor filter in log.
    target = interp1(localTime, targetLog(idx), controlTime, 'previous', 'extrap');
    actual = interp1(localTime, actualLog(idx), controlTime, 'linear', 'extrap');

    output = zeros(size(controlTime));
    diagnosticOutput = zeros(size(controlTime));
    fault = false(size(controlTime));

    % The file begins while the old test is already running, so initialise
    % from the logged controller state instead of inventing unavailable history.
    integralState = loggedIntegralTerm(idx(1)) / Ki;
    previousOutput = loggedOutput(idx(1));
    previousPi = raw(idx(1), 7);
    faultLatched = false;

    diagnosticIntegralState = loggedIntegralTerm(idx(1)) / Ki;
    diagnosticPreviousOutput = loggedOutput(idx(1));
    diagnosticPreviousPi = raw(idx(1), 7);

    for k = 1:numel(controlTime)
        reference = target(k);
        feedback = actual(k);

        % OFFLINE DIAGNOSTIC ONLY: this mathematical trace intentionally does
        % not apply the firmware target/fault latch, but retains PI arithmetic,
        % non-negative output, 10-unit rate limiting, and a 200-unit cap.
        % It is solely for comparing historical 15/20 N data; it is not a
        % permitted command and is never made available to firmware.
        if reference <= 0
            diagnosticOutput(k) = 0;
            diagnosticIntegralState = 0;
            diagnosticPreviousOutput = 0;
            diagnosticPreviousPi = 0;
        else
            diagnosticErrorN = min(max(reference - feedback, -20), 50);
            diagnosticFeedbackLimit = max(10 * reference, 30);
            diagnosticAllowIntegral = ~((diagnosticPreviousPi >= diagnosticFeedbackLimit && diagnosticErrorN > 0) || ...
                (diagnosticPreviousPi <= -diagnosticFeedbackLimit && diagnosticErrorN < 0));
            if diagnosticAllowIntegral
                diagnosticIntegralState = diagnosticIntegralState + Ts * diagnosticErrorN;
            end
            diagnosticIntegralState = min(max(diagnosticIntegralState, -10 * reference), 10 * reference);
            diagnosticPTerm = min(max(Kp * diagnosticErrorN, -5 * reference), 5 * reference);
            diagnosticITerm = min(max(Ki * diagnosticIntegralState, -30 * reference), 30 * reference);
            diagnosticPiTerm = min(max(diagnosticPTerm + diagnosticITerm, -diagnosticFeedbackLimit), diagnosticFeedbackLimit);
            diagnosticPreviousPi = diagnosticPiTerm;
            diagnosticRawCommand = min(max(Pt * reference + diagnosticPiTerm, 0), 30 * reference);
            diagnosticRawCommand = min(max(diagnosticRawCommand, 0), diagnosticOutputLimit);
            diagnosticOutput(k) = min(max(diagnosticRawCommand, diagnosticPreviousOutput - outputStep), ...
                diagnosticPreviousOutput + outputStep);
            diagnosticPreviousOutput = diagnosticOutput(k);
        end

        % Firmware-faithful protection path.  A violation latches STOP and
        % forces output to zero immediately; the latch persists in the segment.
        if (reference < 0) || (reference > targetLimitN) || (feedback >= tensionTripN)
            faultLatched = true;
        end

        if faultLatched
            output(k) = 0;
            fault(k) = true;
            integralState = 0;
            previousOutput = 0;
            previousPi = 0;
            continue;
        end

        if reference <= 0
            errorN = 0;
            integralState = 0;
        else
            errorN = min(max(reference - feedback, -20), 50);
        end

        feedbackLimit = max(10 * reference, 30);
        allowIntegral = ~((previousPi >= feedbackLimit && errorN > 0) || ...
                          (previousPi <= -feedbackLimit && errorN < 0));
        if reference > 0 && allowIntegral
            integralState = integralState + Ts * errorN;
        end
        integralState = min(max(integralState, -10 * reference), 10 * reference);

        pTerm = min(max(Kp * errorN, -5 * reference), 5 * reference);
        iTerm = min(max(Ki * integralState, -30 * reference), 30 * reference);
        piTerm = min(max(pTerm + iTerm, -feedbackLimit), feedbackLimit);
        previousPi = piTerm;
        rawCommand = min(max(Pt * reference + piTerm, 0), 30 * reference);
        rawCommand = min(max(rawCommand, 0), outputLimit);

        output(k) = min(max(rawCommand, previousOutput - outputStep), ...
                        previousOutput + outputStep);
        previousOutput = output(k);
    end

    timePlot = [timePlot; plotOffset + controlTime]; %#ok<AGROW>
    targetPlot = [targetPlot; target]; %#ok<AGROW>
    actualPlot = [actualPlot; actual]; %#ok<AGROW>
    outputPlot = [outputPlot; output]; %#ok<AGROW>
    diagnosticOutputPlot = [diagnosticOutputPlot; diagnosticOutput]; %#ok<AGROW>
    faultPlot = [faultPlot; fault]; %#ok<AGROW>
    loggedOutputPlot = [loggedOutputPlot; ...
        interp1(localTime, loggedOutput(idx), controlTime, 'previous', 'extrap')]; %#ok<AGROW>
    plotOffset = timePlot(end) + Ts;
end

%% 4. Report replay agreement before the first active safety trip
valid = ~faultPlot;
if any(valid)
    mae = mean(abs(outputPlot(valid) - loggedOutputPlot(valid)));
    fprintf('Valid-envelope replay MAE: %.2f output units\n', mae);
else
    fprintf('No samples remained inside the active firmware envelope.\n');
end
firstFault = find(faultPlot, 1, 'first');
if ~isempty(firstFault)
    fprintf('First firmware-faithful fault at %.2f s (target %.2f N, actual %.2f N).\n', ...
        timePlot(firstFault), targetPlot(firstFault), actualPlot(firstFault));
end
fprintf('Offline diagnostic maximum (200-unit cap): %.2f output units.\n', max(diagnosticOutputPlot));

%% 5. Plot target/actual force and output replay
figure('Position', [100, 100, 1150, 760], 'Color', 'w');

subplot(2, 1, 1); hold on;
hActual = plot(timePlot, actualPlot, 'b-', 'LineWidth', 1.3, 'DisplayName', 'Recorded actual force');
hTarget = plot(timePlot, targetPlot, 'r--', 'LineWidth', 1.3, 'DisplayName', 'Recorded target force');
hTargetLimit = yline(targetLimitN, 'k:', 'LineWidth', 1.0, 'DisplayName', '12 N active target limit');
hTensionTrip = yline(tensionTripN, 'm:', 'LineWidth', 1.0, 'DisplayName', '13 N raw-force trip');
title('SD-recorded force trajectory');
xlabel('Continuous recording time (s)'); ylabel('Force (N)');
legend([hActual hTarget hTargetLimit hTensionTrip], 'Location', 'best'); grid on; grid minor; hold off;

subplot(2, 1, 2); hold on;
hLoggedOutput = plot(timePlot, loggedOutputPlot, 'Color', [0.55 0.55 0.55], ...
    'LineWidth', 1.0, 'DisplayName', 'Recorded legacy output');
hReplay = plot(timePlot, outputPlot, 'g-', 'LineWidth', 1.5, ...
    'DisplayName', 'Current firmware-faithful replay');
hDiagnostic = plot(timePlot, diagnosticOutputPlot, '-', 'Color', [0.93 0.49 0.19], ...
    'LineWidth', 1.3, 'DisplayName', 'Offline diagnostic PI only (200 cap; non-deployable)');
if any(faultPlot)
    area(timePlot, outputLimit * double(faultPlot), 'FaceColor', [1 0.85 0.85], ...
        'FaceAlpha', 0.35, 'EdgeColor', 'none', 'HandleVisibility', 'off');
hFault = plot(timePlot(find(faultPlot, 1, 'first')), 0, 'rx', 'MarkerSize', 9, ...
        'LineWidth', 1.5, 'DisplayName', 'Latched safety STOP');
else
    hFault = gobjects(0);
end
hOutputLimit = yline(outputLimit, 'k:', 'LineWidth', 1.0, 'DisplayName', '300 output cap');
hDiagnosticLimit = yline(diagnosticOutputLimit, '--', 'Color', [0.93 0.49 0.19], ...
    'LineWidth', 1.0, 'DisplayName', 'Diagnostic 200 cap');
title('Offline PI comparison (historical feedback; no hardware command)');
xlabel('Continuous recording time (s)'); ylabel('CAN torque command units');
ylim([-10, outputLimit + 20]);
legend([hLoggedOutput hReplay hDiagnostic hFault hOutputLimit hDiagnosticLimit], ...
    'Location', 'best'); grid on; grid minor; hold off;

exportgraphics(gcf, outputFile, 'Resolution', 300);
fprintf('Saved figure: %s\n', outputFile);
