function live_tlm_monitor(portName, durationSeconds)
%LIVE_TLM_MONITOR Read-only live monitor for STM32 USART2 TLM packets.
%
%   live_tlm_monitor("COM7")
%   live_tlm_monitor("COM7", 120)
%
% The monitor never calls writeline/write and is intended for the existing
% 115200-8-N-1 TLM stream only.  It writes a CSV session and a PNG snapshot
% under Output.  Close the figure or press Ctrl+C to stop it.

    if nargin < 1 || strlength(string(portName)) == 0
        portName = "COM7";
    end
    if nargin < 2 || isempty(durationSeconds)
        durationSeconds = inf;
    end
    validateattributes(durationSeconds, {'numeric'}, {'scalar', 'positive'});

    baudRate = 115200;
    rollingWindowSeconds = 60;
    staleGapSeconds = 0.35;
    projectRoot = fileparts(fileparts(mfilename('fullpath')));
    outputDir = fullfile(projectRoot, 'Output');
    if ~isfolder(outputDir)
        mkdir(outputDir);
    end

    % A second monitor would compete for COM7 and silently leave an empty
    % capture file behind.  Keep ownership local to this read-only tool.
    lockDir = fullfile(outputDir, ['live_tlm_' char(portName) '.lock']);
    acquireMonitorLock(lockDir, portName);
    lockCleanup = onCleanup(@() releaseMonitorLock(lockDir)); %#ok<NASGU>

    sessionStamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    csvPath = fullfile(outputDir, ['live_tlm_' sessionStamp '.csv']);
    pngPath = fullfile(outputDir, ['live_tlm_' sessionStamp '.png']);
    csvFile = fopen(csvPath, 'w');
    if csvFile < 0
        error('Cannot create capture file: %s', csvPath);
    end
    fprintf(csvFile, ['host_time_iso,host_elapsed_s,device_time_ms,mode,target_n,actual_n,' ...
        'raw_pull_n,adc_raw,output,error,integral,pi_feedback,fault,event\n']);
    % MATLAB does not expose fflush for file identifiers.  Reopen in append
    % mode so the header is committed before serial-port initialization.
    fclose(csvFile);
    csvFile = fopen(csvPath, 'a');
    if csvFile < 0
        error('Cannot reopen capture file: %s', csvPath);
    end
    csvCleanup = onCleanup(@() closeCsvFile(csvFile)); %#ok<NASGU>

    serialHandle = [];
    try
        serialHandle = serialport(string(portName), baudRate, 'Timeout', 0.05);
        configureTerminator(serialHandle, "LF");
        flush(serialHandle);
    catch startupError
        writeStartupError(outputDir, sessionStamp, portName, startupError);
        rethrow(startupError);
    end
    serialCleanup = onCleanup(@() closeSerialPort(serialHandle)); %#ok<NASGU>

    [figureHandle, axesForce, axesControl, axesAdc, statusLabel] = createMonitorFigure(portName);
    startTime = tic;
    lastSampleAt = -inf;
    lastDeviceTimeMs = NaN;
    previousFault = false;
    invalidLines = 0;
    resetCount = 0;
    gapCount = 0;
    faultCount = 0;

    elapsed = zeros(0, 1);
    target = zeros(0, 1);
    actual = zeros(0, 1);
    rawPull = zeros(0, 1);
    output = zeros(0, 1);
    errorValue = zeros(0, 1);
    adcRaw = zeros(0, 1);

    forceTargetLine = plot(axesForce, NaN, NaN, 'r--', 'LineWidth', 1.4, ...
        'DisplayName', 'Target (N)');
    hold(axesForce, 'on');
    forceActualLine = plot(axesForce, NaN, NaN, 'b-', 'LineWidth', 1.5, ...
        'DisplayName', 'Filtered actual (N)');
    hold(axesForce, 'off');
    yline(axesForce, 25, 'k:', 'Target admission limit', 'HandleVisibility', 'off');
    ylim(axesForce, [-2, 26]);
    legend(axesForce, 'Location', 'northwest');

    yyaxis(axesControl, 'left');
    outputLine = plot(axesControl, NaN, NaN, 'Color', [0.10 0.60 0.20], ...
        'LineWidth', 1.4, 'DisplayName', 'Motor output');
    ylim(axesControl, [0, 310]);
    ylabel(axesControl, 'Output');
    yline(axesControl, 300, 'k:', '300 cap', 'HandleVisibility', 'off');
    yyaxis(axesControl, 'right');
    errorLine = plot(axesControl, NaN, NaN, 'Color', [0.55 0.15 0.70], ...
        'LineWidth', 1.2, 'DisplayName', 'Error (N)');
    ylabel(axesControl, 'Error (N)');
    legend(axesControl, 'Location', 'northwest');

    adcLine = plot(axesAdc, NaN, NaN, 'Color', [0.25 0.25 0.25], ...
        'LineWidth', 1.1, 'DisplayName', 'Raw ADC');
    hold(axesAdc, 'on');
    yline(axesAdc, 20058, 'r--', '100 N raw trip threshold', 'DisplayName', 'Trip threshold');
    hold(axesAdc, 'off');
    ylim(axesAdc, [0, 65535]);
    legend(axesAdc, 'Location', 'northwest');

    fprintf('Read-only monitor started on %s at %d baud.\n', portName, baudRate);
    fprintf('CSV: %s\n', csvPath);

    while isgraphics(figureHandle) && toc(startTime) < durationSeconds
        receivedPacket = false;
        while serialHandle.NumBytesAvailable > 0
            try
                line = strtrim(readline(serialHandle));
            catch
                break;
            end

            [sample, valid] = parseTlmPacket(line);
            if ~valid
                invalidLines = invalidLines + 1;
                continue;
            end
            receivedPacket = true;
            nowSeconds = toc(startTime);
            eventName = "";

            if ~isnan(lastDeviceTimeMs) && sample.deviceTimeMs < lastDeviceTimeMs
                resetCount = resetCount + 1;
                eventName = "DEVICE_RESET";
                xline(axesForce, nowSeconds, 'Color', [0.20 0.20 0.20], ...
                    'LineStyle', ':', 'HandleVisibility', 'off');
            end
            if isfinite(lastSampleAt) && (nowSeconds - lastSampleAt) > staleGapSeconds
                gapCount = gapCount + 1;
                eventName = appendEvent(eventName, "TLM_GAP");
                xline(axesForce, nowSeconds, 'Color', [0.95 0.60 0.10], ...
                    'LineStyle', ':', 'HandleVisibility', 'off');
            end
            if sample.fault && ~previousFault
                faultCount = faultCount + 1;
                eventName = appendEvent(eventName, "FAULT_LATCHED");
                markFault(axesForce, axesControl, axesAdc, nowSeconds);
                exportgraphics(figureHandle, pngPath, 'Resolution', 200);
            end

            elapsed(end + 1, 1) = nowSeconds; %#ok<AGROW>
            target(end + 1, 1) = sample.targetN; %#ok<AGROW>
            actual(end + 1, 1) = sample.actualN; %#ok<AGROW>
            rawPull(end + 1, 1) = sample.rawPullN; %#ok<AGROW>
            output(end + 1, 1) = sample.output; %#ok<AGROW>
            errorValue(end + 1, 1) = sample.errorN; %#ok<AGROW>
            adcRaw(end + 1, 1) = sample.adcRaw; %#ok<AGROW>

            keep = elapsed >= (nowSeconds - rollingWindowSeconds);
            elapsed = elapsed(keep);
            target = target(keep);
            actual = actual(keep);
            rawPull = rawPull(keep); %#ok<NASGU>
            output = output(keep);
            errorValue = errorValue(keep);
            adcRaw = adcRaw(keep);

            set(forceTargetLine, 'XData', elapsed, 'YData', target);
            set(forceActualLine, 'XData', elapsed, 'YData', actual);
            set(outputLine, 'XData', elapsed, 'YData', output);
            set(errorLine, 'XData', elapsed, 'YData', errorValue);
            set(adcLine, 'XData', elapsed, 'YData', adcRaw);
            setRollingXLimit([axesForce, axesControl, axesAdc], nowSeconds, rollingWindowSeconds);

            recent = elapsed >= (nowSeconds - 5);
            recentMean = mean(actual(recent));
            recentStd = std(actual(recent));
            statusText = sprintf(['Mode %d | target %.2f N | actual %.2f N | raw %.2f N | output %d | ' ...
                '5 s mean %.2f +/- %.2f N | invalid %d | gaps %d | resets %d | faults %d'], ...
                sample.mode, sample.targetN, sample.actualN, sample.rawPullN, sample.output, ...
                recentMean, recentStd, invalidLines, gapCount, resetCount, faultCount);
            if sample.fault
                set(statusLabel, 'String', ['FAULT LATCHED - ' statusText], ...
                    'BackgroundColor', [0.85 0.15 0.15], 'ForegroundColor', 'w');
            else
                set(statusLabel, 'String', statusText, ...
                    'BackgroundColor', [0.92 0.92 0.92], 'ForegroundColor', 'k');
            end

            hostTime = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSS'));
            fprintf(csvFile, ['%s,%.6f,%u,%u,%.3f,%.3f,%.3f,%u,%d,%.4f,%.4f,%.4f,%u,%s\n'], ...
                hostTime, nowSeconds, sample.deviceTimeMs, sample.mode, sample.targetN, ...
                sample.actualN, sample.rawPullN, sample.adcRaw, sample.output, ...
                sample.errorN, sample.integral, sample.piFeedback, sample.fault, eventName);

            lastSampleAt = nowSeconds;
            lastDeviceTimeMs = sample.deviceTimeMs;
            previousFault = sample.fault;
        end

        if receivedPacket
            drawnow limitrate;
        else
            drawnow;
            pause(0.01);
        end
    end

    if isgraphics(figureHandle)
        exportgraphics(figureHandle, pngPath, 'Resolution', 200);
    end
    fprintf('Monitor stopped. PNG: %s\n', pngPath);
end

function [figureHandle, axesForce, axesControl, axesAdc, statusLabel] = createMonitorFigure(portName)
    figureHandle = figure('Name', ['Read-only STM32 monitor - ' char(portName)], ...
        'NumberTitle', 'off', 'Color', 'w', 'Position', [80, 60, 1200, 860]);
    tiled = tiledlayout(figureHandle, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    axesForce = nexttile(tiled, 1);
    title(axesForce, 'Force tracking');
    ylabel(axesForce, 'Force (N)');
    grid(axesForce, 'on');

    axesControl = nexttile(tiled, 2);
    title(axesControl, 'Controller output and error');
    grid(axesControl, 'on');

    axesAdc = nexttile(tiled, 3);
    title(axesAdc, 'Raw ADC (diagnostic only)');
    xlabel(axesAdc, 'Host elapsed time (s)');
    ylabel(axesAdc, 'ADC counts');
    grid(axesAdc, 'on');

    statusLabel = uicontrol(figureHandle, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.01 0.965 0.98 0.03], 'HorizontalAlignment', 'left', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.92 0.92 0.92], ...
        'String', 'Waiting for TLM data...');
end

function [sample, valid] = parseTlmPacket(line)
    sample = struct('deviceTimeMs', 0, 'mode', 0, 'targetN', 0, 'actualN', 0, ...
        'rawPullN', 0, 'adcRaw', 0, 'output', 0, 'errorN', 0, ...
        'integral', 0, 'piFeedback', 0, 'fault', false);
    valid = false;
    fields = split(string(line), ',');
    if numel(fields) ~= 11 || fields(1) ~= "TLM"
        return;
    end
    values = str2double(fields(2:end));
    if any(~isfinite(values)) || values(1) < 0 || values(5) < 0 || values(5) > 65535
        return;
    end

    sample.deviceTimeMs = uint32(values(1));
    sample.mode = uint8(values(2));
    sample.targetN = values(3);
    sample.actualN = values(4);
    sample.adcRaw = uint16(values(5));
    sample.rawPullN = (double(sample.adcRaw) * 3.3 / 65536.0 - 0.01) * 100.0;
    sample.output = int16(values(6));
    sample.errorN = values(7);
    sample.integral = values(8);
    sample.piFeedback = values(9);
    sample.fault = logical(values(10) ~= 0);
    valid = true;
end

function setRollingXLimit(axesList, nowSeconds, windowSeconds)
    left = max(0, nowSeconds - windowSeconds);
    right = max(windowSeconds, nowSeconds);
    for index = 1:numel(axesList)
        xlim(axesList(index), [left, right]);
    end
end

function markFault(axesForce, axesControl, axesAdc, x)
    xline(axesForce, x, 'r-', 'FAULT', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    xline(axesControl, x, 'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    xline(axesAdc, x, 'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
end

function combined = appendEvent(currentEvent, newEvent)
    if strlength(currentEvent) == 0
        combined = newEvent;
    else
        combined = currentEvent + ";" + newEvent;
    end
end

function acquireMonitorLock(lockDir, portName)
    if isfolder(lockDir)
        error('live_tlm_monitor:AlreadyRunning', ...
            'A live monitor already owns %s. Close that monitor before starting another one.', portName);
    end
    [created, message] = mkdir(lockDir);
    if ~created
        error('live_tlm_monitor:LockFailed', 'Cannot create monitor lock: %s', message);
    end
end

function releaseMonitorLock(lockDir)
    if isfolder(lockDir)
        rmdir(lockDir);
    end
end

function writeStartupError(outputDir, sessionStamp, portName, startupError)
    errorPath = fullfile(outputDir, ['live_tlm_' sessionStamp '_startup_error.txt']);
    errorFile = fopen(errorPath, 'w');
    if errorFile < 0
        return;
    end
    errorCleanup = onCleanup(@() fclose(errorFile)); %#ok<NASGU>
    fprintf(errorFile, 'Read-only monitor startup failed.\n');
    fprintf(errorFile, 'Port: %s\n', portName);
    fprintf(errorFile, 'Time: %s\n\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
    fprintf(errorFile, '%s\n', getReport(startupError, 'extended', 'hyperlinks', 'off'));
end

function closeCsvFile(csvFile)
    if csvFile > 0
        fclose(csvFile);
    end
end

function closeSerialPort(serialHandle)
    if ~isempty(serialHandle) && isvalid(serialHandle)
        delete(serialHandle);
    end
end
