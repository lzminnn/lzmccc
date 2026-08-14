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
    scrollStepSeconds = 3;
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
        'raw_pull_n,adc_raw,output,error,integral,pi_feedback,fault,fault_reason,' ...
        'fault_adc_raw,fault_raw_n,fault_mode,fault_target_n,kp,ki,kd,event\n']);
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

    [forceFigure, axesForce, gainsFigure, axesGains, statusLabel, forceLiveButton, gainsLiveButton] = ...
        createMonitorFigures(portName);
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
    kp = zeros(0, 1);
    ki = zeros(0, 1);
    kd = zeros(0, 1);
    % Keep the complete session in memory so the operator can review an
    % earlier disturbance without stopping the capture. The visible window
    % follows live data by default; mouse wheel/arrow keys switch it to
    % history mode, and R/Home/the button return to live view.
    viewState.followLive = true;
    viewState.leftSeconds = 0;
    set([forceFigure, gainsFigure], 'WindowScrollWheelFcn', @scrollHistory, ...
        'KeyPressFcn', @keyHistory);
    set([forceLiveButton, gainsLiveButton], 'Callback', @returnToLive);

    forceTargetLine = plot(axesForce, NaN, NaN, 'r--', 'LineWidth', 1.4, ...
        'DisplayName', 'Target (N)');
    hold(axesForce, 'on');
    forceActualLine = plot(axesForce, NaN, NaN, 'b-', 'LineWidth', 1.5, ...
        'DisplayName', 'Filtered actual (N)');
    hold(axesForce, 'off');
    yline(axesForce, 25, 'k:', 'Target admission limit', 'HandleVisibility', 'off');
    ylim(axesForce, [-2, 26]);
    legend(axesForce, 'Location', 'northwest');

    kpLine = plot(axesGains, NaN, NaN, 'Color', [0.85 0.20 0.15], ...
        'LineWidth', 1.3, 'DisplayName', 'Kp');
    hold(axesGains, 'on');
    kiLine = plot(axesGains, NaN, NaN, 'Color', [0.15 0.55 0.20], ...
        'LineWidth', 1.3, 'DisplayName', 'Ki');
    kdLine = plot(axesGains, NaN, NaN, 'Color', [0.15 0.35 0.85], ...
        'LineWidth', 1.3, 'DisplayName', 'Kd');
    hold(axesGains, 'off');
    legend(axesGains, 'Location', 'northwest');

    fprintf('Read-only monitor started on %s at %d baud.\n', portName, baudRate);
    fprintf('CSV: %s\n', csvPath);

    while isgraphics(forceFigure) && isgraphics(gainsFigure) && toc(startTime) < durationSeconds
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
                eventName = appendEvent(eventName, "FAULT_" + faultReasonText(sample.faultReason));
                markFault(axesForce, nowSeconds);
                exportgraphics(forceFigure, pngPath, 'Resolution', 200);
            end

            elapsed(end + 1, 1) = nowSeconds; %#ok<AGROW>
            target(end + 1, 1) = sample.targetN; %#ok<AGROW>
            actual(end + 1, 1) = sample.actualN; %#ok<AGROW>
            kp(end + 1, 1) = sample.kp; %#ok<AGROW>
            ki(end + 1, 1) = sample.ki; %#ok<AGROW>
            kd(end + 1, 1) = sample.kd; %#ok<AGROW>
            set(forceTargetLine, 'XData', elapsed, 'YData', target);
            set(forceActualLine, 'XData', elapsed, 'YData', actual);
            set(kpLine, 'XData', elapsed, 'YData', kp);
            set(kiLine, 'XData', elapsed, 'YData', ki);
            set(kdLine, 'XData', elapsed, 'YData', kd);
            updateVisibleWindow(nowSeconds);

            recent = elapsed >= (nowSeconds - 5);
            recentMean = mean(actual(recent));
            recentStd = std(actual(recent));
            statusText = sprintf(['Mode %d | target %.2f N | actual %.2f N | raw %.2f N | output %d | ' ...
                '5 s mean %.2f +/- %.2f N | invalid %d | gaps %d | resets %d | faults %d'], ...
                sample.mode, sample.targetN, sample.actualN, sample.rawPullN, sample.output, ...
                recentMean, recentStd, invalidLines, gapCount, resetCount, faultCount);
            if sample.fault
                faultText = sprintf('FAULT %s | latch ADC %u | latch raw %.2f N | latch target %.2f N | ', ...
                    faultReasonText(sample.faultReason), sample.faultAdcRaw, ...
                    sample.faultRawN, sample.faultTargetN);
                set(statusLabel, 'String', [faultText statusText], ...
                    'BackgroundColor', [0.85 0.15 0.15], 'ForegroundColor', 'w');
            else
                set(statusLabel, 'String', statusText, ...
                    'BackgroundColor', [0.92 0.92 0.92], 'ForegroundColor', 'k');
            end

            hostTime = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSS'));
            fprintf(csvFile, ['%s,%.6f,%u,%u,%.3f,%.3f,%.3f,%u,%d,%.4f,%.4f,%.4f,%u,%u,%u,%.3f,%u,%.3f,%.3f,%.3f,%.3f,%s\n'], ...
                hostTime, nowSeconds, sample.deviceTimeMs, sample.mode, sample.targetN, ...
                sample.actualN, sample.rawPullN, sample.adcRaw, sample.output, ...
                sample.errorN, sample.integral, sample.piFeedback, sample.fault, ...
                sample.faultReason, sample.faultAdcRaw, sample.faultRawN, ...
                sample.faultMode, sample.faultTargetN, sample.kp, sample.ki, sample.kd, eventName);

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

    if isgraphics(forceFigure)
        exportgraphics(forceFigure, pngPath, 'Resolution', 200);
    end
    fprintf('Monitor stopped. PNG: %s\n', pngPath);

    function scrollHistory(~, event)
        if isempty(elapsed)
            return;
        end
        currentLimits = xlim(axesForce);
        shiftSeconds = scrollStepSeconds * event.VerticalScrollCount;
        newestTime = elapsed(end);
        oldestTime = max(0, elapsed(1));
        viewState.followLive = false;
        viewState.leftSeconds = min(max(oldestTime, currentLimits(1) + shiftSeconds), ...
            max(oldestTime, newestTime - rollingWindowSeconds));
        updateVisibleWindow(newestTime);
    end

    function keyHistory(~, event)
        if isempty(elapsed)
            return;
        end
        newestTime = elapsed(end);
        switch lower(event.Key)
            case {'r', 'home', 'end'}
                returnToLive();
            case 'leftarrow'
                moveHistory(-scrollStepSeconds, newestTime);
            case 'rightarrow'
                moveHistory(scrollStepSeconds, newestTime);
        end
    end

    function moveHistory(shiftSeconds, newestTime)
        currentLimits = xlim(axesForce);
        oldestTime = max(0, elapsed(1));
        viewState.followLive = false;
        viewState.leftSeconds = min(max(oldestTime, currentLimits(1) + shiftSeconds), ...
            max(oldestTime, newestTime - rollingWindowSeconds));
        updateVisibleWindow(newestTime);
    end

    function returnToLive(~, ~)
        viewState.followLive = true;
        if ~isempty(elapsed)
            updateVisibleWindow(elapsed(end));
        end
    end

    function updateVisibleWindow(nowSeconds)
        if viewState.followLive
            viewState.leftSeconds = max(0, nowSeconds - rollingWindowSeconds);
        else
            oldestTime = max(0, elapsed(1));
            viewState.leftSeconds = min(max(oldestTime, viewState.leftSeconds), ...
                max(oldestTime, nowSeconds - rollingWindowSeconds));
        end
        rightSeconds = max(rollingWindowSeconds, viewState.leftSeconds + rollingWindowSeconds);
        xlim(axesForce, [viewState.leftSeconds, rightSeconds]);
        xlim(axesGains, [viewState.leftSeconds, rightSeconds]);
        if viewState.followLive
            set([forceLiveButton, gainsLiveButton], 'String', 'Live: ON');
        else
            set([forceLiveButton, gainsLiveButton], 'String', 'Back to live');
        end
    end
end

function [forceFigure, axesForce, gainsFigure, axesGains, statusLabel, forceLiveButton, gainsLiveButton] = createMonitorFigures(portName)
    forceFigure = figure('Name', ['STM32 force tracking - ' char(portName)], ...
        'NumberTitle', 'off', 'Color', 'w', 'Position', [70, 80, 1200, 700]);
    axesForce = axes(forceFigure, 'Position', [0.06, 0.10, 0.91, 0.82]);
    title(axesForce, 'Force tracking');
    ylabel(axesForce, 'Force (N)');
    xlabel(axesForce, 'Time (s)  |  Wheel/Left/Right: history (3 s)  |  R/Home: live');
    grid(axesForce, 'on');

    gainsFigure = figure('Name', ['STM32 adaptive PID gains - ' char(portName)], ...
        'NumberTitle', 'off', 'Color', 'w', 'Position', [110, 120, 1200, 700]);
    axesGains = axes(gainsFigure, 'Position', [0.06, 0.10, 0.91, 0.82]);
    title(axesGains, 'Adaptive PID gains');
    xlabel(axesGains, 'Time (s)');
    ylabel(axesGains, 'Gain value');
    grid(axesGains, 'on');

    statusLabel = uicontrol(forceFigure, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.01 0.965 0.88 0.03], 'HorizontalAlignment', 'left', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.92 0.92 0.92], ...
        'String', 'Waiting for TLM data...');
    forceLiveButton = uicontrol(forceFigure, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.90 0.965 0.09 0.03], 'String', 'Live: ON', ...
        'TooltipString', 'Return the charts to the newest samples (R or Home).');
    gainsLiveButton = uicontrol(gainsFigure, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.90 0.955 0.09 0.035], 'String', 'Live: ON', ...
        'TooltipString', 'Return the charts to the newest samples (R or Home).');
end

function [sample, valid] = parseTlmPacket(line)
    sample = struct('deviceTimeMs', 0, 'mode', 0, 'targetN', 0, 'actualN', 0, ...
        'rawPullN', 0, 'adcRaw', 0, 'output', 0, 'errorN', 0, ...
        'integral', 0, 'piFeedback', 0, 'fault', false, 'faultReason', 0, ...
        'faultAdcRaw', 0, 'faultRawN', 0, 'faultMode', 0, 'faultTargetN', 0);
    sample.kp = NaN;
    sample.ki = NaN;
    sample.kd = NaN;
    valid = false;
    fields = split(string(line), ',');
    if ((numel(fields) ~= 11) && (numel(fields) ~= 16) && (numel(fields) ~= 19)) || fields(1) ~= "TLM"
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
    if numel(fields) == 16
        sample.faultReason = uint8(values(11));
        sample.faultAdcRaw = uint16(values(12));
        sample.faultRawN = values(13);
        sample.faultMode = uint8(values(14));
        sample.faultTargetN = values(15);
    end
    if numel(fields) == 19
        sample.faultReason = uint8(values(11));
        sample.faultAdcRaw = uint16(values(12));
        sample.faultRawN = values(13);
        sample.faultMode = uint8(values(14));
        sample.faultTargetN = values(15);
        sample.kp = values(16);
        sample.ki = values(17);
        sample.kd = values(18);
    end
    valid = true;
end

function text = faultReasonText(reason)
    switch reason
        case 1
            text = "RAW_TENSION";
        case 2
            text = "TARGET_REQUEST";
        case 3
            text = "DIRECT_REQUEST";
        case 4
            text = "TARGET_STATE";
        otherwise
            text = "UNKNOWN";
    end
end

function markFault(axesForce, x)
    xline(axesForce, x, 'r-', 'FAULT', 'LineWidth', 1.5, 'HandleVisibility', 'off');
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
