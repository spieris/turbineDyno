classdef turbineDyno_exported < matlab.apps.AppBase
    %TURBINEDYNO_EXPORTED characterize turbine rig drivetrain efficiency
    %   Supun Pieris
    %   2026-12-14
    %   
    %   
    %   V0.1 Alpha (motorcycle)

    % Properties that correspond to app components
    properties (Access = public)
        UIFigure                      matlab.ui.Figure
        logDataPanel                  matlab.ui.container.Panel
        logDataDurationInput          matlab.ui.control.NumericEditField
        logDataDurationInputLabel     matlab.ui.control.Label
        logDataCancelButton           matlab.ui.control.Button
        logDataRequestButton          matlab.ui.control.Button
        brakeControlPanel             matlab.ui.container.Panel
        brakeVoltageCurrentDisplay    matlab.ui.control.NumericEditField
        PresentvalueVEditFieldLabel   matlab.ui.control.Label
        brakeVoltageResetButton       matlab.ui.control.Button
        brakeVoltageSetCurrentButton  matlab.ui.control.Button
        brakeVoltageRequestInput      matlab.ui.control.Spinner
        RequestedvoltageVLabel        matlab.ui.control.Label
        liveDisplayPanel              matlab.ui.container.Panel
        zeroStatusLight               matlab.ui.control.Lamp
        clearButton                   matlab.ui.control.Button
        resetButton                   matlab.ui.control.Button
        rezeroButton                  matlab.ui.control.Button
        zeroDurationInput             matlab.ui.control.NumericEditField
        zerodurationsEditFieldLabel   matlab.ui.control.Label
        unzeroButton                  matlab.ui.control.Button
        zeroButton                    matlab.ui.control.Button
        liveDisplayTimeWindowInput    matlab.ui.control.NumericEditField
        windowsEditFieldLabel         matlab.ui.control.Label
        liveDisplayDensityInput       matlab.ui.control.NumericEditField
        liveDisplayDensityLabel       matlab.ui.control.Label
        ProgramstatusLabel            matlab.ui.control.Label
        statusMsgBox                  matlab.ui.control.TextArea
        programLabel                  matlab.ui.control.Label
        axesLiveEfficiency            matlab.ui.control.UIAxes
        axesLiveTorques               matlab.ui.control.UIAxes
        axesLiveSpeeds                matlab.ui.control.UIAxes
        axesLiveMoments               matlab.ui.control.UIAxes
        axesLiveForces                matlab.ui.control.UIAxes
    end

    % User properties
    properties (Access = private)

        % daq properties
        sensorDAQ
        sampleRate = 1000;              % [Hz]
        scansAvaiableCallbackRate = 10; % [Hz]        
        controlDAQ
        outputRate = 100;
        
        % load cell 
        loadCellDev    = "Dev1"
        loadCellCh     = 0:5
        loadCellSig    = "voltage"
        loadCellChType = "SingleEnded";

        % torque sensors
        torqueInDev    = "Dev2"
        torqueInCh     = "ai0"
        torqueInSignal = "voltage"
        torqueInChType = "SingleEnded";
        torqueOutDev    = "Dev2"
        torqueOutCh     = "ai1"
        torqueOutSignal = "voltage"
        torqueOutChType = "SingleEnded";
        
        % encoders
        encoderInDev        = "Dev3";
        encoderInCh         = "ctr0"; % connect A or B to PFI8
        encoderInSignal     = "EdgeCount";
        encoderInActiveEdge = "Rising";
        encoderOutDev        = "Dev3";
        encoderOutCh         = "ctr1"; % connect A or B to PFI3
        encoderOutSignal     = "EdgeCount";
        encoderOutActiveEdge = "Rising";
        
        % brake control
        brakeDev       = "Dev2";
        brakeControlCh = "ao0";
        brakeSignal    = "voltage";
        brakeVoltageStartValue = 0;
        brakeVoltageRequestedValue = 0;
        brakeVoltageCurrentValue = 0;

        % calibrations and sensor properties
        calibLoadcell  = ones(6,6)
        calibTorqueIn  = 1
        calibTorqueOut = 1         
        encoderInPPR    = 1;
        encoderOutPPR    = 1;

        % live plots and default settings
        livePlotForce
        livePlotMoment
        livePlotTorque
        livePlotSpeed
        livePlotEfficiency
        plotPointDensity   = [] % set this to 10% of sampleRate in startupfcn
        liveViewTimeWindow = 10 % [s]
        zeroMeasureTimeSec = 10 % [sec]

        % FIFO buffers
        timestampsFIFOBuffer = []
        zeroDataFIFOBuffer   = []
        forcesFIFOBuffer     = []
        momentsFIFOBuffer    = []
        torqueInFIFOBuffer   = []
        torqueOutFIFOBuffer  = []
        speedInFIFOBuffer    = [];
        speedOutFIFOBuffer   = [];
        
        % zero data
        zeroData
        zeroDataPrev
        loadCellZero 
        loadCellZeroPrev
        torqueInZero
        torqueInZeroPrev
        torqueOutZero
        torqueOutZeroPrev

        % save data
        tempBinFilepath
        tempBinFileHandle
        logDataMeasureTime = 10 % [sec]
        logDataRequestedSampleCount = 0;
        logDataAcquiredSampleCount  = 0;

        % flags
        isReqestedNewZero   = false;
        isDoneZeroTaken     = false;
        isRequestedDataLog  = false;
        isDoneDataLog       = false;
        isDoneDataSave      = false;

    end
    
    % User functions + callbacks
    methods (Access = private)
        
        % callback function that runs when enough data available from daqs
        function scansAvailableCallback(app, src, ~)
            if ~isvalid(app)
                return
            end
            
            % read in data
            [rawData,timestamps,~] = read(src, src.ScansAvailableFcnCount, 'OutputFormat','Matrix');
            
            % if a data save is requested, stream raw data binary file for later processing
            if app.isRequestedDataLog
                % TODO: BUG fclose and fwrite throw invalid file identifier
                % latestData = [timestamps, rawData]';
                % app.logDataAcquiredSampleCount = app.logDataAcquiredSampleCount + length(latestData);
                % if app.logDataAcquiredSampleCount > app.logDataRequestedSampleCount
                %     app.isRequestedDataLog = 'false';
                %     app.isDoneDataLog      = 'true';
                %     fclose(app.tempBinFileHandle);
                % else
                %     fwrite(app.tempBinFileHandle, latestData, 'double');
                % end
            end

            % apply calibrations/process
            loadcellData = (app.calibLoadcell*rawData(:,1:6)')'; 
            torqueInData = app.calibTorqueIn*rawData(:,7);
            torqueOutData = app.calibTorqueOut*rawData(:,8);
            dCountsIn  = rawData(end,10) - rawData(1,10);
            dCountsOut = rawData(end,11) - rawData(1,11);
            dtime      = timestamps(end)-timestamps(1);
            countConvertMatrix = 60*ones(size(timestamps));
            speedInData  = countConvertMatrix*dCountsIn/(app.encoderInPPR*dtime);
            speedOutData = countConvertMatrix*dCountsOut/(app.encoderOutPPR*dtime);      
            
            % update buffer size and store data in buffers
            buffersize = round(app.sensorDAQ.Rate * app.liveDisplayTimeWindowInput.Value) + 1;
            [app.timestampsFIFOBuffer,~] = storeFIFO(app, app.timestampsFIFOBuffer, buffersize, timestamps);
            [app.forcesFIFOBuffer,~]     = storeFIFO(app, app.forcesFIFOBuffer,     buffersize, loadcellData(:,1:3)) ;
            [app.momentsFIFOBuffer,~]    = storeFIFO(app, app.momentsFIFOBuffer,    buffersize, loadcellData(:,4:6)) ;
            [app.torqueInFIFOBuffer,~]   = storeFIFO(app, app.torqueInFIFOBuffer,   buffersize, torqueInData);
            [app.torqueOutFIFOBuffer,~]  = storeFIFO(app, app.torqueOutFIFOBuffer,  buffersize, torqueOutData);
            [app.speedInFIFOBuffer,~]  = storeFIFO(app, app.speedInFIFOBuffer,  buffersize, speedInData);
            [app.speedOutFIFOBuffer,~] = storeFIFO(app, app.speedOutFIFOBuffer, buffersize, speedOutData);
            
            % if a new zero is requested, create, fill, and process zero data buffer
            if app.isReqestedNewZero 
                zeroDataBufferSize = round(app.sensorDAQ.Rate * app.zeroDurationInput.Value) + 1;
                [app.zeroDataFIFOBuffer,isZeroBufferFull] = storeFIFO(app, app.zeroDataFIFOBuffer,  zeroDataBufferSize, rawData); 
                if isZeroBufferFull
                    % voltage zeros                    
                    app.zeroData = mean(app.zeroDataFIFOBuffer,1);       
                    app.zeroDataPrev = app.zeroData;

                    % dimensional zeros                    
                    app.loadCellZero = (app.calibLoadcell*(app.zeroData(1:6)'))'; app.loadCellZeroPrev  = app.loadCellZero;
                    app.torqueInZero = app.calibTorqueIn*app.zeroData(7);         app.torqueInZeroPrev  = app.torqueInZero;
                    app.torqueOutZero = app.calibTorqueOut*app.zeroData(8);       app.torqueOutZeroPrev = app.torqueOutZero;
                    
                    % update status and reset flags
                    app.statusMsgBox.Value = "Updating zero offsets DONE";
                    app.isReqestedNewZero  = false;
                    app.isDoneZeroTaken    = true;
                    updateGUIzeroStatus(app,app.isDoneZeroTaken);

                    % flush buffer
                    app.zeroDataFIFOBuffer = [];
                end
            end
            
            % update live plots
            forcesYData     = app.forcesFIFOBuffer    - app.loadCellZero(1:3);
            momentsYData    = app.momentsFIFOBuffer   - app.loadCellZero(4:6);
            torqueInYData   = app.torqueInFIFOBuffer  - app.torqueInZero;
            torqueOutYData  = app.torqueOutFIFOBuffer - app.torqueOutZero;
            speedInYData    = app.speedInFIFOBuffer;
            speedOutYData   = app.speedOutFIFOBuffer;
            efficiencyYData = abs(torqueOutYData.*speedOutYData./torqueInYData./speedInYData);
            efficiencyYData(isnan(efficiencyYData)) = 0; % there is a potential for dividing by zero when not running turbine
            for index = 1:numel(app.livePlotForce)
                set(app.livePlotForce(index),  'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                               'YData', forcesYData(1:app.plotPointDensity:end,index));
                set(app.livePlotMoment(index), 'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                               'YData', momentsYData(1:app.plotPointDensity:end,index));
            end
            set(app.livePlotTorque(1), 'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                       'YData', torqueInYData(1:app.plotPointDensity:end));
            set(app.livePlotTorque(2), 'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                       'YData', torqueOutYData(1:app.plotPointDensity:end));
            set(app.livePlotSpeed(1),  'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                       'YData', speedInYData(1:app.plotPointDensity:end));
            set(app.livePlotSpeed(2),  'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                       'YData', speedOutYData(1:app.plotPointDensity:end));
            set(app.livePlotEfficiency,'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                       'YData', efficiencyYData(1:app.plotPointDensity:end));

            % update plot limits
            timeBounds    = [app.timestampsFIFOBuffer(1), app.timestampsFIFOBuffer(end)];
            forcesAbsMax  = max(abs(forcesYData(:)));
            forcesBounds  = 1.05*[-forcesAbsMax,forcesAbsMax];
            momentsAbsMax = max(abs(momentsYData(:)));
            momentsBounds = 1.05*[-momentsAbsMax,momentsAbsMax];
            speedsAbsMax  = max(abs([speedInYData,speedOutYData]),[],'all');
            speedsBounds  = 1.05*[-1,speedsAbsMax+1];
            torquesAbsMax = max(abs([torqueInYData,torqueOutYData]),[],'all');
            torquesBounds = 1.05*[-torquesAbsMax,torquesAbsMax];
            if numel(app.timestampsFIFOBuffer) > 1
                xlim(app.axesLiveForces,     timeBounds)               
                xlim(app.axesLiveMoments,    timeBounds)  
                xlim(app.axesLiveTorques,    timeBounds)
                xlim(app.axesLiveSpeeds,     timeBounds)
                xlim(app.axesLiveEfficiency, timeBounds) 
            end
            ylim(app.axesLiveForces,     forcesBounds)
            ylim(app.axesLiveMoments,    momentsBounds)
            ylim(app.axesLiveTorques,    torquesBounds)
            ylim(app.axesLiveSpeeds,     speedsBounds)
            ylim(app.axesLiveEfficiency, [-0.2,1.2])
        end

        % Store in FIFO Buffer - code from LiveDataAcquisition.mlapp example
        function [data, isBufferFull] = storeFIFO(~, data, buffersize, datablock)

            % assume the buffer is not full to start. Set to false in cases,
            % where the buffer is confirmed to be not full
            isBufferFull = true;

            % If the data size is greater than the buffer size, keep only the
            % the latest "buffer size" worth of data
            % This can occur if the buffer size is changed to a lower value during acquisition
            if size(data,1) > buffersize
                data = data(end-buffersize+1:end,:);
            end

            if size(datablock,1) < buffersize
                % Data block size (number of rows) is smaller than the buffer size
                if size(data,1) == buffersize
                    % Current data size is already equal to buffer size.
                    % Discard older data and append new data block,
                    % and keep data size equal to buffer size.
                    shiftPosition = size(datablock,1);
                    data = circshift(data,-shiftPosition);
                    data(end-shiftPosition+1:end,:) = datablock;
                elseif (size(data,1) < buffersize) && (size(data,1)+size(datablock,1) > buffersize)
                    % Current data size is less than buffer size and appending the new
                    % data block results in a size greater than the buffer size.
                    data = [data; datablock];
                    shiftPosition = size(data,1) - buffersize;
                    data = circshift(data,-shiftPosition);
                    data(buffersize+1:end, :) = [];
                else
                    % Current data size is less than buffer size and appending the new
                    % data block results in a size smaller than or equal to the buffer size.
                    % (if (size(data,1) < buffersize) && (size(data,1)+size(datablock,1) <= buffersize))
                    data = [data; datablock];
                    isBufferFull = false;
                end
            else
                % Data block size (number of rows) is larger than or equal to buffer size
                data = datablock(end-buffersize+1:end,:);
            end
        end
        
        % flush all buffers
        function flushAllBuffers(app)
            app.timestampsFIFOBuffer = [];
            app.forcesFIFOBuffer     = [];
            app.momentsFIFOBuffer    = [];
            app.zeroDataFIFOBuffer   = [];
            app.torqueInFIFOBuffer   = [];
            app.torqueOutFIFOBuffer  = [];
            app.speedInFIFOBuffer = [];
            app.speedOutFIFOBuffer = [];
        end
        
        % update gui based on zero status
        function updateGUIzeroStatus(app,zeroDone)
            if zeroDone
                app.zeroStatusLight.Enable = "on";
                app.unzeroButton.Enable    = "on";
                app.rezeroButton.Enable    = "on";
                app.zeroButton.Enable      = "off";
            else
                app.zeroStatusLight.Enable = "off";
                app.unzeroButton.Enable    = "off";
                app.rezeroButton.Enable    = "off";
                app.zeroButton.Enable      = "on";
            end
        end        
    end

    % Callbacks that handle component events
    methods (Access = private)

        % Code that executes after component creation
        function startup(app)
            app.statusMsgBox.Value = "Starting turbine dyno program"; pause(2);
            
            % disable gui elements
            app.logDataPanel.Enable      = "off";
            app.brakeControlPanel.Enable = "off";
            app.liveDisplayPanel.Enable  = "off";

            % compute default values if needed
            app.plotPointDensity = round(0.1*app.sampleRate);
            
            % update gui elements with default values
            app.statusMsgBox.Value = "Setting default values";  pause(2)
            app.zeroDurationInput.Value          = app.zeroMeasureTimeSec;
            app.liveDisplayDensityInput.Value    = app.plotPointDensity;
            app.liveDisplayTimeWindowInput.Value = app.liveViewTimeWindow;
            app.brakeVoltageRequestInput.Value   = app.brakeVoltageStartValue;
            app.brakeVoltageCurrentDisplay.Value = app.brakeVoltageStartValue;
            app.logDataDurationInput.Value       = app.logDataMeasureTime;
            updateGUIzeroStatus(app,app.isDoneZeroTaken);
            
            % initialize graphical objects
            app.livePlotForce  = plot(app.axesLiveForces,nan(1,1),nan(1,3));
            legend(app.axesLiveForces,{'Fx','Fy','Fz'})
            app.livePlotMoment = plot(app.axesLiveMoments,nan(1,1),nan(1,3));
            legend(app.axesLiveMoments,{'Mx','My','Mz'})
            app.livePlotTorque = plot(app.axesLiveTorques,nan(1,1),nan(1,2));
            legend(app.axesLiveTorques,{'Input','Output'})
            app.livePlotSpeed = plot(app.axesLiveSpeeds,nan(1,1),nan(1,2));
            legend(app.axesLiveSpeeds,{'Input','Output'})
            app.livePlotEfficiency = plot(app.axesLiveEfficiency,nan,nan);

            % initialize and configure daq objects and callback functions
            app.statusMsgBox.Value = "Initializing DAQs"; pause(2)
            daqreset;

            dqIn = daq("ni");
            dqIn.Rate = app.sampleRate;
            dqIn.ScansAvailableFcnCount = round(app.sampleRate./app.scansAvaiableCallbackRate);
            dqIn.ScansAvailableFcn = @(src,event) scansAvailableCallback(app, src, event);

            dqOut = daq("ni");
            dqOut.Rate = app.outputRate;

            % input line definitions
            loadCellLine  = addinput(dqIn, app.loadCellDev,  app.loadCellCh,  app.loadCellSig);
            for i = 1:numel(loadCellLine)
                loadCellLine(i).TerminalConfig  = app.loadCellChType;
            end            
            torqueInLine  = addinput(dqIn, app.torqueInDev,  app.torqueInCh,  app.torqueInSignal);  
            torqueInLine.TerminalConfig  = app.torqueInChType;
            torqueOutLine = addinput(dqIn, app.torqueOutDev, app.torqueOutCh, app.torqueOutSignal); 
            torqueOutLine.TerminalConfig = app.torqueOutChType;
            addinput(dqIn, app.encoderOutDev, "ai0","voltage") % dummy input to give clock to encoder channels
            encoderInLine  = addinput(dqIn, app.encoderInDev, app.encoderInCh, app.encoderInSignal);
            encoderInLine.ActiveEdge = app.encoderInActiveEdge;
            encoderOutLine = addinput(dqIn, app.encoderOutDev, app.encoderOutCh, app.encoderOutSignal);
            encoderOutLine.ActiveEdge = app.encoderOutActiveEdge;
            
            % output line definitions
            addoutput(dqOut,app.brakeDev,app.brakeControlCh,app.brakeSignal)

            % load calibration files
            app.statusMsgBox.Value = "Loading calibrations..."; pause(2)
            try
                tempCalib = load(pwd+"\sensorCalibrations.mat");
                app.calibLoadcell  = tempCalib.FT40312;
                app.calibTorqueIn  = tempCalib.TM308;
                app.calibTorqueOut = tempCalib.T22;
                app.encoderInPPR   = tempCalib.TM308ppr;
                app.encoderOutPPR  = tempCalib.ITD69ppr;
                app.statusMsgBox.Value = "Loading calibrations DONE"; pause(2)
            catch exception
                uialert(app.UIFigure, exception.message, 'Calibration loading error');
                app.statusMsgBox.Value = "Loading calibrations FAILED. Voltages displayed"; pause(2)
            end

            % take zero measurement 
            startupZeroResponse = uiconfirm(app.UIFigure,"Do you want to take a zero measurement? (" + num2str(app.zeroMeasureTimeSec) + " sec)","Startup zero");
            if strcmp(startupZeroResponse,"OK")         
                app.statusMsgBox.Value = "Zero measurements STARTED (" + num2str(app.zeroMeasureTimeSec) + " sec)";
                [zeroDataStart,~,~] = read(dqIn,seconds(app.zeroMeasureTimeSec),"OutputFormat","Matrix");
                app.zeroData = mean(zeroDataStart,1);                
                app.statusMsgBox.Value = "Zero measurements DONE"; 
                app.isDoneZeroTaken = true;
                updateGUIzeroStatus(app,app.isDoneZeroTaken);
            else                
                app.zeroData = zeros(1,numel(dqIn.Channels));        
                app.statusMsgBox.Value = "Zero measurements SKIPPED"; 
                app.isDoneZeroTaken = false;
                updateGUIzeroStatus(app,app.isDoneZeroTaken);
            end
            app.zeroDataPrev = app.zeroData;
                                   
            % compute dimensional zeros
            app.loadCellZero  = (app.calibLoadcell*(app.zeroData(1:6)'))'; app.loadCellZeroPrev = app.loadCellZero;
            app.torqueInZero  = app.calibTorqueIn*app.zeroData(7);         app.torqueInZeroPrev  = app.torqueInZero;
            app.torqueOutZero = app.calibTorqueOut*app.zeroData(8);        app.torqueOutZeroPrev = app.torqueOutZero;

            % start background data acquisition                 
            try
                start(dqIn,'continuous');
                write(dqOut,app.brakeVoltageStartValue);
                app.statusMsgBox.Value = "Live data acquisition started"; 
            catch exception                    
                uialert(app.UIFigure, exception.message, 'Live data start error');     
                app.statusMsgBox.Value = "Live data acquisition start error";
            end
            
            % enable gui elements
            app.logDataPanel.Enable      = "on";
            app.brakeControlPanel.Enable = "on";
            app.liveDisplayPanel.Enable   = "on";

            % send daq objects to app variables access
            app.sensorDAQ  = dqIn;
            app.controlDAQ = dqOut;
        end

        % Close request function: UIFigure
        function UIFigureCloseRequest(app, event)

            closeResponse = uiconfirm(app.UIFigure,"Do you want to close the app?","Quit program");
            
            if strcmp(closeResponse,"OK")
                app.statusMsgBox.Value = "Quitting program";
                stop(app.sensorDAQ);
                write(app.controlDAQ,0);
                stop(app.controlDAQ);
                daqreset;
                delete(app);
            else
                return
            end
        end

        % Value changed function: liveDisplayDensityInput
        function liveDisplayDensityInputValueChanged(app, event)
            value = round(app.liveDisplayDensityInput.Value);
            app.plotPointDensity = value;
            app.liveDisplayDensityInput.Value = value;
        end

        % Value changed function: liveDisplayTimeWindowInput
        function liveDisplayTimeWindowInputValueChanged(app, event)
            value = round(app.liveDisplayTimeWindowInput.Value,1);
            app.liveViewTimeWindow = value;
            app.liveDisplayTimeWindowInput.Value = value;
        end

        % Value changed function: zeroDurationInput
        function zeroDurationInputValueChanged(app, event)
            value = round(app.zeroDurationInput.Value);
            app.zeroMeasureTimeSec = value;
            app.zeroDurationInput.Value = value;
            app.statusMsgBox.Value = "Zero time duration changed";
        end

        % Button pushed function: unzeroButton
        function unzeroButtonPushed(app, event)
            % voltage zeros
            app.zeroDataPrev = app.zeroData;
            app.zeroData     = zeros(size(app.zeroData));

            % dimensional zeros
            app.loadCellZeroPrev  = app.loadCellZero;  app.loadCellZero  = zeros(size(app.loadCellZero));
            app.torqueInZeroPrev  = app.torqueInZero;  app.torqueInZero  = zeros(size(app.torqueInZero));
            app.torqueOutZeroPrev = app.torqueOutZero; app.torqueOutZero = zeros(size(app.torqueOutZero));

            app.statusMsgBox.Value = "Unzerod plots";
        end

        % Button pushed function: rezeroButton
        function rezeroButtonPushed(app, event)
            if app.isDoneZeroTaken
                % voltage zeros 
                app.zeroData = app.zeroDataPrev;
    
                % dimensional zeros
                app.loadCellZero  = app.loadCellZeroPrev;
                app.torqueInZero  = app.torqueInZeroPrev;
                app.torqueOutZero = app.torqueOutZeroPrev;

                app.statusMsgBox.Value = "Reapplied zero to plots";
            else
                app.statusMsgBox.Value = "Take zero offset measurement first";
            end
        end

        % Button pushed function: resetButton
        function resetButtonPushed(app, event)
            % flush buffers
            flushAllBuffers(app)
            
            % set flags and status
            app.isDoneZeroTaken = false;
            updateGUIzeroStatus(app,app.isDoneZeroTaken)

            % reset zeros
            app.zeroData      = zeros(1,numel(app.sensorDAQ.Channels));    app.zeroDataPrev      = app.zeroData;
            app.loadCellZero  = (app.calibLoadcell*(app.zeroData(1:6)'))'; app.loadCellZeroPrev  = app.loadCellZero;
            app.torqueInZero  = app.calibTorqueIn*app.zeroData(7);         app.torqueInZeroPrev  = app.torqueInZero;
            app.torqueOutZero = app.calibTorqueOut*app.zeroData(8);        app.torqueOutZeroPrev = app.torqueOutZero;

            app.statusMsgBox.Value   = "Data display and zero reset";
        end

        % Button pushed function: zeroButton
        function zeroButtonPushed(app, event)
            app.zeroDataFIFOBuffer = [];
            app.isReqestedNewZero  = true;
            app.statusMsgBox.Value = "Updating zero offsets";            
        end

        % Button pushed function: clearButton
        function clearButtonPushed(app, event)
            flushAllBuffers(app)
            app.statusMsgBox.Value = "Cleared plots";
        end

        % Button pushed function: brakeVoltageSetCurrentButton
        function brakeVoltageSetCurrentButtonPushed(app, event)
            write(app.controlDAQ,app.brakeVoltageRequestedValue);
            app.brakeVoltageCurrentValue = app.brakeVoltageRequestedValue;
            app.brakeVoltageCurrentDisplay.Value = app.brakeVoltageCurrentValue;
            app.statusMsgBox.Value = "Brake voltage output changed";
        end

        % Button pushed function: brakeVoltageResetButton
        function brakeVoltageResetButtonPushed(app, event)
            write(app.controlDAQ,app.brakeVoltageStartValue);
            app.brakeVoltageRequestedValue       = app.brakeVoltageStartValue;
            app.brakeVoltageRequestInput.Value   = app.brakeVoltageStartValue;
            app.brakeVoltageCurrentValue         = app.brakeVoltageStartValue;
            app.brakeVoltageCurrentDisplay.Value = app.brakeVoltageStartValue;
            app.statusMsgBox.Value = "Brake reset complete";
        end

        % Value changing function: brakeVoltageRequestInput
        function brakeVoltageRequestInputValueChanging(app, event)
            changingValue = event.Value;
            app.brakeVoltageRequestedValue = changingValue;
        end

        % Value changed function: brakeVoltageRequestInput
        function brakeVoltageRequestInputValueChanged(app, event)
            value = app.brakeVoltageRequestInput.Value;
            app.brakeVoltageRequestedValue = value;
        end

        % Button pushed function: logDataRequestButton
        function logDataRequestButtonPushed(app, event)
            % determine number of samples once (should not be dynamic
            % unlike buffers for live view
            app.logDataRequestedSampleCount = round(app.logDataMeasureTime*app.sensorDAQ.Rate);
            
            % create temporary file
            app.tempBinFilepath = '../temp.bin'; % TODO: switch to a temporary file in the user temp folder
            app.tempBinFileHandle = fopen(app.tempBinFilepath, 'w');
            app.isDoneDataLog = 'false';
            assignin('base','fileIDbutton',app.tempBinFileHandle)

            % update status message
            if app.tempBinFileHandle == -1
                app.statusMsgBox.Value = "Saving data ERROR: unable to open file";
            else    
                app.statusMsgBox.Value = "Saving data ...";
                app.isRequestedDataLog = true;
            end

        end

        % Button pushed function: logDataCancelButton
        function logDataCancelButtonPushed(app, event)
            app.isRequestedDataLog = false;
            app.statusMsgBox.Value = "Saving data INTERRUPTED";
        end

        % Value changed function: logDataDurationInput
        function logDataDurationInputValueChanged(app, event)
            value = round(app.logDataDurationInput.Value);
            app.logDataMeasureTime = value;
            app.logDataDurationInput.Value = value;
            app.statusMsgBox.Value = "Data log duration changed.";
        end
    end

    % Component initialization
    methods (Access = private)

        % Create UIFigure and components
        function createComponents(app)

            % Create UIFigure and hide until all components are created
            app.UIFigure = uifigure('Visible', 'off');
            app.UIFigure.Position = [10 10 1900 1000];
            app.UIFigure.Name = 'MATLAB App';
            app.UIFigure.Resize = 'off';
            app.UIFigure.CloseRequestFcn = createCallbackFcn(app, @UIFigureCloseRequest, true);

            % Create axesLiveForces
            app.axesLiveForces = uiaxes(app.UIFigure);
            title(app.axesLiveForces, 'Forces')
            xlabel(app.axesLiveForces, 'time [sec]')
            ylabel(app.axesLiveForces, 'Force [N]')
            zlabel(app.axesLiveForces, 'Z')
            app.axesLiveForces.Toolbar = [];
            app.axesLiveForces.Position = [18 529 495 402];

            % Create axesLiveMoments
            app.axesLiveMoments = uiaxes(app.UIFigure);
            title(app.axesLiveMoments, 'Moments')
            xlabel(app.axesLiveMoments, 'time [sec]')
            ylabel(app.axesLiveMoments, 'Moment [Nm]')
            zlabel(app.axesLiveMoments, 'Z')
            app.axesLiveMoments.Toolbar = [];
            app.axesLiveMoments.Position = [18 118 495 402];

            % Create axesLiveSpeeds
            app.axesLiveSpeeds = uiaxes(app.UIFigure);
            title(app.axesLiveSpeeds, 'Speeds')
            xlabel(app.axesLiveSpeeds, 'time [sec]')
            ylabel(app.axesLiveSpeeds, 'Rotation speed [rpm]')
            zlabel(app.axesLiveSpeeds, 'Z')
            app.axesLiveSpeeds.Toolbar = [];
            app.axesLiveSpeeds.Position = [527 529 495 402];

            % Create axesLiveTorques
            app.axesLiveTorques = uiaxes(app.UIFigure);
            title(app.axesLiveTorques, 'Torque')
            xlabel(app.axesLiveTorques, 'time [sec]')
            ylabel(app.axesLiveTorques, 'Torque [Nm]')
            zlabel(app.axesLiveTorques, 'Z')
            app.axesLiveTorques.Toolbar = [];
            app.axesLiveTorques.Position = [527 118 495 402];

            % Create axesLiveEfficiency
            app.axesLiveEfficiency = uiaxes(app.UIFigure);
            title(app.axesLiveEfficiency, 'Drivetrain Efficiency')
            xlabel(app.axesLiveEfficiency, 'time [sec]')
            ylabel(app.axesLiveEfficiency, '\eta')
            zlabel(app.axesLiveEfficiency, 'Z')
            app.axesLiveEfficiency.Toolbar = [];
            app.axesLiveEfficiency.Position = [1020 529 862 402];

            % Create programLabel
            app.programLabel = uilabel(app.UIFigure);
            app.programLabel.FontSize = 36;
            app.programLabel.FontColor = [0.2314 0.6667 0.1961];
            app.programLabel.Position = [17 929 495 72];
            app.programLabel.Text = 'TURBINE DYNO PROGRAM';

            % Create statusMsgBox
            app.statusMsgBox = uitextarea(app.UIFigure);
            app.statusMsgBox.Editable = 'off';
            app.statusMsgBox.FontSize = 18;
            app.statusMsgBox.Placeholder = 'Status messages';
            app.statusMsgBox.Position = [1188 140 695 44];

            % Create ProgramstatusLabel
            app.ProgramstatusLabel = uilabel(app.UIFigure);
            app.ProgramstatusLabel.HorizontalAlignment = 'right';
            app.ProgramstatusLabel.FontSize = 18;
            app.ProgramstatusLabel.FontColor = [0 0 0];
            app.ProgramstatusLabel.Position = [1047 161 127 23];
            app.ProgramstatusLabel.Text = 'Program status';

            % Create liveDisplayPanel
            app.liveDisplayPanel = uipanel(app.UIFigure);
            app.liveDisplayPanel.Title = 'Live display settings';
            app.liveDisplayPanel.FontWeight = 'bold';
            app.liveDisplayPanel.FontSize = 14;
            app.liveDisplayPanel.Position = [18 12 627 93];

            % Create liveDisplayDensityLabel
            app.liveDisplayDensityLabel = uilabel(app.liveDisplayPanel);
            app.liveDisplayDensityLabel.HorizontalAlignment = 'right';
            app.liveDisplayDensityLabel.Position = [9 39 40 22];
            app.liveDisplayDensityLabel.Text = 'density';

            % Create liveDisplayDensityInput
            app.liveDisplayDensityInput = uieditfield(app.liveDisplayPanel, 'numeric');
            app.liveDisplayDensityInput.ValueChangedFcn = createCallbackFcn(app, @liveDisplayDensityInputValueChanged, true);
            app.liveDisplayDensityInput.Position = [63 36 40 28];

            % Create windowsEditFieldLabel
            app.windowsEditFieldLabel = uilabel(app.liveDisplayPanel);
            app.windowsEditFieldLabel.HorizontalAlignment = 'right';
            app.windowsEditFieldLabel.Position = [2 9 57 22];
            app.windowsEditFieldLabel.Text = 'window [s]';

            % Create liveDisplayTimeWindowInput
            app.liveDisplayTimeWindowInput = uieditfield(app.liveDisplayPanel, 'numeric');
            app.liveDisplayTimeWindowInput.ValueChangedFcn = createCallbackFcn(app, @liveDisplayTimeWindowInputValueChanged, true);
            app.liveDisplayTimeWindowInput.Position = [63 6 40 28];

            % Create zeroButton
            app.zeroButton = uibutton(app.liveDisplayPanel, 'push');
            app.zeroButton.ButtonPushedFcn = createCallbackFcn(app, @zeroButtonPushed, true);
            app.zeroButton.BackgroundColor = [0.2902 0.8588 0.251];
            app.zeroButton.Position = [113 6 51 28];
            app.zeroButton.Text = 'Zero';

            % Create unzeroButton
            app.unzeroButton = uibutton(app.liveDisplayPanel, 'push');
            app.unzeroButton.ButtonPushedFcn = createCallbackFcn(app, @unzeroButtonPushed, true);
            app.unzeroButton.BackgroundColor = [0.9294 0.6941 0.1255];
            app.unzeroButton.Position = [226 6 57 28];
            app.unzeroButton.Text = 'Unzero';

            % Create zerodurationsEditFieldLabel
            app.zerodurationsEditFieldLabel = uilabel(app.liveDisplayPanel);
            app.zerodurationsEditFieldLabel.HorizontalAlignment = 'right';
            app.zerodurationsEditFieldLabel.Position = [113 40 91 22];
            app.zerodurationsEditFieldLabel.Text = 'zero duration [s]';

            % Create zeroDurationInput
            app.zeroDurationInput = uieditfield(app.liveDisplayPanel, 'numeric');
            app.zeroDurationInput.ValueChangedFcn = createCallbackFcn(app, @zeroDurationInputValueChanged, true);
            app.zeroDurationInput.Position = [220 38 63 27];

            % Create rezeroButton
            app.rezeroButton = uibutton(app.liveDisplayPanel, 'push');
            app.rezeroButton.ButtonPushedFcn = createCallbackFcn(app, @rezeroButtonPushed, true);
            app.rezeroButton.BackgroundColor = [0.8706 0.3294 0];
            app.rezeroButton.Position = [169 6 52 28];
            app.rezeroButton.Text = 'Rezero';

            % Create resetButton
            app.resetButton = uibutton(app.liveDisplayPanel, 'push');
            app.resetButton.ButtonPushedFcn = createCallbackFcn(app, @resetButtonPushed, true);
            app.resetButton.BackgroundColor = [1 0 0];
            app.resetButton.FontSize = 18;
            app.resetButton.FontWeight = 'bold';
            app.resetButton.FontColor = [1 1 1];
            app.resetButton.Position = [489 4 129 57];
            app.resetButton.Text = 'RESET';

            % Create clearButton
            app.clearButton = uibutton(app.liveDisplayPanel, 'push');
            app.clearButton.ButtonPushedFcn = createCallbackFcn(app, @clearButtonPushed, true);
            app.clearButton.BackgroundColor = [0.9294 0.6941 0.1255];
            app.clearButton.FontSize = 18;
            app.clearButton.FontWeight = 'bold';
            app.clearButton.FontColor = [0 0 0];
            app.clearButton.Position = [354 4 129 57];
            app.clearButton.Text = 'CLEAR';

            % Create zeroStatusLight
            app.zeroStatusLight = uilamp(app.liveDisplayPanel);
            app.zeroStatusLight.Position = [291 12 44 43];
            app.zeroStatusLight.Color = [0.2902 0.8588 0.251];

            % Create brakeControlPanel
            app.brakeControlPanel = uipanel(app.UIFigure);
            app.brakeControlPanel.Title = 'Brake control ';
            app.brakeControlPanel.FontWeight = 'bold';
            app.brakeControlPanel.FontSize = 14;
            app.brakeControlPanel.Position = [658 12 537 93];

            % Create RequestedvoltageVLabel
            app.RequestedvoltageVLabel = uilabel(app.brakeControlPanel);
            app.RequestedvoltageVLabel.HorizontalAlignment = 'right';
            app.RequestedvoltageVLabel.Position = [12 39 123 22];
            app.RequestedvoltageVLabel.Text = 'Requested voltage [V]';

            % Create brakeVoltageRequestInput
            app.brakeVoltageRequestInput = uispinner(app.brakeControlPanel);
            app.brakeVoltageRequestInput.Step = 0.1;
            app.brakeVoltageRequestInput.ValueChangingFcn = createCallbackFcn(app, @brakeVoltageRequestInputValueChanging, true);
            app.brakeVoltageRequestInput.Limits = [0 7];
            app.brakeVoltageRequestInput.ValueChangedFcn = createCallbackFcn(app, @brakeVoltageRequestInputValueChanged, true);
            app.brakeVoltageRequestInput.Position = [150 39 100 22];

            % Create brakeVoltageSetCurrentButton
            app.brakeVoltageSetCurrentButton = uibutton(app.brakeControlPanel, 'push');
            app.brakeVoltageSetCurrentButton.ButtonPushedFcn = createCallbackFcn(app, @brakeVoltageSetCurrentButtonPushed, true);
            app.brakeVoltageSetCurrentButton.BackgroundColor = [1 0 0];
            app.brakeVoltageSetCurrentButton.FontSize = 18;
            app.brakeVoltageSetCurrentButton.FontWeight = 'bold';
            app.brakeVoltageSetCurrentButton.FontColor = [1 1 1];
            app.brakeVoltageSetCurrentButton.Position = [291 7 114 54];
            app.brakeVoltageSetCurrentButton.Text = {'APPLY'; 'BRAKE'};

            % Create brakeVoltageResetButton
            app.brakeVoltageResetButton = uibutton(app.brakeControlPanel, 'push');
            app.brakeVoltageResetButton.ButtonPushedFcn = createCallbackFcn(app, @brakeVoltageResetButtonPushed, true);
            app.brakeVoltageResetButton.BackgroundColor = [0.2314 0.6667 0.1961];
            app.brakeVoltageResetButton.FontSize = 18;
            app.brakeVoltageResetButton.FontWeight = 'bold';
            app.brakeVoltageResetButton.FontColor = [1 1 1];
            app.brakeVoltageResetButton.Position = [412 7 114 54];
            app.brakeVoltageResetButton.Text = {'RESET'; 'BRAKE'};

            % Create PresentvalueVEditFieldLabel
            app.PresentvalueVEditFieldLabel = uilabel(app.brakeControlPanel);
            app.PresentvalueVEditFieldLabel.HorizontalAlignment = 'right';
            app.PresentvalueVEditFieldLabel.Position = [12 18 123 16];
            app.PresentvalueVEditFieldLabel.Text = 'Present value [V]';

            % Create brakeVoltageCurrentDisplay
            app.brakeVoltageCurrentDisplay = uieditfield(app.brakeControlPanel, 'numeric');
            app.brakeVoltageCurrentDisplay.Editable = 'off';
            app.brakeVoltageCurrentDisplay.FontColor = [0.4902 0.4902 0.4902];
            app.brakeVoltageCurrentDisplay.Position = [150 17 100 19];

            % Create logDataPanel
            app.logDataPanel = uipanel(app.UIFigure);
            app.logDataPanel.Title = 'Data saving';
            app.logDataPanel.FontWeight = 'bold';
            app.logDataPanel.FontSize = 14;
            app.logDataPanel.Position = [1208 12 675 93];

            % Create logDataRequestButton
            app.logDataRequestButton = uibutton(app.logDataPanel, 'push');
            app.logDataRequestButton.ButtonPushedFcn = createCallbackFcn(app, @logDataRequestButtonPushed, true);
            app.logDataRequestButton.BackgroundColor = [0.2314 0.6667 0.1961];
            app.logDataRequestButton.FontSize = 18;
            app.logDataRequestButton.FontWeight = 'bold';
            app.logDataRequestButton.FontColor = [1 1 1];
            app.logDataRequestButton.Position = [410 7 111 53];
            app.logDataRequestButton.Text = {'SAVE'; 'FILE'};

            % Create logDataCancelButton
            app.logDataCancelButton = uibutton(app.logDataPanel, 'push');
            app.logDataCancelButton.ButtonPushedFcn = createCallbackFcn(app, @logDataCancelButtonPushed, true);
            app.logDataCancelButton.BackgroundColor = [1 0 0];
            app.logDataCancelButton.FontSize = 18;
            app.logDataCancelButton.FontWeight = 'bold';
            app.logDataCancelButton.FontColor = [1 1 1];
            app.logDataCancelButton.Position = [528 6 114 54];
            app.logDataCancelButton.Text = {'CANCEL'; 'SAVE'};

            % Create logDataDurationInputLabel
            app.logDataDurationInputLabel = uilabel(app.logDataPanel);
            app.logDataDurationInputLabel.HorizontalAlignment = 'right';
            app.logDataDurationInputLabel.Position = [12 37 66 22];
            app.logDataDurationInputLabel.Text = 'Duration [s]';

            % Create logDataDurationInput
            app.logDataDurationInput = uieditfield(app.logDataPanel, 'numeric');
            app.logDataDurationInput.ValueChangedFcn = createCallbackFcn(app, @logDataDurationInputValueChanged, true);
            app.logDataDurationInput.Position = [93 33 69 30];

            % Show the figure after all components are created
            app.UIFigure.Visible = 'on';
        end
    end

    % App creation and deletion
    methods (Access = public)

        % Construct app
        function app = turbineDyno_exported

            % Create UIFigure and components
            createComponents(app)

            % Register the app with App Designer
            registerApp(app, app.UIFigure)

            % Execute the startup function
            runStartupFcn(app, @startup)

            if nargout == 0
                clear app
            end
        end

        % Code that executes before app deletion
        function delete(app)

            % Delete UIFigure when app is deleted
            delete(app.UIFigure)
        end
    end
end