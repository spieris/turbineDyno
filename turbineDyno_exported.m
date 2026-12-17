classdef turbineDyno_exported < matlab.apps.AppBase
    %TURBINEDYNO_EXPORTED characterize turbine rig drivetrain efficiency
    %   Supun Pieris
    %   2026-12-14
    %   
    %   
    %   V0.1 Alpha (motorcycle)

    % Properties that correspond to app components
    properties (Access = public)
        UIFigure                     matlab.ui.Figure
        LivedisplaySettings          matlab.ui.container.Panel
        resetButton                  matlab.ui.control.Button
        rezeroButton                 matlab.ui.control.Button
        zeroDurationInput            matlab.ui.control.NumericEditField
        zerodurationsEditFieldLabel  matlab.ui.control.Label
        unzeroButton                 matlab.ui.control.Button
        newzeroButton                matlab.ui.control.Button
        liveDisplayTimeWindowInput   matlab.ui.control.NumericEditField
        windowsEditFieldLabel        matlab.ui.control.Label
        liveDisplayDensityInput      matlab.ui.control.NumericEditField
        liveDisplayDensityLabel      matlab.ui.control.Label
        ProgramstatusLabel           matlab.ui.control.Label
        statusMsgBox                 matlab.ui.control.TextArea
        programLabel                 matlab.ui.control.Label
        axesLiveEfficiency           matlab.ui.control.UIAxes
        axesLiveTorques              matlab.ui.control.UIAxes
        axesLiveSpeeds               matlab.ui.control.UIAxes
        axesLiveMoments              matlab.ui.control.UIAxes
        axesLiveForces               matlab.ui.control.UIAxes
    end

    % User properties
    properties (Access = private)

        % data acquisition properties
        DAQ
        sampleRate = 1000             % [Hz]
        scansAvaiableCallbackRate = 5 % [Hz]

        % measurement channels 
        loadCellDev = "Dev1"
        loadCellCh  = 0:5
        loadCellSig = "voltage"
        
        % live plots and settings
        livePlotForce
        livePlotMoment
        plotPointDensity   = 10 % set this to 10% of sampleRate as default
        liveViewTimeWindow = 10 % [s]
        zeroMeasureTimeSec = 10 % [sec]

        % data file output
        tempFilename             
        tempFile                
        filename = 'daqdata.mat' 
        filepath = pwd

        % FIFO buffers
        timestampsFIFOBuffer  = []
        zeroDataFIFOBuffer    = []
        forcesFIFOBuffer      = []
        momentsFIFOBuffer     = []

        % zero data
        zeroData
        zeroDataPrev
        loadCellZero 
        loadCellZeroPrev

        % calibrations
        calibLoadcell = ones(6,6)

        % flags
        isReqestedNewZero = false;
        isZeroTaken       = false;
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
            
            % load cell calibration
            loadcellData = (app.calibLoadcell*rawData(:,1:6)')'; 

            % update buffer size and store raw data in buffer
            buffersize = round(app.DAQ.Rate * app.liveDisplayTimeWindowInput.Value) + 1;
            [app.timestampsFIFOBuffer,~] = storeFIFO(app, app.timestampsFIFOBuffer, buffersize, timestamps);
            [app.forcesFIFOBuffer,~]     = storeFIFO(app, app.forcesFIFOBuffer,     buffersize, loadcellData(:,1:3)) ;
            [app.momentsFIFOBuffer,~]    = storeFIFO(app, app.momentsFIFOBuffer,    buffersize, loadcellData(:,4:6)) ;
            
            % if a new zero is requested, process rawData buffer
            if app.isReqestedNewZero 
                zeroDataBufferSize = round(app.DAQ.Rate * app.zeroDurationInput.Value) + 1;
                [app.zeroDataFIFOBuffer,isZeroBufferFull] = storeFIFO(app, app.zeroDataFIFOBuffer,  zeroDataBufferSize, rawData); 
                if isZeroBufferFull
                    % voltage zeros                    
                    app.zeroData = mean(app.zeroDataFIFOBuffer,1);       
                    app.zeroDataPrev = app.zeroData;

                    % dimensional zeros                    
                    app.loadCellZero = (app.calibLoadcell*(app.zeroData(1:6)'))';
                    app.loadCellZeroPrev = app.loadCellZero;

                    % update status and reset flags
                    app.statusMsgBox.Value = "Updating zero offsets DONE";
                    app.isReqestedNewZero  = false;
                    app.isZeroTaken        = true;

                    % flush buffer
                    app.zeroDataFIFOBuffer = [];
                end
            end
            
            % update live plots      
            forcesYData  = app.forcesFIFOBuffer  - app.loadCellZero(1:3);
            momentsYData = app.momentsFIFOBuffer - app.loadCellZero(4:6);
            for index = 1:numel(app.livePlotForce)
                set(app.livePlotForce(index),  'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                               'YData', forcesYData(1:app.plotPointDensity:end,index));
                set(app.livePlotMoment(index), 'XData', app.timestampsFIFOBuffer(1:app.plotPointDensity:end), ...
                                               'YData', momentsYData(1:app.plotPointDensity:end,index));
            end
            
            % update plot limits
            timeBounds   = [app.timestampsFIFOBuffer(1), app.timestampsFIFOBuffer(end)];
            forcesAbsMax  = max(abs(forcesYData(:)));
            forcesBounds  = 1.05*[-forcesAbsMax,forcesAbsMax];
            momentsAbsMax = max(abs(momentsYData(:)));
            momentsBounds = 1.05*[-momentsAbsMax,momentsAbsMax];
            if numel(app.timestampsFIFOBuffer) > 1
                xlim(app.axesLiveForces, timeBounds)
                ylim(app.axesLiveForces, forcesBounds)
                xlim(app.axesLiveMoments, timeBounds)
                ylim(app.axesLiveMoments, momentsBounds)
            end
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

    end

    % Callbacks that handle component events
    methods (Access = private)

        % Code that executes after component creation
        function startup(app)
            app.statusMsgBox.Value = "Starting turbine dyno program"; pause(2);
            
            % update gui elements with default values
            app.statusMsgBox.Value = "Setting default values";  pause(2)
            app.zeroDurationInput.Value          = app.zeroMeasureTimeSec;
            app.liveDisplayDensityInput.Value    = app.plotPointDensity;
            app.liveDisplayTimeWindowInput.Value = app.liveViewTimeWindow;

            % initialize and configure daq object and callback functions
            app.statusMsgBox.Value = "Initializing DAQ"; pause(2)
            dq = daq("ni");
            dq.Rate = app.sampleRate;
            dq.ScansAvailableFcnCount = round(app.sampleRate./app.scansAvaiableCallbackRate);
            dq.ScansAvailableFcn = @(src,event) scansAvailableCallback(app, src, event);

            % channel definitions
            addinput(dq,app.loadCellDev,app.loadCellCh,app.loadCellSig);

            % send daq object to the app for other functions           
            app.DAQ = dq;
            
            % take zero measurement 
            startupZeroResponse = uiconfirm(app.UIFigure,"Do you want to take a zero measurement? (" + num2str(app.zeroMeasureTimeSec) + " sec)","Startup zero");
            if strcmp(startupZeroResponse,"OK")         
                app.statusMsgBox.Value = "Zero measurements STARTED (" + num2str(app.zeroMeasureTimeSec) + " sec)";
                [zeroDataStart,~,~] = read(dq,seconds(app.zeroMeasureTimeSec),"OutputFormat","Matrix");
                app.zeroData = mean(zeroDataStart,1);                
                app.statusMsgBox.Value = "Zero measurements DONE"; 
                app.isZeroTaken = true;
            else                
                app.zeroData = zeros(1,numel(dq.Channels));        
                app.statusMsgBox.Value = "Zero measurements SKIPPED"; 
                app.isZeroTaken = false;
            end
            app.zeroDataPrev = app.zeroData;
            
            % create graphical objects
            app.livePlotForce  = plot(app.axesLiveForces,nan(1,1),nan(1,3));
            legend(app.axesLiveForces,{'Fx','Fy','Fz'})
            app.livePlotMoment = plot(app.axesLiveMoments,nan(1,1),nan(1,3));
            legend(app.axesLiveMoments,{'Mx','My','Mz'})

            % load calibration files
            app.statusMsgBox.Value = "Loading calibrations..."; pause(2)
            try
                tempCalib = load(pwd+"\sensorCalibrations.mat");
                app.calibLoadcell = tempCalib.FT40312;
                app.statusMsgBox.Value = "Loading calibrations DONE"; pause(2)
            catch exception
                uialert(app.UIFigure, exception.message, 'Calibration load error');
                app.statusMsgBox.Value = "Loading calibrations FAILED."; pause(2)
            end
            
            % compute dimensional zeros
            app.loadCellZero = (app.calibLoadcell*(app.zeroData(1:6)'))';
            app.loadCellZeroPrev = app.loadCellZero;

            % start background data acquisition
            try
                start(dq,'continuous');
                app.statusMsgBox.Value = "Live data acquisition started"; 
            catch exception                    
                uialert(app.UIFigure, exception.message, 'Start error');     
                app.statusMsgBox.Value = "Live data acquisition start error";
            end
        end

        % Close request function: UIFigure
        function UIFigureCloseRequest(app, event)

            closeResponse = uiconfirm(app.UIFigure,"Do you want to close the app?","Quit program");
            
            if strcmp(closeResponse,"OK")
                app.statusMsgBox.Value = "Quitting program";
                stop(app.DAQ)
                delete(app.DAQ)
                delete(app)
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
            app.loadCellZeroPrev = app.loadCellZero;
            app.loadCellZero     = zeros(size(app.loadCellZero));

            app.statusMsgBox.Value = "Unzerod plots";
        end

        % Button pushed function: rezeroButton
        function rezeroButtonPushed(app, event)
            if app.isZeroTaken
                % voltage zeros 
                app.zeroData = app.zeroDataPrev;
    
                % dimensional zeros
                app.loadCellZero = app.loadCellZeroPrev;
    
                app.statusMsgBox.Value = "Reapplied zero to plots";
            else
                app.statusMsgBox.Value = "Take zero offset measurement first";
            end
        end

        % Button pushed function: resetButton
        function resetButtonPushed(app, event)
            % flush buffers
            app.timestampsFIFOBuffer = [];
            app.forcesFIFOBuffer     = [];
            app.momentsFIFOBuffer    = [];
            app.zeroDataFIFOBuffer   = [];
            app.isZeroTaken          = false;

            % reset zeros
            app.zeroData = zeros(1,numel(app.DAQ.Channels));
            app.zeroDataPrev = app.zeroData;
            app.loadCellZero = (app.calibLoadcell*(app.zeroData(1:6)'))';
            app.loadCellZeroPrev = app.loadCellZero;

            app.statusMsgBox.Value   = "Reset complete";
        end

        % Button pushed function: newzeroButton
        function newzeroButtonPushed(app, event)
            app.zeroDataFIFOBuffer = [];
            app.isReqestedNewZero  = true;
            app.statusMsgBox.Value = "Updating zero offsets";            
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
            app.axesLiveForces.Position = [17 529 495 402];

            % Create axesLiveMoments
            app.axesLiveMoments = uiaxes(app.UIFigure);
            title(app.axesLiveMoments, 'Moments')
            xlabel(app.axesLiveMoments, 'time [sec]')
            ylabel(app.axesLiveMoments, 'Moment [Nm]')
            zlabel(app.axesLiveMoments, 'Z')
            app.axesLiveMoments.Position = [17 102 495 402];

            % Create axesLiveSpeeds
            app.axesLiveSpeeds = uiaxes(app.UIFigure);
            title(app.axesLiveSpeeds, 'Speeds')
            xlabel(app.axesLiveSpeeds, 'time [sec]')
            ylabel(app.axesLiveSpeeds, 'Rotation speed [rpm]')
            zlabel(app.axesLiveSpeeds, 'Z')
            app.axesLiveSpeeds.Position = [527 529 495 402];

            % Create axesLiveTorques
            app.axesLiveTorques = uiaxes(app.UIFigure);
            title(app.axesLiveTorques, 'Torque')
            xlabel(app.axesLiveTorques, 'time [sec]')
            ylabel(app.axesLiveTorques, 'Torque [Nm]')
            zlabel(app.axesLiveTorques, 'Z')
            app.axesLiveTorques.Position = [527 102 495 402];

            % Create axesLiveEfficiency
            app.axesLiveEfficiency = uiaxes(app.UIFigure);
            title(app.axesLiveEfficiency, 'Drivetrain Efficiency')
            xlabel(app.axesLiveEfficiency, 'time [sec]')
            ylabel(app.axesLiveEfficiency, '\eta')
            zlabel(app.axesLiveEfficiency, 'Z')
            app.axesLiveEfficiency.Position = [1021 529 845 402];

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
            app.statusMsgBox.Position = [1223 943 643 44];

            % Create ProgramstatusLabel
            app.ProgramstatusLabel = uilabel(app.UIFigure);
            app.ProgramstatusLabel.HorizontalAlignment = 'right';
            app.ProgramstatusLabel.FontSize = 18;
            app.ProgramstatusLabel.FontColor = [0 0 0];
            app.ProgramstatusLabel.Position = [1082 964 127 23];
            app.ProgramstatusLabel.Text = 'Program status';

            % Create LivedisplaySettings
            app.LivedisplaySettings = uipanel(app.UIFigure);
            app.LivedisplaySettings.Title = 'Live display settings';
            app.LivedisplaySettings.Position = [29 6 993 93];

            % Create liveDisplayDensityLabel
            app.liveDisplayDensityLabel = uilabel(app.LivedisplaySettings);
            app.liveDisplayDensityLabel.HorizontalAlignment = 'right';
            app.liveDisplayDensityLabel.Position = [8 41 40 22];
            app.liveDisplayDensityLabel.Text = 'density';

            % Create liveDisplayDensityInput
            app.liveDisplayDensityInput = uieditfield(app.LivedisplaySettings, 'numeric');
            app.liveDisplayDensityInput.ValueChangedFcn = createCallbackFcn(app, @liveDisplayDensityInputValueChanged, true);
            app.liveDisplayDensityInput.Position = [62 38 40 28];

            % Create windowsEditFieldLabel
            app.windowsEditFieldLabel = uilabel(app.LivedisplaySettings);
            app.windowsEditFieldLabel.HorizontalAlignment = 'right';
            app.windowsEditFieldLabel.Position = [1 7 57 22];
            app.windowsEditFieldLabel.Text = 'window [s]';

            % Create liveDisplayTimeWindowInput
            app.liveDisplayTimeWindowInput = uieditfield(app.LivedisplaySettings, 'numeric');
            app.liveDisplayTimeWindowInput.ValueChangedFcn = createCallbackFcn(app, @liveDisplayTimeWindowInputValueChanged, true);
            app.liveDisplayTimeWindowInput.Position = [62 4 40 28];

            % Create newzeroButton
            app.newzeroButton = uibutton(app.LivedisplaySettings, 'push');
            app.newzeroButton.ButtonPushedFcn = createCallbackFcn(app, @newzeroButtonPushed, true);
            app.newzeroButton.BackgroundColor = [0.2863 0.8588 0.251];
            app.newzeroButton.Position = [145 4 131 28];
            app.newzeroButton.Text = 'new zero';

            % Create unzeroButton
            app.unzeroButton = uibutton(app.LivedisplaySettings, 'push');
            app.unzeroButton.ButtonPushedFcn = createCallbackFcn(app, @unzeroButtonPushed, true);
            app.unzeroButton.BackgroundColor = [0.9608 0.4667 0.1608];
            app.unzeroButton.Position = [286 4 61 28];
            app.unzeroButton.Text = 'Unzero';

            % Create zerodurationsEditFieldLabel
            app.zerodurationsEditFieldLabel = uilabel(app.LivedisplaySettings);
            app.zerodurationsEditFieldLabel.HorizontalAlignment = 'right';
            app.zerodurationsEditFieldLabel.Position = [145 41 91 22];
            app.zerodurationsEditFieldLabel.Text = 'zero duration [s]';

            % Create zeroDurationInput
            app.zeroDurationInput = uieditfield(app.LivedisplaySettings, 'numeric');
            app.zeroDurationInput.ValueChangedFcn = createCallbackFcn(app, @zeroDurationInputValueChanged, true);
            app.zeroDurationInput.Position = [243 38 33 28];

            % Create rezeroButton
            app.rezeroButton = uibutton(app.LivedisplaySettings, 'push');
            app.rezeroButton.ButtonPushedFcn = createCallbackFcn(app, @rezeroButtonPushed, true);
            app.rezeroButton.BackgroundColor = [0.9608 0.4667 0.1608];
            app.rezeroButton.Position = [286 38 61 28];
            app.rezeroButton.Text = 'Rezero';

            % Create resetButton
            app.resetButton = uibutton(app.LivedisplaySettings, 'push');
            app.resetButton.ButtonPushedFcn = createCallbackFcn(app, @resetButtonPushed, true);
            app.resetButton.BackgroundColor = [1 0 0];
            app.resetButton.FontSize = 18;
            app.resetButton.FontWeight = 'bold';
            app.resetButton.FontColor = [1 1 1];
            app.resetButton.Position = [850 6 129 57];
            app.resetButton.Text = 'RESET';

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