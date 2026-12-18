% -------------------------------------------------------------------------
% Create a mat file containing sensor calibrations and other settings  
% Based on Peiran's live data acquisition code
%
% Supun Pieris
% 2026-12-15
% -------------------------------------------------------------------------

close; clear; clc;

%% LOAD CELL

% Note calibration file can be downloaded from the ATI website if lost using the load cell serial number

filename = "FT40312.cal"; 
doc = xmlread(filename);
axisNodes = doc.getElementsByTagName("UserAxis");
axisCount = axisNodes.getLength();
if axisCount < 6
    error("Expected six UserAxis rows in the .cal file, found %d.", axisCount);
end

matrix = zeros(6,6);
for i = 1:6
    valueText = strtrim(char(axisNodes.item(i-1).getAttribute("values")));
    row = str2double(regexp(valueText, '[\s,;]+', 'split'));
    if numel(row) ~= 6 || ~isreal(row) || any(~isfinite(row))
        error("UserAxis row %d must contain six finite numeric coefficients.", i);
    end
    matrix(i,:) = row;
end

FT40312 = matrix;

%% TORQUE SENSORS

TM308 = 1000 / 250.205; % from calibration certificate
T22   = 1;              % from product data sheet

%% ENCODERS

TM308ppr = 60;
ITD69ppr = 1024; 

save("sensorCalibrations.mat","FT40312","TM308","T22","TM308ppr", "ITD69ppr");