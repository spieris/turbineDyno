% -------------------------------------------------------------------------
% Convert .cal files to .mat files for use with live view program
% Based on Peiran's live data acquisition code
%
% Supun Pieris
% 2026-12-15
% -------------------------------------------------------------------------

close; clear; clc;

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

save("sensorCalibrations.mat","FT40312")