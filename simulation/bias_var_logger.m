%% Gate 4: Log EKF Roll & Pitch Output (degrees)
clear; clc;

PORT_NAME = "COM3";      % Match your Nucleo COM port
BAUD_RATE = 115200;
N_SAMPLES = 500;         % ~5 s hold after settling (use 1500 for flat baseline)
OUT_FILE  = "EKF_pitch_30deg.csv";

port = serialport(PORT_NAME, BAUD_RATE, "Timeout", 3);
configureTerminator(port, "LF");
flush(port);
cleanupObj = onCleanup(@() delete(port));

ekf_deg = zeros(N_SAMPLES, 2); % [roll_deg, pitch_deg]
count = 0;

fprintf('Logging %d EKF samples to %s...\n', N_SAMPLES, OUT_FILE); %[output:10747a21]

while count < N_SAMPLES %[output:group:8eef8634]
    rawLine = readline(port);
    if isempty(rawLine), continue; end

    lineStr = strtrim(char(rawLine));
    vals = sscanf(lineStr, 'Roll(x100): %d, Pitch(x100): %d');

    if numel(vals) == 2
        count = count + 1;
        ekf_deg(count, :) = vals' / 100.0;

        if mod(count, 100) == 0
            fprintf('  Captured %d / %d (Roll=%.2f deg, Pitch=%.2f deg)\n', ... %[output:1baad973]
                count, N_SAMPLES, ekf_deg(count, 1), ekf_deg(count, 2)); %[output:1baad973]
        end
    end
end %[output:group:8eef8634]

clear cleanupObj port;

T = array2table(ekf_deg, 'VariableNames', {'roll_deg', 'pitch_deg'});
writetable(T, OUT_FILE);

fprintf('Saved %s\n', OUT_FILE); %[output:57369755]
fprintf('Roll  mean=%.2f deg, std=%.3f deg\n', mean(ekf_deg(:,1)), std(ekf_deg(:,1))); %[output:7353ce5b]
fprintf('Pitch mean=%.2f deg, std=%.3f deg\n', mean(ekf_deg(:,2)), std(ekf_deg(:,2))); %[output:61267cbd]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:10747a21]
%   data: {"dataType":"text","outputData":{"text":"Logging 500 EKF samples to EKF_pitch_30deg.csv...\n","truncated":false}}
%---
%[output:1baad973]
%   data: {"dataType":"text","outputData":{"text":"  Captured 100 \/ 500 (Roll=-2.76 deg, Pitch=-29.82 deg)\n  Captured 200 \/ 500 (Roll=-2.73 deg, Pitch=-29.81 deg)\n  Captured 300 \/ 500 (Roll=-2.69 deg, Pitch=-29.81 deg)\n  Captured 400 \/ 500 (Roll=-2.70 deg, Pitch=-29.80 deg)\n  Captured 500 \/ 500 (Roll=-2.72 deg, Pitch=-29.79 deg)\n","truncated":false}}
%---
%[output:57369755]
%   data: {"dataType":"text","outputData":{"text":"Saved EKF_pitch_30deg.csv\n","truncated":false}}
%---
%[output:7353ce5b]
%   data: {"dataType":"text","outputData":{"text":"Roll  mean=-2.72 deg, std=0.025 deg\n","truncated":false}}
%---
%[output:61267cbd]
%   data: {"dataType":"text","outputData":{"text":"Pitch mean=-29.81 deg, std=0.011 deg\n","truncated":false}}
%---
