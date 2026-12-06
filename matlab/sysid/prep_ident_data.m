%% PREP_IDENT_DATA - put ue, y and Ts in the workspace for the ident app
%
% Run this FIRST (F5), then type  ident  in the Command Window.
%
% The System Identification App reads variables from the base workspace,
% so they must exist before the app is opened.

clear u y ue Ts T u0 csv

% ---- choose the file ---------------------------------------------------
% OPEN-LOOP data only. Closed-loop data gives a wrong model.
proj = 'F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab';
csv  = fullfile(proj, 'python', 'data', 'v1.2_modelff', 'rec_20261205_135339.csv');

% ---- dead zone ---------------------------------------------------------
% Below this duty the motor does not turn. 0.465 comes from the
% identification (see docs/guides/SYSTEM_ID_EXPLAINED.pdf).
% If you measure a new machine, put YOUR value here (set 0 if none).
u0 = 0.465;

% ---- load and prepare --------------------------------------------------
T  = readtable(csv);
u  = T.duty_cmd;          % duty actually applied  [0..1]
y  = T.n_shaft_f;         % measured speed         [rpm]
Ts = 0.01;                % sample time            [s]
ue = max(0, u - u0);      % dead zone removed  -> the app's input

% ---- sanity check ------------------------------------------------------
fprintf('Ready for the ident app:\n');
fprintf('  ue : %d samples, %.1f %% .. %.1f %% (dead zone %.3f removed)\n', ...
        numel(ue), 100*min(ue), 100*max(ue), u0);
fprintf('  y  : %.2f .. %.2f rpm\n', min(y), max(y));
fprintf('  Ts : %.3f s\n', Ts);
fprintf('\nNow type:  ident\n');
fprintf('Then:  Import data > Time domain data...\n');
fprintf('       Input = ue    Output = y    Sample time = 0.01\n');

figure('Name', 'Check the data before importing');
subplot(2,1,1);
plot(T.t_s, 100*u, 'LineWidth', 1.2); hold on;
plot(T.t_s, 100*ue, 'LineWidth', 1.2); grid on;
legend('duty (raw)', 'ue (dead zone removed)');
ylabel('duty [%]'); title('Input the app will see: ue');
subplot(2,1,2);
plot(T.t_s, y, 'LineWidth', 1.4); grid on;
ylabel('speed [rpm]'); xlabel('time [s]');
title('Output the app will see: y');
