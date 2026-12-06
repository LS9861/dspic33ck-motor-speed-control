%% FUZZY_INIT - load the FIS into the workspace before building the model
%
% Run this once, then open ctrl_12Vmotor_Fuzzy.slx and press Build.
% The Fuzzy Logic Controller block refers to the workspace variable
% `motor_fuzzy`, so it does not need to know any file path.

here = fileparts(mfilename('fullpath'));      % folder of this script
fis_path = fullfile(here, 'motor_fuzzy.fis');

motor_fuzzy = readfis(fis_path);

fprintf('motor_fuzzy loaded from %s\n', fis_path);
fprintf('  inputs : %s\n', strjoin({motor_fuzzy.input.name}, ', '));
fprintf('  output : %s\n', motor_fuzzy.output(1).name);
fprintf('  rules  : %d\n', numel(motor_fuzzy.rule));
fprintf('\nNow build ctrl_12Vmotor_Fuzzy.slx\n');
