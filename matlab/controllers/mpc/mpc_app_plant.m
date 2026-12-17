%% MPC_APP_PLANT - build the linear plant and open the MPC Designer app
%
% Run this in MATLAB (desktop) from the matlab/simulink folder:
%     run('param.m')
%     run('../controllers/mpc/mpc_app_plant.m')
%
% What it does
%   1. builds the linear model of the plant identified in docs/guides/system-id
%   2. opens MPC Designer with a default controller (Ts 0.01, Np 25, Nc 5)
%
% The plant is LINEAR. The real motor has a dead zone at 0.475 duty; that is
% handled by the feedforward (duty = 0.0166*n_ref + 0.463), so the MPC output
% u here means "extra duty above the dead zone".

a  = 0.97382;      % identified pole
b  = 1.65916;      % identified gain
Ts = 0.01;         % control period

% G(z) = 1.659 z^-2 / (1 - 0.9738 z^-1)
plant = tf([0 0 b], [1 -a], Ts, 'Variable', 'z^-1');

fprintf('plant: num=%s den=%s\n', mat2str(plant.num{1}, 4), mat2str(plant.den{1}, 4));
fprintf('  steady-state gain %.2f rpm/duty, dead zone handled by feedforward\n', ...
        dcgain(plant));
fprintf('  Ts %.3f s  ->  open MPC Designer\n', Ts);

% Opens the app with a default MPC controller (Home tab -> import more if needed)
mpcDesigner(plant);

% After the app opens, set in the app:
%   Home -> MPC Structure   : Sample time 0.01, Prediction horizon 25, Control horizon 5
%   Tune tab -> Weights     : Output weight 1, MV rate weight 0.05
%   Tune tab -> Constraints : MV 0 .. 0.45, MV rate -0.05 .. +0.05
%   Home -> Edit Scenario   : reference 0 5 10 15 20 0 over 27 s
%   Home -> Simulate        : closed-loop response
%   Home -> Export Controller: to the workspace as mpcobj
%
% See docs/guides/mpc/MPC_APP.md for the walkthrough with every dialog.
