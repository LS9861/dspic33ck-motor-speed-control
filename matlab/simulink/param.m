%% parameters list for the DC motor and controller
% Author: Lokendra Samba
% Matlab2018a
%% load data
% at the top of param.m
run(fullfile(fileparts(mfilename('fullpath')), '..', 'controllers', 'fuzzy', 'fuzzy_init.m'));
%% Parameters list
Ts_base = 0.001;   % fixed step size
T_sample = 0.01;   % sampel time
SysClk_s_P = 0.1;  % pulse for clock
%% Switching freq
fsw = 20e3; % switching freq
T_fsw = 1/fsw;

%% PI gains  (plant: 25 rpm per unit duty, ~0.2 s time constant)
Ts    = 0.01;   % s, same as the speed measurement
Kp    = 0.04;   % [duty / rpm]        loop gain 0.04*25 = 1.0
Ki    = 0.20;   % [duty / (rpm*s)]    ~0.3 s to remove a 10 rpm error
u_min = 0.00;
u_max = 0.90;   % PWM limit

%% over current monitoring param
mot_curr_i_Min_P = Simulink.Parameter(0.01); % Motor ideal current mA
mot_curr_i_Min_P.DataType = 'single';

mot_curr_i_Nor_P = Simulink.Parameter(0.1); % motor normal operation current
mot_curr_i_Nor_P.DataType = 'single';

mot_curr_i_flt_P = Simulink.Parameter(3); % motor short circuit current
mot_curr_i_flt_P.DataType = 'single';

mot_OC_Prot_T_P = Simulink.Parameter(0.5); % time [s] over-current protection before hard stop
mot_OC_Prot_T_P.DataType = 'single';


%% over Voltage monitoring param
mot_Volt_Min_P = Simulink.Parameter(11); % Motor ideal current mA
mot_Volt_Min_P.DataType = 'single';

mot_Volt_Nor_P = Simulink.Parameter(12); % motor normal operation current
mot_Volt_Nor_P.DataType = 'single';

mot_Volt_flt_P = Simulink.Parameter(14.5); % motor short circuit current
mot_Volt_flt_P.DataType = 'single';

mot_OV_Prot_T_P = Simulink.Parameter(0.5); % time [s] over-current protection before hard stop
mot_OV_Prot_T_P.DataType = 'single';


%% Communication check
CommChk_FltDebT_P = Simulink.Parameter(20); % seconds of communication monitoring
CommChk_FltDebT_P.DataType = 'single';

CommChk_RstT_P = Simulink.Parameter(5); % seconds of communication monitoring
CommChk_RstT_P.DataType = 'single';

% legacy name still referenced by the ModeCtrl chart in both models
CommChk_T_P = CommChk_FltDebT_P;
