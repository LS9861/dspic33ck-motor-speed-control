%% parameters list for the DC motor and controller
% Auther: Lokendra Samba
% Matlab2018a
%% Parameters list
Ts_base = 0.001;   % fixed step size
T_sample = 0.01;   % sampel time
SysClk_s_P = 0.1;  % pulse for clock

%% PI gains  (plant: 25 rpm per unit duty, ~0.2 s time constant)
Ts    = 0.01;   % s, same as the speed measurement
Kp    = 0.04;   % [duty / rpm]        loop gain 0.04*25 = 1.0
Ki    = 0.20;   % [duty / (rpm*s)]    ~0.3 s to remove a 10 rpm error
u_min = 0.00;
u_max = 0.90;   % PWM limit

%% over current monitoring param
mot_curr_i_Min_P = 0.01; % Motor ideal current mA
mot_curr_i_Min_P.DataType = 'single';

mot_curr_i_Nor_P = 0.1; % motor normal operation current 
mot_curr_i_Nor_P.DataType = 'single';

mot_curr_i_flt_P = 3; % motor short circuit current 
mot_curr_i_flt_P.DataType = 'single';

mot_OC_Prot_T_P = 0.5; %  time second motor over current protection timer before hard stop
mot_OC_Prot_T_P.DataType = 'single';


%% Communication check
CommChk_T_P = 20; % second communication monitoring
CommChk_T_P.DataType = 'single';
