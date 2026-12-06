%% SYSID_WALKTHROUGH - identify the motor from recorded step data, step by step
%
% Run this script section by section (Ctrl+Enter on each %% block) or all at
% once (F5). Every step prints what it found and plots what it means.
%
% What it does:
%   1. load one recorded run
%   2. look at the data before fitting anything
%   3. find the dead zone
%   4. fit a first-order model (a, b) for a grid of dead zone / delay
%   5. validate the fit by free-run simulation
%   6. cross-check with the System Identification Toolbox
%
% Author: project notes. Machine: JGA25-370, 12 V, 1:275.

clear; clc; close all;

%% ===================== CONFIG - change this for another system =========
% This is the ONLY part that changes from one machine to another.
CFG.project  = 'F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab';
CFG.file     = fullfile(CFG.project, 'python', 'data', 'v1.2_modelff', 'rec_20261205_135339.csv');

CFG.in_col   = 'duty_cmd';      % column holding the input  (command)
CFG.out_col  = 'n_shaft_f';     % column holding the output (measurement)
CFG.seg_col  = 'segment';       % column marking the step number ('' if none)

CFG.Ts       = 0.01;            % sample time [s]
CFG.u0_min   = 0.30;            % dead-zone search range
CFG.u0_max   = 0.60;
CFG.u0_step  = 0.0025;
CFG.d_max    = 6;               % max delay to search [samples]
CFG.has_deadzone = true;        % false for systems that respond from zero
% =======================================================================

%% 0. Which run to use -----------------------------------------------------
% An OPEN-LOOP run: the duty is applied directly, no controller in the way.
% Pick any file from python/data/open_low/ or the open runs.
csv = CFG.file;

fprintf('File: %s\n', csv);

%% 1. Load ----------------------------------------------------------------
T = readtable(csv);
t = T.(find_time_column(T));     % time [s]
u = T.(CFG.in_col);              % input  (command)
y = T.(CFG.out_col);             % output (measurement)

Ts = CFG.Ts;
if CFG.has_deadzone == false
    CFG.u0_min = 0.0;
    CFG.u0_max = 0.0;
end
fprintf('rows: %d   duration: %.1f s   sample time: %.0f ms\n', ...
        height(T), t(end), Ts*1000);

%% 2. Look before fitting -------------------------------------------------
% Always look first. These three questions decide the model form:
%   - where does the motor start moving?   -> dead zone
%   - how fast does it settle?             -> time constant
%   - does it hold steady?                 -> repeatability / stiction

figure('Name', 'Step 2: the raw data');
subplot(2,1,1);
plot(t, u*100, 'LineWidth', 1.4); grid on;
ylabel('duty [%]'); title('Input: what we commanded');

subplot(2,1,2);
plot(t, y, 'LineWidth', 1.4); grid on;
ylabel('speed [rpm]'); xlabel('time [s]');
title('Output: how the motor answered');

fprintf('\n--- segments in this run ---\n');
segs = unique(T.(CFG.seg_col));
for k = 1:numel(segs)
    d = T(T.(CFG.seg_col) == segs(k), :);
    if height(d) < 20, continue; end
    tail = d(d.t_s >= d.t_s(end) - 1.5, :);
    intent = d.target(1);          % the duty the profile asked for
    if intent < 1.0, intent = 100*intent; end
    fprintf('  segment %d: duty %5.1f %%  ->  %6.2f rpm (last 1.5 s)\n', ...
            segs(k), intent, mean(tail.n_shaft_f));
end

%% 3. Find the dead zone --------------------------------------------------
% The dead zone is the duty below which the motor does not turn.
% Simple estimate: the lowest duty that produced a steady speed > 0.5 rpm.

steady_u = []; steady_y = [];
for k = 1:numel(segs)
    d = T(T.(CFG.seg_col) == segs(k), :);
    if height(d) < 20, continue; end
    tail = d(d.t_s >= d.t_s(end) - 1.5, :);
    steady_u(end+1) = mean(tail.duty_cmd);
    steady_y(end+1) = mean(tail.n_shaft_f);
end
moving = (steady_y > 0.5) & (steady_u > 0.3);   % ignore coast-down segments (duty 0)
if any(moving)
    u0_guess = min(steady_u(moving));
    fprintf('\ndead zone estimate: %.3f (first duty that moved: %.1f %%)\n', ...
            u0_guess, 100*u0_guess);
else
    u0_guess = 0.45;
    fprintf('\nno segment moved - using %.3f as a starting guess\n', u0_guess);
end

figure('Name', 'Step 3: steady state map');
plot(steady_u*100, steady_y, 'o-', 'LineWidth', 1.4, 'MarkerSize', 7);
grid on; xlabel('duty [%]'); ylabel('steady speed [rpm]');
title('Steady-state map: duty vs speed');

%% 4. Fit a first-order model --------------------------------------------
% Model:
%     x[k+1] = a*x[k] + b*(u[k-d] - u0)
%
% For a guessed (u0, d) this is LINEAR in a and b, so we can solve it
% with plain least squares. We simply try many (u0, d) combinations and
% keep the one with the smallest prediction error.

best = struct('err', inf);
for u0 = CFG.u0_min:CFG.u0_step:CFG.u0_max
    for d = 0:CFG.d_max
        A = []; Y = [];
        for k = 1:numel(segs)
            run = T(T.(CFG.seg_col) == segs(k), :);
            if height(run) < 30, continue; end
            uu = run.duty_cmd;  yy = run.n_shaft_f;
            ue = max(0, uu - u0);
            for i = (d+2):(numel(yy)-1)
                A = [A; yy(i), ue(i-d)];   %#ok<AGROW>
                Y = [Y; yy(i+1)];          %#ok<AGROW>
            end
        end
        if isempty(A), continue; end
        sol = A \ Y;                        % least squares -> [a; b]
        err = sqrt(mean((Y - A*sol).^2));
        if err < best.err
            best = struct('u0', u0, 'd', d, 'a', sol(1), 'b', sol(2), 'err', err);
        end
    end
end

a  = best.a;  b = best.b;  u0 = best.u0;  d = best.d;
tau = -Ts / log(a);
K   = b / (1 - a);

fprintf('\n--- identified model ---\n');
fprintf('  dead zone u0 = %.3f\n', u0);
fprintf('  delay      d = %d samples (%.0f ms)\n', d, d*Ts*1000);
fprintf('  a = %.5f    b = %.5f\n', a, b);
fprintf('  time constant tau = %.3f s\n', tau);
fprintf('  static gain  K = %.1f rpm per unit duty\n', K);
fprintf('  one-step RMSE = %.4f rpm\n', best.err);

%% 5. Validate by free-run simulation ------------------------------------
% A good one-step fit does not prove a good model. Simulate it forward
% using only the recorded input, and compare with the measurement.

ym = zeros(size(y));
ym(1) = y(1);
for k = 1:numel(y)-1
    i = k - d;
    if i >= 1
        uk = max(0, u(i) - u0);
    else
        uk = 0;
    end
    ym(k+1) = a*ym(k) + b*uk;
end

rng_y = max(y) - min(y);
fitpct = 100 * (1 - sqrt(mean((y - ym).^2)) / rng_y);
fprintf('\nfree-run fit: %.1f %%\n', fitpct);

figure('Name', 'Step 5: model vs measurement');
subplot(2,1,1);
plot(t, u*100, 'LineWidth', 1.2); grid on;
ylabel('duty [%]'); title('Input (the model sees only this)');
subplot(2,1,2);
plot(t, y, 'LineWidth', 1.8); hold on;
plot(t, ym, '--', 'LineWidth', 1.4);
grid on; legend('measured', 'model'); ylabel('speed [rpm]');
xlabel('time [s]'); title(sprintf('Validation: fit %.1f %%', fitpct));

%% 6. Cross-check with the System Identification Toolbox ------------------
% Same data, same idea, different tool. Should give a similar time
% constant and gain. (The toolbox does NOT estimate the dead zone.)

try
    ue = max(0, u - u0);        % remove the dead zone first
    data = iddata(y, ue, Ts);
    data.InputName = 'duty';
    data.OutputName = 'speed';
    sys = tfest(data, 1, 0);
    fprintf('\n--- toolbox check (tfest, 1 pole) ---\n');
    fprintf('  gain  K = %.2f rpm/duty\n', dcgain(sys));
    fprintf('  tau     = %.3f s\n', -1/real(pole(sys)));
    fprintf('  (input had the %.3f dead zone removed before fitting)\n', u0);
catch err
    fprintf('\ntfest not available: %s\n', err.message);
end

%% 7. What to do next -----------------------------------------------------
fprintf('\n--- next ---\n');
fprintf('1. Repeat with 2-3 runs and average the parameters.\n');
fprintf('2. Put (a, b, u0) into the controller / MPC.\n');
fprintf('3. Record again and compare against the model (fit should stay ~95%%).\n');

% ------------------------------------------------------------------------
function name = find_time_column(T)
% Return the first column that looks like a time vector.
names = T.Properties.VariableNames;
cand = {'t_s', 'time', 'Time', 't', 'T'};
for k = 1:numel(cand)
    if any(strcmp(names, cand{k}))
        name = cand{k};
        return
    end
end
error('no time column found - add it to CFG');
end
