function fuzzy_build_and_plot()
% Build the motor fuzzy controller and export the figures for the guide.
% 2 inputs (error, error rate) -> 5 MFs each -> 25 rules -> increment of duty
cd('F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab');
out = 'docs\guides';

fis = newfis('motor_fuzzy', 'mamdani', 'min', 'max', ...
             'min', 'max', 'centroid');

% ---------------- inputs ----------------
% error: reference - measured, rpm.  Positive error = too slow.
fis = addvar(fis, 'input', 'e', [-5 5]);
fis = addmf(fis, 'input', 1, 'NB', 'trimf', [-5 -5 -2.5]);
fis = addmf(fis, 'input', 1, 'NS', 'trimf', [-5 -2.5 0]);
fis = addmf(fis, 'input', 1, 'Z',  'trimf', [-2.5 0 2.5]);
fis = addmf(fis, 'input', 1, 'PS', 'trimf', [0 2.5 5]);
fis = addmf(fis, 'input', 1, 'PB', 'trimf', [2.5 5 5]);

% error rate: change of error per second. Positive = error growing.
fis = addvar(fis, 'input', 'de', [-20 20]);
fis = addmf(fis, 'input', 2, 'NB', 'trimf', [-20 -20 -10]);
fis = addmf(fis, 'input', 2, 'NS', 'trimf', [-20 -10 0]);
fis = addmf(fis, 'input', 2, 'Z',  'trimf', [-10 0 10]);
fis = addmf(fis, 'input', 2, 'PS', 'trimf', [0 10 20]);
fis = addmf(fis, 'input', 2, 'PB', 'trimf', [10 20 20]);

% ---------------- output: change of duty ----------------
fis = addvar(fis, 'output', 'du', [-0.05 0.05]);
fis = addmf(fis, 'output', 1, 'NB', 'trimf', [-0.05 -0.05 -0.025]);
fis = addmf(fis, 'output', 1, 'NS', 'trimf', [-0.05 -0.025 0]);
fis = addmf(fis, 'output', 1, 'Z',  'trimf', [-0.025 0 0.025]);
fis = addmf(fis, 'output', 1, 'PS', 'trimf', [0 0.025 0.05]);
fis = addmf(fis, 'output', 1, 'PB', 'trimf', [0.025 0.05 0.05]);

% ---------------- rules ----------------
% rows = e (NB..PB), columns = de (NB..PB), each entry = output MF index
table = [1 1 1 2 3;      % e = NB
         1 1 2 3 4;      % e = NS
         1 2 3 4 5;      % e = Z
         2 3 4 5 5;      % e = PS
         3 4 5 5 5];     % e = PB

rules = [];
for i = 1:5
    for j = 1:5
        rules(end+1, :) = [i j table(i,j) 1 1];   %#ok<AGROW>
    end
end
fis = addrule(fis, rules);

% ---------------- figures ----------------
f1 = figure('Visible','off','Position',[100 100 1000 500]);
plotfis(fis);
title('Fuzzy controller structure: 2 inputs, 25 rules, 1 output');
saveas(f1, fullfile(out, 'fuzzy_structure.png'));

f2 = figure('Visible','off','Position',[100 100 1200 800]);
subplot(3,1,1); plotmf(fis, 'input', 1);
title('Input 1: error  e = n_{ref} - n  [rpm]');
subplot(3,1,2); plotmf(fis, 'input', 2);
title('Input 2: error rate  de  [rpm/s]');
subplot(3,1,3); plotmf(fis, 'output', 1);
title('Output: change of duty  \Deltau');
saveas(f2, fullfile(out, 'fuzzy_mfs.png'));

% 3D surface + top view
f3 = figure('Visible','off','Position',[100 100 1300 560]);
subplot(1,2,1);
gensurf(fis);
title('Control surface (3D)');
subplot(1,2,2);
[E, DE] = meshgrid(linspace(-5, 5, 41), linspace(-20, 20, 41));
DU = zeros(size(E));
for i = 1:numel(E)
    DU(i) = evalfis([E(i) DE(i)], fis);
end
contourf(E, DE, DU*100, 12, 'LineColor', 'none');
colorbar; colormap(parula);
xlabel('error e [rpm]'); ylabel('error rate de [rpm/s]');
title('duty increment [%]  (top view)');
saveas(f3, fullfile(out, 'fuzzy_surface.png'));

% ---------------- save the FIS ----------------
writefis(fis, 'motor_fuzzy');
fprintf('FIS saved as motor_fuzzy.fis\n');

% quick check of a few points
pts = [5 0; 0 0; -5 0; 2.5 10; -2.5 -10];
for k = 1:size(pts,1)
    fprintf('  e=%+5.1f de=%+5.1f -> du=%+.4f   (u would move by %.1f %%)\n', ...
        pts(k,1), pts(k,2), evalfis(pts(k,:), fis), 100*evalfis(pts(k,:), fis));
end
end
