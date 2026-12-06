function fuzzy_loop_sim()
% Reproduce the fuzzy controller chain in plain MATLAB and close the loop
% around the identified plant. If this tracks, the logic is right and any
% problem on the bench is in the model wiring / data types.
cd('F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab');
addpath('matlab\controllers\fuzzy');
fis = readfis('matlab\controllers\fuzzy\motor_fuzzy.fis');

% plant (identified)
a = 0.97382; b = 1.65916; u0 = 0.475;
Ts = 0.01;
N = 2700;
t = (0:N-1)' * Ts;
prof = [0 0; 2 5; 7 10; 12 15; 17 20; 22 0; 27 0];
ref = interp1(prof(:,1), prof(:,2), t, 'previous', 0);
ref(isnan(ref)) = 0;

x = 0; e_prev = 0; u_acc = 0;
y = zeros(N,1); duty = zeros(N,1); acc = zeros(N,1); du_log = zeros(N,1);

for k = 1:N
    y(k) = x;
    e  = ref(k) - x;
    de = (e - e_prev) / Ts;
    du = evalfis([e de], fis);
    du_log(k) = du;
    u_acc = min(0.45, max(-0.35, u_acc + du));
    ff = 0.0166 * ref(k) + 0.463;
    u  = min(0.9, max(0.1, u_acc + ff));
    duty(k) = u; acc(k) = u_acc;
    e_prev = e;
    x = a*x + b*max(0, u - u0);
end

seg = @(lo,hi) (t>=lo & t<hi);
fprintf('simulation of the implemented fuzzy chain:\n');
for k = 1:4
    lo = 2 + 5*(k-1); hi = lo + 5;
    fprintf('  ref %2d rpm -> speed %6.2f rpm   u_acc %+0.3f   du %+0.4f\n', ...
        5*k, mean(y(seg(lo,hi))), mean(acc(seg(lo,hi))), mean(du_log(seg(lo,hi))));
end
fprintf('  peak speed %.2f rpm\n', max(y));

f = figure('Visible','off','Position',[100 100 1000 700]);
subplot(3,1,1); plot(t, ref, 'k--', t, y, 'LineWidth', 1.3); grid on;
legend('ref','speed'); ylabel('rpm'); title('Fuzzy chain closed on the identified plant');
subplot(3,1,2); plot(t, duty, 'LineWidth', 1.2); grid on; ylabel('duty');
subplot(3,1,3); plot(t, acc, 'LineWidth', 1.2); grid on; ylabel('u acc'); xlabel('t [s]');
saveas(f, 'docs\analysis\fuzzy\sim_loop.png');
fprintf('figure saved\n');
end
