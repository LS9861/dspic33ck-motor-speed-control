function nn_loop_sim()
% Close the loop with the neural-network controller and compare to the fuzzy.
% Same plant, same profile, same chain (x0.05 gain, accumulator, feedforward).
cd('F:\All_AboutProject\DC12V_MotorControl_Microchip_Matlab\matlab\controllers\nn');

a = 0.97382; b = 1.65916; u0 = 0.475; Ts = 0.01;
N = 2700; t = (0:N-1)' * Ts;
prof = [0 0; 2 5; 7 10; 12 15; 17 20; 22 0; 27 0];
ref = interp1(prof(:,1), prof(:,2), t, 'previous', 0); ref(isnan(ref)) = 0;

y = zeros(N,1); duty = zeros(N,1); acc = zeros(N,1);
x = 0; e_prev = 0; u_acc = 0;
for k = 1:N
    y(k) = x;
    e  = ref(k) - x;
    de = (e - e_prev) / Ts;
    du = nn_ctl([e; de]);
    u_acc = min(0.45, max(-0.35, u_acc + 0.05 * du));
    u = min(0.9, max(0.1, u_acc + 0.0166 * ref(k) + 0.463));
    duty(k) = u; acc(k) = u_acc;
    e_prev = e;
    x = a*x + b*max(0, u - u0);
end

fprintf('NN controller closed on the identified plant:\n');
for s = 1:4
    lo = 2 + 5*(s-1); hi = lo + 5;
    seg = y(lo/Ts:hi/Ts);
    fprintf('  ref %2d -> mean %6.2f  osc %6.2f  u_acc %+0.3f\n', 5*s, ...
        mean(seg), max(seg)-min(seg), mean(acc(lo/Ts:hi/Ts)));
end
fprintf('  peak speed %.2f rpm\n', max(y));

f = figure('Visible','off','Position',[100 100 1000 700]);
subplot(3,1,1); plot(t, ref, 'k--', t, y, 'LineWidth', 1.3); grid on;
legend('ref','speed'); ylabel('rpm'); title('NN controller closed on the identified plant');
subplot(3,1,2); plot(t, duty, 'LineWidth', 1.2); grid on; ylabel('duty');
subplot(3,1,3); plot(t, acc, 'LineWidth', 1.2); grid on; ylabel('u acc'); xlabel('t [s]');
saveas(f, fullfile(pwd, '..', '..', '..', 'docs', 'analysis', 'nn', 'sim_loop.png'));
fprintf('figure saved\n');
end
