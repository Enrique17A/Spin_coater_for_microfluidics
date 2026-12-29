%% plot_control.m — Resultados del lazo cerrado del spin coater (Control_spin.c)
% CSV generado con capture.py: k,t_us,step,mode,target,ref,rpm,rpm_raw,thr,integ
% mode: 0 = STOP, 1 = KICK (golpe de arranque), 2 = RUN (PI), 3 = FAULT
clear; clc; close all;
f_ctrl = 'control_01.csv';

T    = readtable(f_ctrl);
t    = double(T.t_us) * 1e-6;
tgt  = double(T.target);  ref = double(T.ref);
y    = double(T.rpm);     yraw = double(T.rpm_raw);
thr  = double(T.thr);     I = double(T.integ);
mode = double(T.mode);    stp = double(T.step);

figure('Name', 'Control de velocidad');
ax1 = subplot(3,1,1);
plot(t, tgt, 'k:', t, ref, 'k--', t, yraw, 'Color', [0.7 0.7 0.7]); hold on;
plot(t, y, 'LineWidth', 1.2); grid on;
ylabel('rpm'); legend('objetivo', 'referencia (rampa)', 'rpm cruda', 'rpm (filtrada)', 'Location', 'best');
title('Seguimiento de la receta');

ax2 = subplot(3,1,2);
plot(t, ref - y); grid on; ylabel('error [rpm]');

ax3 = subplot(3,1,3);
plot(t, thr, t, I, '--'); grid on; ylabel('throttle'); xlabel('Tiempo [s]');
legend('throttle aplicado', 'integrador I', 'Location', 'best');
linkaxes([ax1 ax2 ax3], 'x');

% --- Métricas por paso (en régimen: últimos 2 s de cada paso con la rampa ya en el objetivo) ---
fprintf('\n paso  objetivo   media    desv.est   error_med  sobreimp(%%)\n');
for s = unique(stp)'
    idx = find(stp == s & mode == 2 & abs(ref - tgt) < 1e-3);
    if numel(idx) < 50 || tgt(idx(1)) == 0, continue; end
    tail = idx(max(1, end - 199):end);                 % últimos 2 s
    r0   = tgt(idx(1));
    prev = find(stp == s - 1, 1, 'last');
    subiendo = isempty(prev) || r0 > tgt(prev);
    if subiendo, os = 100 * max(0, max(y(idx)) - r0) / r0;
    else,        os = 100 * max(0, r0 - min(y(idx))) / r0; end
    fprintf(' %3d   %7.0f  %7.1f   %7.1f    %7.1f     %6.2f\n', s, r0, mean(y(tail)), ...
            std(y(tail)), mean(y(tail)) - r0, os);
end
