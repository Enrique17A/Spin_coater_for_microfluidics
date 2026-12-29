%% plot_recipe.m — Closed-loop results of the spin coater (10-step recipe)
% CSV generated with capture.py: k,t_us,step,mode,target,ref,rpm,rpm_raw,thr,integ
% mode: 0 = STOP, 1 = KICK (start kick), 2 = RUN (PI), 3 = FAULT
clear; clc; close all;
f_ctrl = 'control_01.csv';

T    = readtable(f_ctrl);
t    = double(T.t_us) * 1e-6;
tgt  = double(T.target);  ref = double(T.ref);
y    = double(T.rpm);     yraw = double(T.rpm_raw);
thr  = double(T.thr);     I = double(T.integ);
mode = double(T.mode);    stp = double(T.step);

figure('Name', 'Speed control');
ax1 = subplot(3,1,1);
plot(t, tgt, 'k:', t, ref, 'k--', t, yraw, 'Color', [0.7 0.7 0.7]); hold on;
plot(t, y, 'LineWidth', 1.2); grid on;
ylabel('rpm'); legend('target', 'reference (ramp)', 'raw rpm', 'rpm (filtered)', 'Location', 'best');
title('Recipe tracking');

ax2 = subplot(3,1,2);
plot(t, ref - y); grid on; ylabel('error [rpm]');

ax3 = subplot(3,1,3);
plot(t, thr, t, I, '--'); grid on; ylabel('throttle'); xlabel('Time [s]');
legend('applied throttle', 'integrator I', 'Location', 'best');
linkaxes([ax1 ax2 ax3], 'x');

% --- Metrics per step (steady state: last 2 s of each step with the ramp at the target) ---
fprintf('\n step   target     mean     std dev    mean err   overshoot(%%)\n');
for s = unique(stp)'
    idx = find(stp == s & mode == 2 & abs(ref - tgt) < 1e-3);
    if numel(idx) < 50 || tgt(idx(1)) == 0, continue; end
    tail = idx(max(1, end - 199):end);                 % last 2 s
    r0   = tgt(idx(1));
    prev = find(stp == s - 1, 1, 'last');
    going_up = isempty(prev) || r0 > tgt(prev);
    if going_up, os = 100 * max(0, max(y(idx)) - r0) / r0;
    else,        os = 100 * max(0, r0 - min(y(idx))) / r0; end
    fprintf(' %3d   %7.0f  %7.1f   %7.1f    %7.1f     %6.2f\n', s, r0, mean(y(tail)), ...
            std(y(tail)), mean(y(tail)) - r0, os);
end
