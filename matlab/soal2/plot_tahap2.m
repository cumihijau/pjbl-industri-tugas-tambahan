%% Grafik Lintasan 2D & Profil Kecepatan Go-to-Goal (Soal 2 Tahap 2)
clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(scriptDir));
logsDir = fullfile(projectRoot, 'logs', 'soal2');
T = readtable(fullfile(logsDir, 'tahap2_gotogoal.csv'), 'TextType', 'string');

fig = figure('Visible', 'off', 'Position', [100 100 1080 460], 'Color', 'w');

subplot(1, 2, 1);
plot(T.x_m, T.y_m, 'b-', 'LineWidth', 1.8); hold on;
plot(T.x_m(1), T.y_m(1), 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
targets = [-0.20 -1.20; 1.00 -0.20; 0.80 1.10];
plot(targets(:, 1), targets(:, 2), 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
for k = 1:3
    text(targets(k, 1) + 0.06, targets(k, 2) - 0.06, sprintf('T%d', k), 'FontWeight', 'bold', 'Color', 'r');
end
rectangle('Position', [-2.0 -2.0 4.0 4.0], 'EdgeColor', [0.4 0.4 0.4], 'LineStyle', '--');
axis equal;
xlim([-2.15 2.15]); ylim([-2.15 2.15]);
grid on;
xlabel('X Dunia (m)'); ylabel('Y Dunia (m)');
title('Lintasan 2D Go-to-Goal (Tanpa Rintangan)');
legend('Lintasan Robot', 'Start', 'Target 1-3', 'Location', 'northwest');

subplot(1, 2, 2);
yyaxis left;
plot(T.t_s, T.v_m_s, 'b-', 'LineWidth', 1.6);
ylabel('Kecepatan Linear v (m/s)');
ylim([-0.05 0.50]);

yyaxis right;
plot(T.t_s, T.omega_rad_s, 'r--', 'LineWidth', 1.5);
ylabel('Kecepatan Angular \omega (rad/s)');
ylim([-2.2 2.2]);

grid on;
xlabel('Waktu Simulasi (s)');
title('Profil Kecepatan (v, \omega) Menuju 3 Target');
legend('v (m/s)', '\omega (rad/s)', 'Location', 'northeast');

outPng = fullfile(logsDir, 'tahap2_gotogoal.png');
exportgraphics(fig, outPng, 'Resolution', 150);
close(fig);
fprintf('Grafik Tahap 2 tersimpan: %s\n', outPng);
