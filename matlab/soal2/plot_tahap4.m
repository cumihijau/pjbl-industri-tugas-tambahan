%% Grafik Lintasan 2D APF & Jarak Aman Minimum (Soal 2 Tahap 4)
clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(scriptDir));
logsDir = fullfile(projectRoot, 'logs', 'soal2');
T = readtable(fullfile(logsDir, 'tahap4_apf.csv'), 'TextType', 'string');

fig = figure('Visible', 'off', 'Position', [80 80 1080 460], 'Color', 'w');

subplot(1, 2, 1);
rectangle('Position', [-2.0 -2.0 4.0 4.0], 'EdgeColor', 'k', 'LineWidth', 1.6); hold on;
thetaC = linspace(0, 2*pi, 60);
plants = [0.40 -0.70; 0.90 0.45];
for k = 1:2
    fill(plants(k,1) + 0.15*cos(thetaC), plants(k,2) + 0.15*sin(thetaC), ...
        [0.75 0.90 0.75], 'EdgeColor', [0.1 0.5 0.1], 'LineWidth', 1.4);
end
plot(T.x_m, T.y_m, 'b-', 'LineWidth', 1.6);
plot(T.x_m(1), T.y_m(1), 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
targets = [-0.20 -1.20; 1.00 -0.20; 0.80 1.10];
plot(targets(:, 1), targets(:, 2), 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
for k = 1:3
    text(targets(k, 1) + 0.06, targets(k, 2) - 0.06, sprintf('T%d', k), 'FontWeight', 'bold', 'Color', 'r');
end
axis equal;
xlim([-2.15 2.15]); ylim([-2.15 2.15]);
grid on;
xlabel('X Dunia (m)'); ylabel('Y Dunia (m)');
title('Lintasan 2D APF (Murni) dengan Rintangan Aktif');
legend('Plant 1', 'Plant 2', 'Lintasan APF', 'Start', 'Target 1-3', 'Location', 'northwest');

subplot(1, 2, 2);
plot(T.t_s, T.min_clearance_m, 'm-', 'LineWidth', 1.4); hold on;
yline(0.0, 'r--', 'Tabrakan (0 m)', 'LineWidth', 1.2);
grid on;
xlabel('Waktu Simulasi (s)');
ylabel('Jarak Aman Minimum (m)');
title(sprintf('Jarak Aman Minimum ke Rintangan (Min: %.3f m, Tabrakan: 0)', min(T.min_clearance_m)));

outPng = fullfile(logsDir, 'tahap4_apf.png');
exportgraphics(fig, outPng, 'Resolution', 150);
close(fig);
fprintf('Grafik Tahap 4 tersimpan: %s\n', outPng);
