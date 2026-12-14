%% Grafik Lintasan Lolos Jalan Buntu Bentuk-U (Soal 2 Tahap 5)
clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(scriptDir));
logsDir = fullfile(projectRoot, 'logs', 'soal2');
T = readtable(fullfile(logsDir, 'tahap5_deadend.csv'), 'TextType', 'string');

fig = figure('Visible', 'off', 'Position', [80 80 1080 460], 'Color', 'w');

subplot(1, 2, 1);
rectangle('Position', [-2.0 -2.0 4.0 4.0], 'EdgeColor', 'k', 'LineWidth', 1.5); hold on;
% Gambar dinding U: U_Back(0.35,-0.50, 0.08x1.10), U_Top(-0.15,0.01, 1.00x0.08), U_Bot(-0.15,-1.01, 1.00x0.08)
rectangle('Position', [0.35-0.04, -0.50-0.55, 0.08, 1.10], 'FaceColor', [0.85 0.45 0.25], 'EdgeColor', 'k');
rectangle('Position', [-0.15-0.50, 0.01-0.04, 1.00, 0.08], 'FaceColor', [0.85 0.45 0.25], 'EdgeColor', 'k');
rectangle('Position', [-0.15-0.50, -1.01-0.04, 1.00, 0.08], 'FaceColor', [0.85 0.45 0.25], 'EdgeColor', 'k');

isAPF = (T.mode == "APF");
isWF = (T.mode == "WALL_FOLLOW");
xAPF = T.x_m; yAPF = T.y_m; xAPF(~isAPF) = NaN; yAPF(~isAPF) = NaN;
xWF = T.x_m; yWF = T.y_m; xWF(~isWF) = NaN; yWF(~isWF) = NaN;

plot(xAPF, yAPF, 'b-', 'LineWidth', 2.0);
plot(xWF, yWF, 'm-', 'LineWidth', 2.2);
plot(-1.20, -0.50, 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
plot(1.20, -0.50, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 9);
axis equal;
xlim([-2.1 2.1]); ylim([-2.1 2.1]);
grid on;
xlabel('X Dunia (m)'); ylabel('Y Dunia (m)');
title('Lintasan Lolos Jalan Buntu Bentuk-U (Hybrid APF + Bug2)');
legend('Mode APF', 'Mode WALL_FOLLOW', 'Start', 'Target', 'Location', 'northwest');

subplot(1, 2, 2);
plot(T.t_s, T.jarak_target_m, 'b-', 'LineWidth', 1.6); hold on;
plot(T.t_s, T.min_clearance_m, 'm-', 'LineWidth', 1.3);
grid on;
xlabel('Waktu Simulasi (s)');
ylabel('Jarak (m)');
title(sprintf('Jarak ke Target & Clearance (Waktu: %.2f s, Tabrakan: 0)', T.t_s(end)));
legend('Jarak ke Target', 'Jarak Aman Min', 'Location', 'northeast');

outPng = fullfile(logsDir, 'tahap5_deadend.png');
exportgraphics(fig, outPng, 'Resolution', 150);
close(fig);
fprintf('Grafik Tahap 5 tersimpan: %s\n', outPng);
