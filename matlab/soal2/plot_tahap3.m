%% Grafik Peta Titik Rintangan 16 Sonar (Soal 2 Tahap 3)
clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(scriptDir));
logsDir = fullfile(projectRoot, 'logs', 'soal2');
T = readtable(fullfile(logsDir, 'tahap3_sonar_points.csv'), 'TextType', 'string');

fig = figure('Visible', 'off', 'Position', [80 80 1120 480], 'Color', 'w');

% Panel 1: Peta Dunia (Titik Rintangan Hasil Transformasi vs Dinding & Tanaman)
subplot(1, 2, 1);
rectangle('Position', [-2.0 -2.0 4.0 4.0], 'EdgeColor', 'k', 'LineWidth', 1.8); hold on;
thetaC = linspace(0, 2*pi, 60);
plants = [-0.2 -0.3; 0.6 0.5];
for k = 1:2
    fill(plants(k,1) + 0.15*cos(thetaC), plants(k,2) + 0.15*sin(thetaC), ...
        [0.75 0.90 0.75], 'EdgeColor', [0.1 0.5 0.1], 'LineWidth', 1.4);
end
poses = unique(T(:, {'pose_nama', 'pose_x_m', 'pose_y_m', 'pose_theta_deg'}), 'rows', 'stable');
plot(poses.pose_x_m, poses.pose_y_m, 'bs', 'MarkerFaceColor', 'b', 'MarkerSize', 8);
for k = 1:height(poses)
    dx = 0.25 * cosd(poses.pose_theta_deg(k));
    dy = 0.25 * sind(poses.pose_theta_deg(k));
    quiver(poses.pose_x_m(k), poses.pose_y_m(k), dx, dy, 0, 'b', 'LineWidth', 1.5, 'MaxHeadSize', 0.6);
end
plot(T.x_world_m, T.y_world_m, 'r.', 'MarkerSize', 14);
axis equal;
xlim([-2.2 2.2]); ylim([-2.2 2.2]);
grid on;
xlabel('X Dunia (m)'); ylabel('Y Dunia (m)');
title('Peta Dunia: 16 Sonar vs Dinding & Tanaman');
legend('Tanaman 1', 'Tanaman 2', 'Pose Uji P3DX', 'Arah Hadap', 'Titik Sonar', 'Location', 'northwest');

% Panel 2: Frame Robot (Semua titik rintangan di sekitar bodi P3DX)
subplot(1, 2, 2);
rectangle('Position', [-0.2595 -0.2075 0.519 0.415], 'FaceColor', [0.95 0.85 0.85], ...
    'EdgeColor', 'r', 'LineWidth', 1.5); hold on;
plot([0 0.32], [0 0], 'r-', 'LineWidth', 1.5);
plot(T.x_robot_m, T.y_robot_m, 'bo', 'MarkerFaceColor', [0.2 0.5 0.9], 'MarkerSize', 6);
axis equal;
xlim([-1.3 1.3]); ylim([-1.3 1.3]);
grid on;
xlabel('X Frame Robot (m, +Maju)'); ylabel('Y Frame Robot (m, +Kiri)');
title('Titik Rintangan di Frame Robot (4 Pose Uji)');
legend('Arah Maju (+X)', 'Titik Rintangan Sonar', 'Location', 'northeast');

outPng = fullfile(logsDir, 'tahap3_sonar_map.png');
exportgraphics(fig, outPng, 'Resolution', 150);
close(fig);
fprintf('Grafik Tahap 3 tersimpan: %s\n', outPng);
