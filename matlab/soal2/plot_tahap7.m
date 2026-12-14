%% Grafik Perbandingan 10 Skenario: APF Murni vs Hybrid APF+Bug2 (Soal 2 Tahap 7)
clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(scriptDir));
logsDir = fullfile(projectRoot, 'logs', 'soal2');
T = readtable(fullfile(logsDir, 'tahap7_10skenario.csv'), 'TextType', 'string');

T1 = T(T.algoritma == "APF_Murni", :);
T2 = T(T.algoritma == "Hybrid_APF_Bug2", :);

fig = figure('Visible', 'off', 'Position', [80 80 1120 740], 'Color', 'w');

% Subplot 1: Tingkat Ketuntasan
subplot(2, 2, 1);
n1 = sum(T1.tuntas == "True" | T1.tuntas == "1");
n2 = sum(T2.tuntas == "True" | T2.tuntas == "1");
b = bar([n1, n2], 0.45);
b.FaceColor = 'flat';
b.CData(1, :) = [0.35 0.55 0.80];
b.CData(2, :) = [0.20 0.70 0.45];
hold on;
yline(8, 'r--', 'Target Minimal >= 8/10', 'LineWidth', 1.4);
set(gca, 'XTickLabel', {'APF Murni', 'Hybrid APF + Bug2'});
ylim([0 11]); grid on;
ylabel('Skenario Tuntas (dari 10)');
title(sprintf('Ketuntasan 10 Skenario (Tabrakan: 0 vs 0)'));
text(1, n1 + 0.4, sprintf('%d/10', n1), 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(2, n2 + 0.4, sprintf('%d/10', n2), 'HorizontalAlignment', 'center', 'FontWeight', 'bold');

% Subplot 2: Waktu Tempuh per Skenario
subplot(2, 2, 2);
b2 = bar([T1.waktu_s, T2.waktu_s]);
b2(1).FaceColor = [0.35 0.55 0.80];
b2(2).FaceColor = [0.20 0.70 0.45];
set(gca, 'XTick', 1:10, 'XTickLabel', compose('S%02d', 1:10));
grid on;
ylabel('Waktu Tempuh (s)');
title(sprintf('Waktu Tempuh: APF %.1fs vs Hybrid %.1fs', mean(T1.waktu_s), mean(T2.waktu_s)));
legend('APF Murni', 'Hybrid APF + Bug2', 'Location', 'northwest');

% Subplot 3: Panjang Lintasan per Skenario
subplot(2, 2, 3);
b3 = bar([T1.lintasan_m, T2.lintasan_m]);
b3(1).FaceColor = [0.35 0.55 0.80];
b3(2).FaceColor = [0.20 0.70 0.45];
set(gca, 'XTick', 1:10, 'XTickLabel', compose('S%02d', 1:10));
grid on;
ylabel('Panjang Lintasan (m)');
title(sprintf('Panjang Lintasan: APF %.2fm vs Hybrid %.2fm', mean(T1.lintasan_m), mean(T2.lintasan_m)));
legend('APF Murni', 'Hybrid APF + Bug2', 'Location', 'northwest');

% Subplot 4: Jarak Aman Minimum per Skenario
subplot(2, 2, 4);
b4 = bar([T1.min_clearance_m, T2.min_clearance_m]);
b4(1).FaceColor = [0.35 0.55 0.80];
b4(2).FaceColor = [0.20 0.70 0.45];
set(gca, 'XTick', 1:10, 'XTickLabel', compose('S%02d', 1:10));
grid on;
ylabel('Jarak Aman Min (m)');
title('Jarak Aman Minimum ke Rintangan (Semua 0 Tabrakan)');
legend('APF Murni', 'Hybrid APF + Bug2', 'Location', 'northeast');

outPng = fullfile(logsDir, 'tahap7_benchmark.png');
exportgraphics(fig, outPng, 'Resolution', 150);
close(fig);
fprintf('Grafik Tahap 7 tersimpan: %s\n', outPng);
