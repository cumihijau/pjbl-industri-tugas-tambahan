%% Generate Grafik Kehalusan Sendi & Perbandingan KPI (Soal 1)
% Menghasilkan:
%   1) ../logs/grafik_kehalusan_sendi.png
%   2) ../logs/grafik_kpi_perbandingan.png

clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(scriptDir);
logsDir = fullfile(projectRoot, 'logs');

%% 1. Grafik Kehalusan Sendi (dari tahap3_trajectory_test.csv)
trajCsv = fullfile(logsDir, 'tahap3_trajectory_test.csv');
T3 = readtable(trajCsv, 'TextType', 'string');
dt = 0.05;

segs = unique(T3.segmen, 'stable');
tAll = [];
q1CmdAll = []; q2CmdAll = []; q3CmdAll = [];
q1ActAll = []; q2ActAll = []; q3ActAll = [];
qd1All = []; qd2All = []; qd3All = [];
tcpErrAll = []; lineDevAll = [];
segStarts = [];

tOffset = 0.0;
for k = 1:numel(segs)
    sub = T3(T3.segmen == segs(k), :);
    tSeg = sub.t_s + tOffset;
    segStarts(end+1) = tOffset; %#ok<SAGROW>

    q1c = sub.q1_cmd; q2c = sub.q2_cmd; q3c = sub.q3_cmd;
    q1a = sub.q1_act; q2a = sub.q2_act; q3a = sub.q3_act;

    % Hitung kecepatan sendi di dalam tiap segmen (turunan tengah / gradient)
    qd1 = gradient(q1a, dt);
    qd2 = gradient(q2a, dt);
    qd3 = gradient(q3a, dt);

    tAll = [tAll; tSeg; NaN]; %#ok<AGROW>
    q1CmdAll = [q1CmdAll; q1c; NaN]; %#ok<AGROW>
    q2CmdAll = [q2CmdAll; q2c; NaN]; %#ok<AGROW>
    q3CmdAll = [q3CmdAll; q3c; NaN]; %#ok<AGROW>
    q1ActAll = [q1ActAll; q1a; NaN]; %#ok<AGROW>
    q2ActAll = [q2ActAll; q2a; NaN]; %#ok<AGROW>
    q3ActAll = [q3ActAll; q3a; NaN]; %#ok<AGROW>
    qd1All = [qd1All; qd1; NaN]; %#ok<AGROW>
    qd2All = [qd2All; qd2; NaN]; %#ok<AGROW>
    qd3All = [qd3All; qd3; NaN]; %#ok<AGROW>
    tcpErrAll = [tcpErrAll; sub.tcp_err_mm; NaN]; %#ok<AGROW>
    lineDevAll = [lineDevAll; sub.line_dev_mm; NaN]; %#ok<AGROW>

    tOffset = tSeg(end) + 0.15; % jeda 3 step settle antar segmen
end

fig1 = figure('Visible', 'off', 'Position', [80 80 1100 840], 'Color', 'w');

subplot(3, 1, 1);
plot(tAll, q1ActAll, 'b-', 'LineWidth', 1.6); hold on;
plot(tAll, q2ActAll, 'r-', 'LineWidth', 1.6);
plot(tAll, q3ActAll, 'g-', 'LineWidth', 1.6);
plot(tAll, q1CmdAll, 'b--', 'LineWidth', 1.0);
plot(tAll, q2CmdAll, 'r--', 'LineWidth', 1.0);
plot(tAll, q3CmdAll, 'g--', 'LineWidth', 1.0);
grid on;
title('Profil Sudut Sendi Dobot (MoveJ & MoveL: Aktual vs Perintah)', 'Interpreter', 'none');
ylabel('Sudut Sendi (deg)');
legend('q1 aktual', 'q2 aktual', 'q3 aktual', 'q1 perintah', 'q2 perintah', 'q3 perintah', ...
    'Location', 'eastoutside');

subplot(3, 1, 2);
plot(tAll, qd1All, 'b-', 'LineWidth', 1.5); hold on;
plot(tAll, qd2All, 'r-', 'LineWidth', 1.5);
plot(tAll, qd3All, 'g-', 'LineWidth', 1.5);
yline(22.0, 'k--', 'Batas Scene +22 deg/s', 'LabelHorizontalAlignment', 'left');
yline(-22.0, 'k--', 'Batas Scene -22 deg/s', 'LabelHorizontalAlignment', 'left');
ylim([-26 26]);
grid on;
title('Kecepatan Sendi (Kehalusan Gerak Quintic Tanpa Saturasi/Hentakan)', 'Interpreter', 'none');
ylabel('Kecepatan (deg/s)');
legend('dq1/dt', 'dq2/dt', 'dq3/dt', 'Location', 'eastoutside');

subplot(3, 1, 3);
plot(tAll, tcpErrAll, 'm-', 'LineWidth', 1.5); hold on;
plot(tAll, lineDevAll, 'c-', 'LineWidth', 1.5);
yline(1.0, 'r--', 'Batas Galat FK 1.0 mm', 'LabelHorizontalAlignment', 'left');
grid on;
title('Galat Pelacakan TCP dan Deviasi Garis Lurus MoveL', 'Interpreter', 'none');
xlabel('Waktu Simulasi Kumulatif (s)');
ylabel('Galat (mm)');
legend('Galat TCP vs FK perintah', 'Deviasi garis lurus MoveL', 'Location', 'eastoutside');

outPng1 = fullfile(logsDir, 'grafik_kehalusan_sendi.png');
exportgraphics(fig1, outPng1, 'Resolution', 150);
close(fig1);
fprintf('Grafik kehalusan sendi tersimpan: %s\n', outPng1);

%% 2. Grafik Perbandingan KPI (Baseline Tahap 6 vs Optimasi Tahap 7)
T6 = readtable(fullfile(logsDir, 'tahap6_baseline_30siklus.csv'), 'TextType', 'string');
T7 = readtable(fullfile(logsDir, 'tahap7_optimized_30siklus.csv'), 'TextType', 'string');
TO = readtable(fullfile(logsDir, 'tahap7_order_comparison.csv'), 'TextType', 'string');

blocks = ["/Balok1", "/Balok2", "/Balok3"];
tBase = zeros(1, 3);
tOpt = zeros(1, 3);
for i = 1:3
    tBase(i) = mean(T6.waktu_siklus_s(T6.balok == blocks(i)));
    tOpt(i) = mean(T7.waktu_siklus_s(T7.balok == blocks(i)));
end
avgBase = mean(T6.waktu_siklus_s);
avgOpt = mean(T7.waktu_siklus_s);
speedupPct = 100.0 * (avgBase - avgOpt) / avgBase;

fig2 = figure('Visible', 'off', 'Position', [80 80 1120 760], 'Color', 'w');

% Subplot 1: Waktu siklus per balok & rata-rata
subplot(2, 2, 1);
barData = [tBase(1) tOpt(1); tBase(2) tOpt(2); tBase(3) tOpt(3); avgBase avgOpt];
b = bar(barData);
b(1).FaceColor = [0.35 0.55 0.80];
b(2).FaceColor = [0.20 0.70 0.45];
set(gca, 'XTickLabel', {'Balok1', 'Balok2', 'Balok3', 'Rata-rata'});
ylim([0 55]);
grid on;
ylabel('Waktu Siklus (s)');
title(sprintf('Waktu Siklus: Baseline %.2fs vs Optimasi %.2fs (-%.1f%%)', avgBase, avgOpt, speedupPct));
legend('Baseline (Tahap 6)', 'Optimasi (Tahap 7)', 'Location', 'northeast');
for k = 1:numel(b)
    xt = b(k).XEndPoints;
    yt = b(k).YEndPoints;
    text(xt, yt + 1.0, compose('%.1f', yt), 'HorizontalAlignment', 'center', 'FontSize', 8);
end

% Subplot 2: Galat posisi balok di konveyor (30 siklus)
subplot(2, 2, 2);
plot(T6.siklus_global, T6.galat_balok_mm, 'o-', 'Color', [0.35 0.55 0.80], 'LineWidth', 1.2, 'MarkerSize', 4); hold on;
plot(T7.siklus_global, T7.galat_balok_mm, 's-', 'Color', [0.20 0.70 0.45], 'LineWidth', 1.2, 'MarkerSize', 4);
yline(5.0, 'r--', 'Batas Target <= 5.0 mm', 'LineWidth', 1.4, 'LabelHorizontalAlignment', 'left');
ylim([0 5.6]);
grid on;
xlabel('Siklus ke-');
ylabel('Galat Posisi Balok (mm)');
title(sprintf('Galat Posisi di Konveyor (Maks Baseline %.2f mm | Optimasi %.2f mm)', ...
    max(T6.galat_balok_mm), max(T7.galat_balok_mm)));
legend('Baseline (rata2 0.44 mm)', 'Optimasi (rata2 0.66 mm)', 'Location', 'east');

% Subplot 3: Waktu siklus per siklus global (1..30)
subplot(2, 2, 3);
plot(T6.siklus_global, T6.waktu_siklus_s, 'o-', 'Color', [0.35 0.55 0.80], 'LineWidth', 1.2, 'MarkerSize', 4); hold on;
plot(T7.siklus_global, T7.waktu_siklus_s, 's-', 'Color', [0.20 0.70 0.45], 'LineWidth', 1.2, 'MarkerSize', 4);
ylim([20 52]);
grid on;
xlabel('Siklus ke-');
ylabel('Waktu Siklus (s)');
title('Konsistensi Waktu Siklus Selama 30 Siklus (10 Putaran)');
legend('Baseline (Tahap 6)', 'Optimasi (Tahap 7)', 'Location', 'northeast');

% Subplot 4: Ringkasan KPI Keberhasilan & Perbandingan Urutan Ambil
subplot(2, 2, 4);
succBase = 100.0 * mean(T6.sukses);
succOpt = 100.0 * mean(T7.sukses);
b2 = bar([succBase, succOpt], 0.45);
b2.FaceColor = 'flat';
b2.CData(1, :) = [0.35 0.55 0.80];
b2.CData(2, :) = [0.20 0.70 0.45];
hold on;
yline(95.0, 'r--', 'Target Minimal >= 95%', 'LineWidth', 1.4);
set(gca, 'XTickLabel', {'Baseline (30/30)', 'Optimasi (30/30)'});
ylim([85 104]);
grid on;
ylabel('Tingkat Keberhasilan (%)');
title('Tingkat Keberhasilan 30 Siklus & Urutan Terpilih');
text(1, succBase + 0.8, sprintf('%.1f%%', succBase), 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(2, succOpt + 0.8, sprintf('%.1f%%', succOpt), 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(1.5, 88.5, sprintf('Urutan terpilih: %s\n(%.2f s/balok vs 1-2-3: %.2f s)', ...
    TO.urutan(2), TO.rata2_s(2), TO.rata2_s(1)), ...
    'HorizontalAlignment', 'center', 'BackgroundColor', [0.97 0.97 0.97], 'EdgeColor', [0.7 0.7 0.7], 'FontSize', 8.5);

outPng2 = fullfile(logsDir, 'grafik_kpi_perbandingan.png');
exportgraphics(fig2, outPng2, 'Resolution', 150);
close(fig2);
fprintf('Grafik KPI perbandingan tersimpan: %s\n', outPng2);
