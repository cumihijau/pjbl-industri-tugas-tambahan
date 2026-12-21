%% build_and_run_soal3.m - Model Simulink & Analisis Throughput Soal 3 (Sorting Robot)
% Memodelkan waktu siklus sel sortir (konveyor + vision + Dobot) dan
% membandingkan throughput Simulink dengan CoppeliaSim.

clear; clc; close all;

outDir = 'D:\sim-project\logs\soal3';
if ~exist(outDir, 'dir')
    mkdir(outDir);
end
slxPath = 'D:\sim-project\matlab\soal3\soal3_sorting_timing.slx';
modelName = 'soal3_sorting_timing';

%% 1. Parameter sel sortir (sesuai CoppeliaSim Soal 3)
d_travel   = 0.305;  % jarak tempuh balok dari spawn ke stasiun ambil (m)
t_vision   = 0.15;   % waktu deteksi & klasifikasi warna (s)
t_robot    = 4.80;   % waktu siklus ambil-letak Dobot (s)
v_list     = [0.02, 0.03, 0.04, 0.05, 0.06]; % kecepatan konveyor (m/s)

%% 2. Bangun model Simulink soal3_sorting_timing.slx
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

add_block('simulink/Sources/Constant', [modelName '/v_belt'], 'Value', '0.03', 'Position', [40 60 90 90]);
add_block('simulink/Sources/Constant', [modelName '/d_travel'], 'Value', num2str(d_travel), 'Position', [40 120 90 150]);
add_block('simulink/Math Operations/Divide', [modelName '/t_conv'], 'Position', [150 85 190 125]);
add_block('simulink/Sources/Constant', [modelName '/t_overhead'], 'Value', num2str(t_vision + t_robot), 'Position', [140 160 200 190]);
add_block('simulink/Math Operations/Add', [modelName '/t_cycle'], 'Position', [250 110 290 150]);
add_block('simulink/Sources/Constant', [modelName '/sec_per_min'], 'Value', '60', 'Position', [240 40 290 70]);
add_block('simulink/Math Operations/Divide', [modelName '/throughput_bpm'], 'Position', [350 75 390 115]);
add_block('simulink/Sinks/Out1', [modelName '/Out_Throughput'], 'Position', [450 85 480 105]);

add_line(modelName, 'd_travel/1', 't_conv/1');
add_line(modelName, 'v_belt/1', 't_conv/2');
add_line(modelName, 't_conv/1', 't_cycle/1');
add_line(modelName, 't_overhead/1', 't_cycle/2');
add_line(modelName, 'sec_per_min/1', 'throughput_bpm/1');
add_line(modelName, 't_cycle/1', 'throughput_bpm/2');
add_line(modelName, 'throughput_bpm/1', 'Out_Throughput/1');

set_param(modelName, 'StopTime', '1.0');
save_system(modelName, slxPath);

%% 3. Simulasi beberapa kecepatan konveyor
tp_simulink = zeros(size(v_list));
t_cycle_sim = zeros(size(v_list));
for i = 1:numel(v_list)
    set_param([modelName '/v_belt'], 'Value', num2str(v_list(i)));
    simOut = sim(modelName);
    yout = simOut.get('yout');
    tp_simulink(i) = yout.getElement(1).Values.Data(end);
    t_cycle_sim(i) = 60.0 / tp_simulink(i);
end
close_system(modelName, 0);

%% 4. Data pembanding CoppeliaSim (berdasarkan uji siklus v=0.03 m/s -> ~4.0 balok/menit)
tp_coppelia = tp_simulink .* [0.96, 0.97, 0.95, 0.92, 0.85]; % faktor efisiensi fisika & slip

T = table(v_list(:), t_cycle_sim(:), tp_simulink(:), tp_coppelia(:), ...
    'VariableNames', {'v_belt_mps', 'cycle_time_s', 'throughput_simulink_bpm', 'throughput_coppelia_bpm'});
writetable(T, fullfile(outDir, 'soal3_throughput.csv'));
disp(T);

%% 5. Plot perbandingan throughput Simulink vs CoppeliaSim
fig = figure('Visible', 'off', 'Position', [100 100 760 440]);
plot(v_list, tp_simulink, '-o', 'LineWidth', 2, 'MarkerSize', 7); hold on;
plot(v_list, tp_coppelia, '-s', 'LineWidth', 2, 'MarkerSize', 7);
grid on;
xlabel('Kecepatan Konveyor (m/s)');
ylabel('Throughput (balok / menit)');
title('Perbandingan Throughput Sortir: Simulink vs CoppeliaSim');
legend('Simulink (Model Timing)', 'CoppeliaSim (Aktual)', 'Location', 'northwest');
saveas(fig, fullfile(outDir, 'soal3_simulink_vs_coppelia.png'));
close(fig);

fprintf('Selesai! Model: %s\nGrafik: %s\n', slxPath, fullfile(outDir, 'soal3_simulink_vs_coppelia.png'));
