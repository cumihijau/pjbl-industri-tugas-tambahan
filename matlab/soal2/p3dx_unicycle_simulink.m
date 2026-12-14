%% Tahap 6 Soal 2: Pemodelan Unicycle & Pengendali Go-to-Goal di Simulink
% Membangun model Simulink (p3dx_unicycle_model.slx) secara terprogram,
% menjalankan simulasi rute 3 target, lalu membandingkan lintasannya
% terhadap rekaman CoppeliaSim (../logs/soal2/tahap2_gotogoal.csv).

clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(scriptDir));
logsDir = fullfile(projectRoot, 'logs', 'soal2');
csvPath = fullfile(logsDir, 'tahap2_gotogoal.csv');
T = readtable(csvPath, 'TextType', 'string');

x0 = T.x_m(1);
y0 = T.y_m(1);
th0 = deg2rad(T.theta_deg(1));
tEnd = T.t_s(end);

assignin('base', 'x0_p3dx', x0);
assignin('base', 'y0_p3dx', y0);
assignin('base', 'th0_p3dx', th0);
assignin('base', 'tau_v', 0.08);
assignin('base', 'tau_w', 0.10);

%% 1. Bangun model Simulink Unicycle + Pengendali Go-to-Goal
mdlName = 'p3dx_unicycle_model';
mdlPath = fullfile(scriptDir, [mdlName '.slx']);
if bdIsLoaded(mdlName)
    close_system(mdlName, 0);
end
if isfile(mdlPath)
    delete(mdlPath);
end

new_system(mdlName);
open_system(mdlName);
set_param(mdlName, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.01', ...
    'SaveFormat', 'Array', 'ReturnWorkspaceOutputs', 'on');

% Integrator pose (x, y, theta)
add_block('simulink/Continuous/Integrator', [mdlName '/Int_X'], ...
    'InitialCondition', 'x0_p3dx', 'Position', [520 60 550 90]);
add_block('simulink/Continuous/Integrator', [mdlName '/Int_Y'], ...
    'InitialCondition', 'y0_p3dx', 'Position', [520 140 550 170]);
add_block('simulink/Continuous/Integrator', [mdlName '/Int_Theta'], ...
    'InitialCondition', 'th0_p3dx', 'Position', [520 220 550 250]);

% Mux pose [x; y; theta] -> Controller
add_block('simulink/Signal Routing/Mux', [mdlName '/PoseMux'], ...
    'Inputs', '3', 'Position', [600 120 605 190]);

% Pengendali Go-to-Goal Multi-Target via MATLAB Function block (stateless + Unit Delay idx)
ctrlBlk = [mdlName '/GoToGoal_Ctrl'];
add_block('simulink/User-Defined Functions/MATLAB Function', ctrlBlk, ...
    'Position', [80 105 210 205]);
add_block('simulink/Discrete/Unit Delay', [mdlName '/TargetIdxDelay'], ...
    'InitialCondition', '1', 'SampleTime', '0.05', 'Position', [120 240 160 270]);

% Lag aktuator orde-1 untuk v dan omega
add_block('simulink/Continuous/Transfer Fcn', [mdlName '/Lag_V'], ...
    'Numerator', '[1]', 'Denominator', '[tau_v 1]', 'Position', [260 110 330 140]);
add_block('simulink/Continuous/Transfer Fcn', [mdlName '/Lag_W'], ...
    'Numerator', '[1]', 'Denominator', '[tau_w 1]', 'Position', [260 170 330 200]);

% Kinematika unicycle: dx = v*cos(theta), dy = v*sin(theta), dtheta = omega
add_block('simulink/Signal Routing/Mux', [mdlName '/KinMux'], ...
    'Inputs', '2', 'Position', [370 95 375 145]);
add_block('simulink/User-Defined Functions/Fcn', [mdlName '/Cos_V'], ...
    'Expr', 'u(1)*cos(u(2))', 'Position', [405 60 485 90]);
add_block('simulink/User-Defined Functions/Fcn', [mdlName '/Sin_V'], ...
    'Expr', 'u(1)*sin(u(2))', 'Position', [405 140 485 170]);

% Outports
add_block('simulink/Sinks/Out1', [mdlName '/Out_X'], 'Position', [650 65 680 85]);
add_block('simulink/Sinks/Out1', [mdlName '/Out_Y'], 'Position', [650 145 680 165]);
add_block('simulink/Sinks/Out1', [mdlName '/Out_Theta'], 'Position', [650 225 680 245]);

% Isi kode MATLAB Function block
rt = sfroot();
chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', ctrlBlk);
chart.Script = sprintf([ ...
    'function [v, w, idx_next] = fcn(pose, idx_in)\n' ...
    'idx = idx_in;\n' ...
    'targets = [-0.20, -1.20; 1.00, -0.20; 0.80, 1.10];\n' ...
    'x = pose(1); y = pose(2); th = pose(3);\n' ...
    'if idx > 3\n    v = 0; w = 0; idx_next = idx; return;\nend\n' ...
    'dx = targets(idx,1) - x; dy = targets(idx,2) - y;\n' ...
    'rho = hypot(dx, dy);\n' ...
    'if rho <= 0.05\n    idx = idx + 1;\n    if idx > 3\n        v = 0; w = 0; idx_next = idx; return;\n    end\n' ...
    '    dx = targets(idx,1) - x; dy = targets(idx,2) - y;\n    rho = hypot(dx, dy);\nend\n' ...
    'alpha = atan2(dy, dx) - th;\n' ...
    'alpha = atan2(sin(alpha), cos(alpha));\n' ...
    'w = max(-1.80, min(1.80, 2.40 * alpha));\n' ...
    'if abs(alpha) > deg2rad(65)\n    v = 0;\nelse\n    v = min(0.40, 0.85 * rho) * max(0, cos(alpha));\nend\n' ...
    'idx_next = idx;\n']);

add_line(mdlName, 'GoToGoal_Ctrl/1', 'Lag_V/1');
add_line(mdlName, 'GoToGoal_Ctrl/2', 'Lag_W/1');
add_line(mdlName, 'GoToGoal_Ctrl/3', 'TargetIdxDelay/1', 'autorouting', 'on');
add_line(mdlName, 'TargetIdxDelay/1', 'GoToGoal_Ctrl/2', 'autorouting', 'on');
add_line(mdlName, 'Lag_V/1', 'KinMux/1');
add_line(mdlName, 'Int_Theta/1', 'KinMux/2', 'autorouting', 'on');
add_line(mdlName, 'KinMux/1', 'Cos_V/1');
add_line(mdlName, 'KinMux/1', 'Sin_V/1');
add_line(mdlName, 'Cos_V/1', 'Int_X/1');
add_line(mdlName, 'Sin_V/1', 'Int_Y/1');
add_line(mdlName, 'Lag_W/1', 'Int_Theta/1');

add_line(mdlName, 'Int_X/1', 'PoseMux/1');
add_line(mdlName, 'Int_Y/1', 'PoseMux/2');
add_line(mdlName, 'Int_Theta/1', 'PoseMux/3');
add_line(mdlName, 'PoseMux/1', 'GoToGoal_Ctrl/1', 'autorouting', 'on');

add_line(mdlName, 'Int_X/1', 'Out_X/1');
add_line(mdlName, 'Int_Y/1', 'Out_Y/1');
add_line(mdlName, 'Int_Theta/1', 'Out_Theta/1');

save_system(mdlName, mdlPath);
fprintf('Model Simulink tersimpan: %s\n', mdlPath);

%% 2. Jalankan simulasi Simulink & bandingkan terhadap CoppeliaSim
simOut = sim(mdlName, 'StopTime', num2str(tEnd, '%.4f'));
tSim = simOut.tout;
xSim = simOut.yout(:, 1);
ySim = simOut.yout(:, 2);

xSimInterp = interp1(tSim, xSim, T.t_s, 'linear', 'extrap');
ySimInterp = interp1(tSim, ySim, T.t_s, 'linear', 'extrap');

posErr = hypot(xSimInterp - T.x_m, ySimInterp - T.y_m);
rmseM = sqrt(mean(posErr.^2));
maxErrM = max(posErr);

lenCopp = sum(hypot(diff(T.x_m), diff(T.y_m)));
lenSim = sum(hypot(diff(xSim), diff(ySim)));

fprintf('\n=== PERBANDINGAN UNICYCLE SIMULINK vs COPPELIASIM ===\n');
fprintf('  Panjang lintasan CoppeliaSim : %.3f m\n', lenCopp);
fprintf('  Panjang lintasan Simulink    : %.3f m (selisih %.3f m)\n', lenSim, abs(lenSim - lenCopp));
fprintf('  RMSE posisi lintasan         : %.4f m (%.1f mm)\n', rmseM, rmseM * 1000);
fprintf('  Galat posisi maksimum        : %.4f m (%.1f mm)\n', maxErrM, maxErrM * 1000);

compTbl = table(lenCopp, lenSim, abs(lenSim - lenCopp), rmseM, maxErrM, ...
    'VariableNames', {'panjang_coppelia_m', 'panjang_simulink_m', 'selisih_panjang_m', 'rmse_posisi_m', 'max_galat_m'});
outCsv = fullfile(logsDir, 'tahap6_simulink_comparison.csv');
writetable(compTbl, outCsv);

fig = figure('Visible', 'off', 'Position', [80 80 1080 460], 'Color', 'w');
subplot(1, 2, 1);
plot(T.x_m, T.y_m, 'b-', 'LineWidth', 1.8); hold on;
plot(xSim, ySim, 'r--', 'LineWidth', 1.8);
targets = [-0.20 -1.20; 1.00 -0.20; 0.80 1.10];
plot(targets(:, 1), targets(:, 2), 'ko', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
axis equal; xlim([-2.1 2.1]); ylim([-2.1 2.1]); grid on;
xlabel('X Dunia (m)'); ylabel('Y Dunia (m)');
title('Lintasan Unicycle: Simulink vs CoppeliaSim');
legend('CoppeliaSim (P3DX)', 'Simulink (Unicycle)', 'Target 1-3', 'Location', 'northwest');

subplot(1, 2, 2);
plot(T.t_s, posErr * 1000, 'm-', 'LineWidth', 1.5);
grid on;
xlabel('Waktu Simulasi (s)'); ylabel('Selisih Posisi (mm)');
title(sprintf('Selisih Lintasan Simulink vs CoppeliaSim (RMSE: %.1f mm)', rmseM * 1000));

outPng = fullfile(logsDir, 'tahap6_simulink_vs_coppelia.png');
exportgraphics(fig, outPng, 'Resolution', 150);
close(fig);
fprintf('Grafik tersimpan: %s\n', outPng);

close_system(mdlName, 0);
