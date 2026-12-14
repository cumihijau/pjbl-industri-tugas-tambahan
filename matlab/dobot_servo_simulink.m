%% Tahap 5: Pemodelan Servo Sendi dan Trajektori Dobot di MATLAB/Simulink
% Membangun model Simulink (dobot_servo_model.slx) berisi:
%   1) Pembangkit trajektori quintic MoveJ
%   2) Loop kendali servo sendi (P/PD + saturasi kecepatan 22 deg/s + dinamika aktuator)
% Lalu menala parameter servo dan membandingkan responsnya terhadap data
% CoppeliaSim dari ../logs/tahap3_trajectory_test.csv.

clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(scriptDir);
csvPath = fullfile(projectRoot, 'logs', 'tahap3_trajectory_test.csv');
if ~isfile(csvPath)
    error('File log CoppeliaSim tidak ditemukan: %s', csvPath);
end

T = readtable(csvPath, 'TextType', 'string');
dt = 0.05;
vMaxDegS = 22.0; % Batas kecepatan sendi dari scene CoppeliaSim (motor1..3)

%% 1. Bangun model Simulink secara terprogram (tanpa toolbox robotika)
mdlName = 'dobot_servo_model';
mdlPath = fullfile(scriptDir, [mdlName '.slx']);
if bdIsLoaded(mdlName)
    close_system(mdlName, 0);
end
if isfile(mdlPath)
    delete(mdlPath);
end

new_system(mdlName);
open_system(mdlName);
set_param(mdlName, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.005', ...
    'SaveFormat', 'Array', 'ReturnWorkspaceOutputs', 'on');

% --- Bagian A: Pembangkit Trajektori Quintic (Sub-model analitik) ---
add_block('simulink/Sources/Clock', [mdlName '/Clock'], 'Position', [40 40 70 70]);
add_block('simulink/Math Operations/Gain', [mdlName '/InvDuration'], ...
    'Gain', '1/T_quintic', 'Position', [110 40 160 70]);
add_block('simulink/Discontinuities/Saturation', [mdlName '/TauClamp'], ...
    'LowerLimit', '0', 'UpperLimit', '1', 'Position', [200 40 230 70]);
add_block('simulink/User-Defined Functions/Fcn', [mdlName '/QuinticPoly'], ...
    'Expr', '10*u^3 - 15*u^4 + 6*u^5', 'Position', [270 35 420 75]);
add_block('simulink/Math Operations/Gain', [mdlName '/ScaleDeltaQ'], ...
    'Gain', 'dq_quintic', 'Position', [460 40 520 70]);
add_block('simulink/Sources/Constant', [mdlName '/QStart'], ...
    'Value', 'q0_quintic', 'Position', [460 100 510 130]);
add_block('simulink/Math Operations/Sum', [mdlName '/QuinticSum'], ...
    'Inputs', '++', 'Position', [560 45 585 85]);
add_block('simulink/Sinks/Out1', [mdlName '/Out_QuinticRef'], 'Position', [640 55 670 75]);

add_line(mdlName, 'Clock/1', 'InvDuration/1');
add_line(mdlName, 'InvDuration/1', 'TauClamp/1');
add_line(mdlName, 'TauClamp/1', 'QuinticPoly/1');
add_line(mdlName, 'QuinticPoly/1', 'ScaleDeltaQ/1');
add_line(mdlName, 'ScaleDeltaQ/1', 'QuinticSum/1');
add_line(mdlName, 'QStart/1', 'QuinticSum/2');
add_line(mdlName, 'QuinticSum/1', 'Out_QuinticRef/1');

% --- Bagian B: Loop Servo Sendi Tertutup ---
% Input referensi q_cmd(t) dari CoppeliaSim (From Workspace: refSignal)
add_block('simulink/Sources/From Workspace', [mdlName '/Cmd_In'], ...
    'VariableName', 'refSignal', 'Interpolate', 'on', 'Position', [40 210 120 240]);
add_block('simulink/Math Operations/Sum', [mdlName '/ErrSum'], ...
    'Inputs', '+-', 'Position', [170 215 195 255]);
add_block('simulink/Math Operations/Gain', [mdlName '/KpGain'], ...
    'Gain', 'Kp_servo', 'Position', [240 220 300 250]);
add_block('simulink/Discontinuities/Saturation', [mdlName '/VelSat'], ...
    'LowerLimit', '-vMaxDegS', 'UpperLimit', 'vMaxDegS', 'Position', [340 220 380 250]);
add_block('simulink/Continuous/Transfer Fcn', [mdlName '/ActuatorLag'], ...
    'Numerator', '[1]', 'Denominator', '[tau_m 1]', 'Position', [420 215 500 255]);
add_block('simulink/Continuous/Integrator', [mdlName '/JointInt'], ...
    'InitialCondition', 'q_init_servo', 'Position', [540 220 570 250]);
add_block('simulink/Sinks/Out1', [mdlName '/Out_ServoPos'], 'Position', [640 225 670 245]);

add_line(mdlName, 'Cmd_In/1', 'ErrSum/1');
add_line(mdlName, 'ErrSum/1', 'KpGain/1');
add_line(mdlName, 'KpGain/1', 'VelSat/1');
add_line(mdlName, 'VelSat/1', 'ActuatorLag/1');
add_line(mdlName, 'ActuatorLag/1', 'JointInt/1');
add_line(mdlName, 'JointInt/1', 'Out_ServoPos/1');
add_line(mdlName, 'JointInt/1', 'ErrSum/2', 'autorouting', 'on');

save_system(mdlName, mdlPath);
fprintf('Model Simulink tersimpan: %s\n', mdlPath);

%% 2. Penalaan parameter servo (Kp_servo, tau_m) pada segmen MoveJ_quintic_to_B2_yaw (motor1)
segTune = T(T.segmen == "MoveJ_quintic_to_B2_yaw", :);
tTune = segTune.t_s;
qCmdTune = segTune.q1_cmd;
qActTune = segTune.q1_act;

assignin('base', 'vMaxDegS', vMaxDegS);
assignin('base', 'T_quintic', tTune(end));
assignin('base', 'q0_quintic', qCmdTune(1));
assignin('base', 'dq_quintic', qCmdTune(end) - qCmdTune(1));
assignin('base', 'q_init_servo', qActTune(1));
assignin('base', 'refSignal', [tTune, qCmdTune]);

objFun = @(params) evalServoLoss(mdlName, params, tTune, qActTune);
opts = optimset('Display', 'off', 'MaxIter', 40, 'TolX', 1e-2, 'TolFun', 1e-3);
bestParams = fminsearch(objFun, [25.0, 0.03], opts);
Kp_best = max(1.0, bestParams(1));
tau_best = max(0.002, bestParams(2));

fprintf('Hasil penalaan servo Simulink: Kp = %.3f (1/s), tau_m = %.4f s\n', Kp_best, tau_best);

%% 3. Bandingkan Simulink vs CoppeliaSim pada 4 segmen utama (MoveJ & MoveL, sendi 1..3)
assignin('base', 'Kp_servo', Kp_best);
assignin('base', 'tau_m', tau_best);

segments = ["MoveJ_quintic_to_B2_yaw", "MoveJ_quintic_to_B2_app", ...
            "MoveL_quintic_down", "MoveJ_quintic_to_Drop"];
jointNames = ["motor1", "motor2", "motor3"];

compRows = {};
fprintf('\n=== PERBANDINGAN SIMULINK vs COPPELIASIM ===\n');
plotData = struct();

for sIdx = 1:numel(segments)
    segName = segments(sIdx);
    sub = T(T.segmen == segName, :);
    tVec = sub.t_s;

    for jIdx = 1:3
        cmdCol = sprintf('q%d_cmd', jIdx);
        actCol = sprintf('q%d_act', jIdx);
        qCmd = sub.(cmdCol);
        qAct = sub.(actCol);

        assignin('base', 'T_quintic', max(tVec(end), 0.05));
        assignin('base', 'q0_quintic', qCmd(1));
        assignin('base', 'dq_quintic', qCmd(end) - qCmd(1));
        assignin('base', 'q_init_servo', qAct(1));
        assignin('base', 'refSignal', [tVec, qCmd]);

        simOut = sim(mdlName, 'StopTime', num2str(tVec(end), '%.6f'));
        tSim = simOut.tout;
        qSimFull = simOut.yout;
        qQuintic = interp1(tSim, qSimFull(:, 1), tVec, 'linear', 'extrap');
        qSim = interp1(tSim, qSimFull(:, 2), tVec, 'linear', 'extrap');

        errSimVsCopp = qSim - qAct;
        rmseDeg = sqrt(mean(errSimVsCopp.^2));
        maxErrDeg = max(abs(errSimVsCopp));
        deltaCmd = abs(qCmd(end) - qCmd(1));

        if deltaCmd > 0.5
            fprintf('  %-24s | %s | dQ=%6.2f deg | RMSE=%.4f deg | MaxErr=%.4f deg\n', ...
                segName, jointNames(jIdx), deltaCmd, rmseDeg, maxErrDeg);
        end

        compRows(end+1, :) = {char(segName), char(jointNames(jIdx)), ...
            round(deltaCmd, 3), round(rmseDeg, 5), round(maxErrDeg, 5)}; %#ok<SAGROW>

        if sIdx == 1 && jIdx == 1
            plotData.moveJ_t = tVec;
            plotData.moveJ_quintic = qQuintic;
            plotData.moveJ_cmd = qCmd;
            plotData.moveJ_copp = qAct;
            plotData.moveJ_sim = qSim;
        elseif sIdx == 3 && jIdx == 3
            plotData.moveL_t = tVec;
            plotData.moveL_cmd = qCmd;
            plotData.moveL_copp = qAct;
            plotData.moveL_sim = qSim;
        end
    end
end

%% 4. Simpan log perbandingan CSV & grafik perbandingan
outCsv = fullfile(projectRoot, 'logs', 'tahap5_simulink_comparison.csv');
compTable = cell2table(compRows, 'VariableNames', ...
    {'segmen', 'sendi', 'delta_deg', 'rmse_deg', 'max_err_deg'});
writetable(compTable, outCsv);
fprintf('Log perbandingan tersimpan: %s\n', outCsv);

fig = figure('Visible', 'off', 'Position', [100 100 1000 680]);
subplot(2, 2, 1);
plot(plotData.moveJ_t, plotData.moveJ_quintic, 'k--', 'LineWidth', 1.4); hold on;
plot(plotData.moveJ_t, plotData.moveJ_copp, 'b-', 'LineWidth', 1.8);
plot(plotData.moveJ_t, plotData.moveJ_sim, 'r:', 'LineWidth', 2.0);
grid on; title('MoveJ_quintic_to_B2_yaw (motor1)');
xlabel('Waktu (s)'); ylabel('Sudut q1 (deg)');
legend('Trajektori Quintic Simulink', 'CoppeliaSim', 'Servo Simulink', 'Location', 'best');

subplot(2, 2, 2);
plot(plotData.moveJ_t, plotData.moveJ_sim - plotData.moveJ_copp, 'm-', 'LineWidth', 1.5);
grid on; title('Galat Simulink vs CoppeliaSim (motor1)');
xlabel('Waktu (s)'); ylabel('Galat (deg)');

subplot(2, 2, 3);
plot(plotData.moveL_t, plotData.moveL_cmd, 'k--', 'LineWidth', 1.4); hold on;
plot(plotData.moveL_t, plotData.moveL_copp, 'b-', 'LineWidth', 1.8);
plot(plotData.moveL_t, plotData.moveL_sim, 'r:', 'LineWidth', 2.0);
grid on; title('MoveL_quintic_down (motor3)');
xlabel('Waktu (s)'); ylabel('Sudut q3 (deg)');
legend('Referensi MoveL', 'CoppeliaSim', 'Servo Simulink', 'Location', 'best');

subplot(2, 2, 4);
plot(plotData.moveL_t, plotData.moveL_sim - plotData.moveL_copp, 'm-', 'LineWidth', 1.5);
grid on; title('Galat Simulink vs CoppeliaSim (motor3 MoveL)');
xlabel('Waktu (s)'); ylabel('Galat (deg)');

outPng = fullfile(projectRoot, 'logs', 'tahap5_simulink_vs_coppelia.png');
exportgraphics(fig, outPng, 'Resolution', 150);
close(fig);
fprintf('Grafik tersimpan: %s\n', outPng);

close_system(mdlName, 0);

function loss = evalServoLoss(mdlName, params, tVec, qAct)
    kp = params(1);
    tau = params(2);
    if kp <= 1.0 || tau <= 0.002 || kp > 200.0 || tau > 1.0
        loss = 1e6;
        return;
    end
    assignin('base', 'Kp_servo', kp);
    assignin('base', 'tau_m', tau);
    simOut = sim(mdlName, 'StopTime', num2str(tVec(end), '%.6f'));
    qSim = interp1(simOut.tout, simOut.yout(:, 2), tVec, 'linear', 'extrap');
    loss = mean((qSim - qAct).^2);
end
