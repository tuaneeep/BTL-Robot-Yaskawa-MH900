%% PHAN 6: MO PHONG DONG LUC HOC NGUOC YASKAWA MH900 TREN SIMSCAPE MULTIBODY
% Su dung mo hinh khoi chuan hoa MH900_Group8.urdf va du lieu quy dao bac 3
% MH900_Trajectory_Simscape.mat

clc; clear; close all; bdclose('all');

%% 1. Nap du lieu quy dao bac 3 tu Phan 5
if ~exist('MH900_Trajectory_Simscape.mat', 'file')
    error('Khong tim thay file MH900_Trajectory_Simscape.mat. Hay chay test_Part5_Trajectory.m truoc!');
end
load('MH900_Trajectory_Simscape.mat'); % time_vec (501x1), q_rad, qd_rad, qdd_rad (501x6)

dt = time_vec(2) - time_vec(1);
tf = time_vec(end);

% Tao 6 bien du lieu dau vao cho 6 khoi From Workspace
q_in = cell(1, 6);
for i = 1:6
    var_name = sprintf('q%d_in', i);
    assignin('base', var_name, [time_vec, q_rad(:, i)]);
    q_in{i} = var_name;
end
fprintf('Da nap du lieu quy dao: %d mau, tf = %.2f s, dt = %.4f s.\n', length(time_vec), tf, dt);

%% 2. Import mo hinh chuan MH900_Group8.urdf vao Simscape Multibody
mdl = 'MH900_Dynamics';
urdf_file = 'MH900_Group8.urdf';
if ~exist(urdf_file, 'file')
    error('Khong tim thay file %s!', urdf_file);
end

% Neu file .slx cu ton tai thi dong va xoa de tao lai sach se
if exist([mdl '.slx'], 'file')
    delete([mdl '.slx']);
end

smimport(urdf_file, 'ModelName', mdl);
if ~bdIsLoaded(mdl)
    load_system(mdl);
end
fprintf('Da import thanh cong %s -> %s.slx\n', urdf_file, mdl);

%% 3. Cau hinh 6 khoi khop (joint1 -> joint6) sang che do Inverse Dynamics
joint_names = {'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'};
tau_limits  = [50000, 50000, 40000, 14700, 14700, 4900]; % N*m (effort trong URDF)
joint_labels = {'Khop 1 (S)', 'Khop 2 (L)', 'Khop 3 (U)', 'Khop 4 (R)', 'Khop 5 (B)', 'Khop 6 (T)'};

% Chuan bi khoi Mux, Scope, To Workspace cho dau ra momen xoan
mux_blk = [mdl '/Mux_Torque'];
scope_blk = [mdl '/Scope_Torque'];
tws_blk = [mdl '/ToWorkspace_tau'];

add_block('simulink/Signal Routing/Mux', mux_blk, ...
    'Inputs', '6', 'Position', [920, 180, 930, 540]);
add_block('simulink/Sinks/Scope', scope_blk, ...
    'Position', [1010, 260, 1060, 310]);
add_block('simulink/Sinks/To Workspace', tws_blk, ...
    'VariableName', 'tau_sim', 'SaveFormat', 'Array', ...
    'SampleTime', num2str(dt), ...
    'Position', [1010, 380, 1090, 420]);

mux_ph = get_param(mux_blk, 'PortHandles');
scope_ph = get_param(scope_blk, 'PortHandles');
tws_ph = get_param(tws_blk, 'PortHandles');
add_line(mdl, mux_ph.Outport(1), scope_ph.Inport(1), 'autorouting', 'on');
add_line(mdl, mux_ph.Outport(1), tws_ph.Inport(1), 'autorouting', 'on');

for i = 1:6
    jblk = [mdl '/' joint_names{i}];
    
    % Cau hinh Inverse Dynamics:
    %   Torque = Automatically Computed
    %   Motion = Provided by Input
    %   Sensing -> Actuator Torque = on
    set_param(jblk, ...
        'TorqueActuationMode', 'ComputedTorque', ...
        'MotionActuationMode', 'InputMotion', ...
        'SenseTorqueForce', 'on');
    
    % Kiem tra cong q/t cua khoi khop
    jph = get_param(jblk, 'PortHandles');
    if length(jph.LConn) < 2 || length(jph.RConn) < 2
        error('Khop %s khong co du cong q/t (LConn=%d, RConn=%d).', ...
            joint_names{i}, length(jph.LConn), length(jph.RConn));
    end
    
    y_pos = 140 + (i - 1) * 75;
    
    % --- NHANH DAU VAO: From Workspace -> Simulink-PS Converter -> cong q (LConn2) ---
    fws_blk = sprintf('%s/q%d_FromWS', mdl, i);
    s2p_blk = sprintf('%s/SL2PS_q%d', mdl, i);
    
    add_block('simulink/Sources/From Workspace', fws_blk, ...
        'VariableName', q_in{i}, ...
        'Interpolate', 'on', ...
        'Position', [120, y_pos, 220, y_pos + 30]);
    
    add_block('nesl_utility/Simulink-PS Converter', s2p_blk, ...
        'Unit', 'rad', ...
        'FilteringAndDerivatives', 'filter', ...
        'SimscapeFilterOrder', '2', ...
        'InputFilterTimeConstant', '0.01', ...
        'Position', [270, y_pos, 320, y_pos + 30]);
    
    fws_ph = get_param(fws_blk, 'PortHandles');
    s2p_ph = get_param(s2p_blk, 'PortHandles');
    
    add_line(mdl, fws_ph.Outport(1), s2p_ph.Inport(1), 'autorouting', 'on');
    add_line(mdl, s2p_ph.RConn(1), jph.LConn(2), 'autorouting', 'on');
    
    % --- NHANH DAU RA: cong t (RConn2) -> PS-Simulink Converter -> Mux ---
    p2s_blk = sprintf('%s/PS2SL_tau%d', mdl, i);
    add_block('nesl_utility/PS-Simulink Converter', p2s_blk, ...
        'Unit', 'N*m', ...
        'Position', [790, y_pos, 840, y_pos + 30]);
    
    p2s_ph = get_param(p2s_blk, 'PortHandles');
    add_line(mdl, jph.RConn(2), p2s_ph.LConn(1), 'autorouting', 'on');
    add_line(mdl, p2s_ph.Outport(1), mux_ph.Inport(i), 'autorouting', 'on');
end

%% 4. Cau hinh thoi gian mo phong, luu model va chay mo phong
set_param(mdl, 'StopTime', num2str(tf));
set_param(mdl, 'Solver', 'ode23t');
save_system(mdl);

fprintf('Dang chay mo phong dong luc hoc nguoc (Stop Time = %.2f s)...\n', tf);
simOut = sim(mdl, 'StopTime', num2str(tf));

% Lay bien tau_sim tu simOut hoac base workspace
if isprop(simOut, 'tau_sim') || any(strcmp(simOut.who, 'tau_sim'))
    tau_sim = simOut.get('tau_sim');
else
    tau_sim = evalin('base', 'tau_sim');
end

fprintf('Hoan thanh! Kich thuoc tau_sim: %dx%d\n\n', size(tau_sim, 1), size(tau_sim, 2));

%% 5. Kiem tra va in bang danh gia momen xoan cuc dai tung khop
fprintf('=== TONG HOP MOMEN XOAN DONG CO 6 KHOP (YASKAWA MH900) ===\n');
fprintf('%-12s | %14s | %14s | %10s\n', 'Khop', '|tau|_max (Nm)', 'Gioi han (Nm)', 'Danh gia');
fprintf('%s\n', repmat('-', 1, 58));
tau_max = max(abs(tau_sim), [], 1);
for i = 1:6
    if tau_max(i) <= tau_limits(i)
        status = 'DAT';
    else
        status = 'VUOT';
    end
    fprintf('%-12s | %14.2f | %14.0f | %10s\n', joint_labels{i}, tau_max(i), tau_limits(i), status);
end

%% 6. Ve do thi 6 subplot momen xoan theo thoi gian & luu anh
fig = figure('Name', 'Momen xoan dong luc hoc nguoc - Yaskawa MH900', ...
    'Color', 'w', 'Position', [100, 60, 1200, 780]);

t_plot = linspace(0, tf, size(tau_sim, 1))';
for i = 1:6
    subplot(3, 2, i);
    plot(t_plot, tau_sim(:, i), 'b-', 'LineWidth', 1.8); hold on; grid on;
    yline(0, 'k--', 'LineWidth', 0.8);
    title(sprintf('%s (|tau|_{max} = %.1f N\\cdotm)', joint_labels{i}, tau_max(i)), 'FontWeight', 'bold');
    xlabel('Thoi gian t (s)');
    ylabel('Momen \tau (N\cdotm)');
    xlim([0, tf]);
end
sgtitle('Momen xoan dong co 6 khop Robot Yaskawa MH900 (Phan 6 - Simscape)', ...
    'FontSize', 14, 'FontWeight', 'bold');

saveas(fig, 'MH900_Torque_Part6.png');
save('MH900_Dynamics_Results.mat', 'time_vec', 't_plot', 'q_rad', 'tau_sim', 'tau_max', 'tau_limits');
fprintf('\nDa luu anh MH900_Torque_Part6.png va du lieu MH900_Dynamics_Results.mat!\n');
