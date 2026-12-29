clc; clear; close all;

% 1. Thiết lập 2 điểm làm việc A (điểm gắp) và B (điểm thả) nằm chắc chắn trong vùng làm việc MH900
% Dùng 2 cấu hình góc khớp tham chiếu hợp lệ để sinh ra ma trận tư thế đích TA, TB
qA_ref = [-30, 35, -55,  0, -70,  30]; % Tư thế cúi đầu gắp phôi bên phải
qB_ref = [ 40, 25, -45, 20, -60, -45]; % Tư thế nâng và xoay sang trái để thả phôi

TA = calc_FK_MH900(qA_ref);
TB = calc_FK_MH900(qB_ref);

disp('=== MA TRAN VI TRI & HUONG DIEM A (TA) ===');
disp(round(TA, 4));
disp('=== MA TRAN VI TRI & HUONG DIEM B (TB) ===');
disp(round(TB, 4));

% 2. Giải Động học đảo (Phần 4) để tìm các bộ nghiệm khớp tại A và B
sols_A = calc_IK_MH900(TA);
sols_B = calc_IK_MH900(TB);

if isempty(sols_A) || isempty(sols_B)
    error('Diem A hoac B nam ngoai gioi han khop cua Yaskawa MH900. Hay chon lai toa do!');
end

% Chọn nghiệm đầu tiên tại A làm cấu hình xuất phát q0
q0_deg = sols_A(1, :);

% Tại B, chọn nghiệm có tổng góc dịch chuyển nhỏ nhất so với q0 để tiết kiệm năng lượng
[~, best_idx] = min(sum(abs(sols_B - q0_deg), 2));
qf_deg = sols_B(best_idx, :);
% Tối ưu đường quay ngắn nhất cho khớp 4 và khớp 6 (giới hạn ±360 độ)
for j = [4, 6]
    diff_ang = qf_deg(j) - q0_deg(j);
    if diff_ang > 180 && (qf_deg(j) - 360) >= -360
        qf_deg(j) = qf_deg(j) - 360;
    elseif diff_ang < -180 && (qf_deg(j) + 360) <= 360
        qf_deg(j) = qf_deg(j) + 360;
    end
end

fprintf('Goc khop tai diem A (do): [%s]\n', num2str(q0_deg, '%.2f  '));
fprintf('Goc khop tai diem B (do): [%s]\n\n', num2str(qf_deg, '%.2f  '));

% 3. Tính quỹ đạo bậc 3 trong thời gian tf = 5 giây, bước lấy mẫu dt = 0.01 giây
tf = 5.0;
dt = 0.01;
[t, q, qd, qdd, coeffs] = calc_CubicTraj_MH900(q0_deg, qf_deg, tf, dt);

disp('=== MA TRAN HE SO DA THUC BAC 3 [a0, a1, a2, a3] ===');
disp(round(coeffs, 4));

% 4. Kiểm tra vận tốc cực đại từng khớp so với giới hạn Datasheet MH900
v_limits = [45, 30, 30, 36, 37, 70]; % độ/s
v_max = max(abs(qd), [], 2)';
fprintf('=== KIEM TRA GIOI HAN VAN TOC KHOP (tf = %.1f s) ===\n', tf);
for i = 1:6
    fprintf('Khop %d: V_max = %6.2f deg/s (Gioi han: %d deg/s)\n', i, v_max(i), v_limits(i));
end

% 5. Vẽ đồ thị Góc khớp, Vận tốc khớp, Gia tốc khớp và Quỹ đạo 3D đầu công cụ
joint_labels = {'Khop 1 (S)', 'Khop 2 (L)', 'Khop 3 (U)', 'Khop 4 (R)', 'Khop 5 (B)', 'Khop 6 (T)'};

figure('Name', 'Quy dao khop bac 3 - Yaskawa MH900', 'Position', [80 80 1200 720]);

subplot(3, 1, 1);
plot(t, q', 'LineWidth', 1.8); grid on;
title('Quy dao goc khop q_i(t)'); ylabel('Goc (do)');
legend(joint_labels, 'Location', 'eastoutside');

subplot(3, 1, 2);
plot(t, qd', 'LineWidth', 1.8); grid on;
title('Van toc goc khop dq_i/dt (dang Parabol)'); ylabel('Van toc (do/s)');
legend(joint_labels, 'Location', 'eastoutside');

subplot(3, 1, 3);
plot(t, qdd', 'LineWidth', 1.8); grid on;
title('Gia toc goc khop d^2q_i/dt^2 (dang tuyen tinh)'); xlabel('Thoi gian t (s)'); ylabel('Gia toc (do/s^2)');
legend(joint_labels, 'Location', 'eastoutside');

% Vẽ quỹ đạo không gian 3D của điểm tác động cuối (End-Effector)
traj_xyz = zeros(3, length(t));
for k = 1:length(t)
    [~, ~, pos_k] = calc_FK_MH900(q(:, k)');
    traj_xyz(:, k) = pos_k;
end

figure('Name', 'Quy dao 3D End-Effector', 'Position', [150 150 650 520]);
plot3(traj_xyz(1,:), traj_xyz(2,:), traj_xyz(3,:), 'b-', 'LineWidth', 2.5); hold on; grid on; axis equal;
plot3(traj_xyz(1,1), traj_xyz(2,1), traj_xyz(3,1), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot3(traj_xyz(1,end), traj_xyz(2,end), traj_xyz(3,end), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('Quy dao chuyen dong khau thao tac cuoi tu A den B');
legend('Quy dao End-Effector', 'Diem xuat phat A', 'Diem dich B');

% 6. Lưu dữ liệu quỹ đạo (đổi sang rad) ra file .mat để nạp trực tiếp vào Simscape Phần 6
q_rad   = deg2rad(q)';
qd_rad  = deg2rad(qd)';
qdd_rad = deg2rad(qdd)';
time_vec = t';
save('MH900_Trajectory_Simscape.mat', 'time_vec', 'q_rad', 'qd_rad', 'qdd_rad');
fprintf('\nDa luu file MH900_Trajectory_Simscape.mat san sang cho Phan 6!\n');