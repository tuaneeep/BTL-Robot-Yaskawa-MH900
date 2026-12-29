clc; clear;

% 1. Kiểm tra tại tư thế chuẩn Zero: q = [0, 0, 0, 0, 0, 0] (độ)
q_zero = [0, 0, 0, 0, 0, 0];
[JH_zero, det_zero] = calc_Jacobian_MH900(q_zero);

disp('=== MA TRAN JACOBI HINH HOC JH TAI VI TRI CHUAN (ZERO) ===');
disp(round(JH_zero, 4));
fprintf('Dinh thuc det(JH) tai vi tri chuan = %.4e\n\n', det_zero);

% 2. Kiểm tra tại một cấu hình làm việc bất kỳ kèm vận tốc khớp
q_work     = [30, -20, -45, 15, 40, -60]; % góc khớp (độ)
q_dot_work = [10,  15, -10, 20, 25,  30]; % vận tốc khớp (độ/s)

[JH_work, det_work, v_end] = calc_Jacobian_MH900(q_work, q_dot_work);

disp('=== MA TRAN JACOBI JH TAI CAU HINH LAM VIEC ===');
disp(round(JH_work, 4));
fprintf('Dinh thuc det(JH) = %.4e\n', det_work);
fprintf('Van toc dai khau cuoi  : vx = %.2f, vy = %.2f, vz = %.2f (mm/s)\n', v_end(1), v_end(2), v_end(3));
fprintf('Van toc goc khau cuoi  : wx = %.4f, wy = %.4f, wz = %.4f (rad/s)\n', v_end(4), v_end(5), v_end(6));