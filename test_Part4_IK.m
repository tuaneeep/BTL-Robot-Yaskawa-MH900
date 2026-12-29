clc; clear;

% 1. Chọn một bộ góc khớp mục tiêu bất kỳ trong vùng làm việc (độ)
q_input = [35, -25, -40, 50, 60, -80];
fprintf('Bo goc khop goc ban dau (do): [%s]\n\n', num2str(q_input, '%.2f  '));

% Tính ma trận 0T6 tương ứng bằng hàm Động học thuận Phần 2
T06_target = calc_FK_MH900(q_input);
disp('=== MA TRAN 0T6 MUC TIEU DAU VAO ===');
disp(round(T06_target, 4));

% 2. Giải ngược lại bằng hàm Động học đảo Phần 4
[q_valid, q_all] = calc_IK_MH900(T06_target);

disp('=== CAC BO NGHIEM KHA THI TIM DUOC (THOA MAN GIOI HAN KHOP MH900) ===');
disp(round(q_valid, 4));

% 3. Kiểm chứng: Thay từng bộ nghiệm tìm được vào lại Động học thuận để đo sai số
fprintf('=== KIEM CHUNG SAI SO KHI THAY NGUOC LAI DONG HOC THUAN ===\n');
for i = 1:size(q_valid, 1)
    T06_check = calc_FK_MH900(q_valid(i, :));
    err_pos = norm(T06_check(1:3, 4) - T06_target(1:3, 4));
    err_rot = norm(T06_check(1:3, 1:3) - T06_target(1:3, 1:3), 'fro');
    fprintf('Nghiem %d -> Sai so vi tri = %.2e mm | Sai so huong = %.2e\n', i, err_pos, err_rot);
end