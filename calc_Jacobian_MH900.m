function [JH, det_J, v_end] = calc_Jacobian_MH900(q_deg, q_dot_deg)
    % Nhập:
    %   q_deg     : Vector góc khớp [q1..q6] (đơn vị: độ)
    %   q_dot_deg : (Tùy chọn) Vector vận tốc khớp [dq1..dq6] (đơn vị: độ/s)
    % Xuất:
    %   JH    : Ma trận Jacobi hình học 6x6 (hàng 1-3: mm/rad, hàng 4-6: không thứ nguyên)
    %   det_J : Định thức của ma trận JH (dùng kiểm tra điểm kỳ dị)
    %   v_end : Vector vận tốc khâu cuối [vx; vy; vz (mm/s); wx; wy; wz (rad/s)]

    if nargin < 2
        q_dot_deg = zeros(6, 1);
    end

    % Gọi lại hàm động học thuận Phần 2 để lấy toàn bộ ma trận trung gian
    [T06, T_all] = calc_FK_MH900(q_deg);

    % Khởi tạo mảng lưu trữ trục quay z_{i-1} và tọa độ gốc p_{i-1}
    z = zeros(3, 6);
    p = zeros(3, 6);

    % Hệ trục gốc {0}
    z(:, 1) = [0; 0; 1];
    p(:, 1) = [0; 0; 0];

    % Các hệ trục {1} đến {5} lấy từ T01 đến T05
    for i = 2:6
        z(:, i) = T_all{i-1}(1:3, 3);
        p(:, i) = T_all{i-1}(1:3, 4);
    end

    % Tọa độ mặt bích khâu thao tác cuối p6
    p6 = T06(1:3, 4);

    % Lắp ghép từng cột của ma trận Jacobi hình học JH (6x6)
    JH = zeros(6, 6);
    for i = 1:6
        JH(1:3, i) = cross(z(:, i), p6 - p(:, i)); % Thành phần vận tốc dài J_v
        JH(4:6, i) = z(:, i);                      % Thành phần vận tốc góc J_w
    end

    % Tính định thức và vận tốc khâu cuối (nếu có nhập vận tốc khớp)
    det_J = det(JH);
    q_dot_rad = deg2rad(q_dot_deg(:));
    v_end = JH * q_dot_rad;
end