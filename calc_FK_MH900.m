function [T06, T_all, pos, rpy_deg] = calc_FK_MH900(q_deg)
    % Nhập: q_deg = [q1, q2, q3, q4, q5, q6] đơn vị độ (degrees)
    % Xuất: T06 (ma trận 4x4), T_all (cell chứa T01..T06), pos [X;Y;Z] (mm), rpy_deg [Roll;Pitch;Yaw] (độ)

    q = deg2rad(q_deg);

    % Kích thước hình học Yaskawa MH900 (mm)
    d1 = 1300; a1 = 500;
    a2 = 1700; a3 = 350;
    d4 = 2480; d6 = 440;

    % Bảng tham số D-H: [theta, d, a, alpha]
    DH = [
        q(1),        d1,  a1, -pi/2;
        q(2) - pi/2, 0,   a2,  0;
        q(3),        0,   a3, -pi/2;
        q(4),        d4,  0,   pi/2;
        q(5),        0,   0,  -pi/2;
        q(6),        d6,  0,   0
    ];

    T_curr = eye(4);
    T_all = cell(1, 6);

    for i = 1:6
        th = DH(i, 1);
        d  = DH(i, 2);
        a  = DH(i, 3);
        al = DH(i, 4);

        Ti = [
            cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
            sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
            0,        sin(al),          cos(al),         d;
            0,        0,                0,               1
        ];

        T_curr = T_curr * Ti;
        T_all{i} = T_curr;
    end

    T06 = T_curr;
    pos = T06(1:3, 4);

    % Tính góc Euler Z-Y-X (Yaw - Pitch - Roll) từ ma trận xoay R
    R = T06(1:3, 1:3);
    pitch = atan2(-R(3,1), sqrt(R(1,1)^2 + R(2,1)^2));
    if abs(cos(pitch)) > 1e-6
        yaw  = atan2(R(2,1)/cos(pitch), R(1,1)/cos(pitch));
        roll = atan2(R(3,2)/cos(pitch), R(3,3)/cos(pitch));
    else
        yaw  = 0;
        roll = atan2(R(1,2), R(2,2));
    end
    rpy_deg = rad2deg([roll; pitch; yaw]);
end