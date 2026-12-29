function [t, q, qd, qdd, coeffs] = calc_CubicTraj_MH900(q0_deg, qf_deg, tf, dt)
    % Nhập:
    %   q0_deg : Vector góc khớp ban đầu [q1..q6] (độ)
    %   qf_deg : Vector góc khớp mục tiêu [q1..q6] (độ)
    %   tf     : Tổng thời gian di chuyển (giây)
    %   dt     : Bước thời gian lấy mẫu (giây)
    % Xuất:
    %   t      : Vector thời gian (1 x N)
    %   q, qd, qdd : Góc (độ), vận tốc (độ/s), gia tốc (độ/s^2) kích thước (6 x N)
    %   coeffs : Ma trận hệ số [a0, a1, a2, a3] của 6 khớp (6 x 4)

    q0 = q0_deg(:);
    qf = qf_deg(:);
    t = 0:dt:tf;
    N = length(t);

    coeffs = zeros(6, 4);
    q   = zeros(6, N);
    qd  = zeros(6, N);
    qdd = zeros(6, N);

    for i = 1:6
        dq = qf(i) - q0(i);
        a0 = q0(i);
        a1 = 0;
        a2 =  3 * dq / (tf^2);
        a3 = -2 * dq / (tf^3);

        coeffs(i, :) = [a0, a1, a2, a3];

        q(i, :)   = a0 + a1*t + a2*(t.^2) + a3*(t.^3);
        qd(i, :)  = a1 + 2*a2*t + 3*a3*(t.^2);
        qdd(i, :) = 2*a2 + 6*a3*t;
    end
end