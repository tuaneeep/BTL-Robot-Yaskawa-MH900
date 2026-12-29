function [q_valid_deg, q_all_deg] = calc_IK_MH900(T06_target)
    % Nhập: T06_target (ma trận thuần nhất 4x4 mong muốn)
    % Xuất:
    %   q_valid_deg : Các bộ nghiệm [q1..q6] (độ) thỏa mãn giới hạn khớp MH900
    %   q_all_deg   : Tất cả 8 bộ nghiệm hình học (độ) trước khi lọc giới hạn

    % Kích thước hình học Yaskawa MH900 (mm)
    d1 = 1300; a1 = 500;
    a2 = 1700; a3 = 350;
    d4 = 2480; d6 = 440;

    % Giới hạn góc khớp (độ) theo Datasheet MH900
    limits = [-165 165; -60 100; -130 35; -360 360; -120 120; -360 360];

    R = T06_target(1:3, 1:3);
    p = T06_target(1:3, 4);

    % Bước 1: Tính tọa độ tâm cổ tay cầu pw
    pw = p - d6 * R(:, 3);
    xw = pw(1); yw = pw(2); zw = pw(3);

    q_all_deg = [];
    L34 = sqrt(a3^2 + d4^2);
    phi3 = atan2(d4, a3);

    % Bước 2: Duyệt 2 nhánh của q1 (hướng thuận và quay ngược)
    q1_list = [atan2(yw, xw), atan2(-yw, -xw)];
    r_base = sqrt(xw^2 + yw^2);
    r_list = [r_base - a1, -r_base - a1];
    s = zw - d1;

    for idx1 = 1:2
        q1 = q1_list(idx1);
        r  = r_list(idx1);

        K = (r^2 + s^2 - a2^2 - a3^2 - d4^2) / (2 * a2);
        D = K / L34;

        % Kiểm tra điểm mục tiêu có nằm trong tầm với không
        if abs(D) > 1 + 1e-6
            continue;
        end
        D = max(-1, min(1, D)); % Chặn sai số làm tròn số thực

        % Duyệt 2 nhánh của q3 (khuỷu tay trên / khuỷu tay dưới)
        sq = sqrt(max(0, 1 - D^2));
        q3_list = [-phi3 + atan2(sq, D), -phi3 - atan2(sq, D)];

        for idx3 = 1:2
            q3 = q3_list(idx3);

            % Tính q2
            A = a2 + a3*cos(q3) - d4*sin(q3);
            B = a3*sin(q3) + d4*cos(q3);
            q2 = atan2(A*r - B*s, A*s + B*r);

            % Tính ma trận xoay 0R3 từ q1, q2, q3
            R01 = [cos(q1), 0, -sin(q1); sin(q1), 0, cos(q1); 0, -1, 0];
            th2 = q2 - pi/2;
            R12 = [cos(th2), -sin(th2), 0; sin(th2), cos(th2), 0; 0, 0, 1];
            R23 = [cos(q3), 0, -sin(q3); sin(q3), 0, cos(q3); 0, -1, 0];
            R03 = R01 * R12 * R23;

            % Bước 3: Tính 3R6 và giải q4, q5, q6
            R36 = R03' * R;
            r11 = R36(1,1); r13 = R36(1,3);
            r21 = R36(2,1); r23 = R36(2,3);
            r31 = R36(3,1); r32 = R36(3,2); r33 = R36(3,3);

            s5_mag = sqrt(r13^2 + r23^2);

            if s5_mag > 1e-6
                % Nhánh 1: sin(q5) > 0
                q5_a = atan2(s5_mag, r33);
                q4_a = atan2(-r23, -r13);
                q6_a = atan2(-r32, r31);

                % Nhánh 2: sin(q5) < 0
                q5_b = atan2(-s5_mag, r33);
                q4_b = atan2(r23, r13);
                q6_b = atan2(r32, -r31);

                sols = [q1, q2, q3, q4_a, q5_a, q6_a;
                        q1, q2, q3, q4_b, q5_b, q6_b];
            else
                % Trường hợp kỳ dị cổ tay (sin(q5) = 0)
                q4_s = 0;
                if r33 > 0
                    q5_s = 0;
                    q6_s = atan2(r21, r11);
                else
                    q5_s = pi;
                    q6_s = atan2(r21, -r11);
                end
                sols = [q1, q2, q3, q4_s, q5_s, q6_s];
            end

            % Chuẩn hóa góc về khoảng [-180, 180] độ
            sols_deg = mod(rad2deg(sols) + 180, 360) - 180;
            q_all_deg = [q_all_deg; sols_deg];
        end
    end

    % Lọc các bộ nghiệm nằm trong giới hạn vật lý của Yaskawa MH900
    q_valid_deg = [];
    for k = 1:size(q_all_deg, 1)
        row = q_all_deg(k, :);
        in_bounds = all(row' >= limits(:, 1) - 1e-4) && all(row' <= limits(:, 2) + 1e-4);
        if in_bounds
            q_valid_deg = [q_valid_deg; row];
        end
    end
end