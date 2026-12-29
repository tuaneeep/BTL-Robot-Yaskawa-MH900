function MH900_FK_App()
    % Tạo cửa sổ giao diện chính
    fig = uifigure('Name', 'Yaskawa MH900 - Dong hoc thuan (Nhom 8)', 'Position', [100 100 1080 680]);
    gl = uigridlayout(fig, [1, 2]);
    gl.ColumnWidth = {'1x', '1.3x'};

    % --- CỘT TRÁI: NHẬP DỮ LIỆU & BẢNG KẾT QUẢ ---
    leftPanel = uipanel(gl, 'Title', 'Nhap goc khop & Ket qua tinh toan');
    leftGrid = uigridlayout(leftPanel, [11, 3]);
    leftGrid.RowHeight = {42, 42, 42, 42, 42, 42, 36, 25, 130, 25, 75};
    leftGrid.ColumnWidth = {80, '1x', 70};

    limits = [-165 165; -60 100; -130 35; -360 360; -120 120; -360 360];
    jointNames = {'Khớp 1 (S):', 'Khớp 2 (L):', 'Khớp 3 (U):', 'Khớp 4 (R):', 'Khớp 5 (B):', 'Khớp 6 (T):'};
    
    sliders = gobjects(1, 6);
    spinners = gobjects(1, 6);

    for i = 1:6
        lbl = uilabel(leftGrid, 'Text', jointNames{i}, 'FontWeight', 'bold');
        lbl.Layout.Row = i; lbl.Layout.Column = 1;

        sld = uislider(leftGrid, 'Limits', limits(i,:), 'Value', 0);
        sld.Layout.Row = i; sld.Layout.Column = 2;

        spn = uispinner(leftGrid, 'Limits', limits(i,:), 'Value', 0, 'Step', 1);
        spn.Layout.Row = i; spn.Layout.Column = 3;

        sld.ValueChangedFcn = @(src, ~) syncAndUpdate(i, src.Value);
        spn.ValueChangedFcn = @(src, ~) syncAndUpdate(i, src.Value);

        sliders(i) = sld;
        spinners(i) = spn;
    end

    % Nút Reset về tư thế chuẩn Zero
    btnReset = uibutton(leftGrid, 'Text', 'Reset ve vi tri chuan (Zero Position)', ...
        'FontWeight', 'bold', 'ButtonPushedFcn', @(~,~) resetZero());
    btnReset.Layout.Row = 7; btnReset.Layout.Column = [1 3];

    lblT = uilabel(leftGrid, 'Text', 'Ma tran bien doi thuan nhat 0T6:', 'FontWeight', 'bold');
    lblT.Layout.Row = 8; lblT.Layout.Column = [1 3];

    tblT06 = uitable(leftGrid, 'ColumnWidth', {'1x','1x','1x','1x'});
    tblT06.Layout.Row = 9; tblT06.Layout.Column = [1 3];

    lblPos = uilabel(leftGrid, 'Text', 'Toa do (mm) & Goc huong Euler (do):', 'FontWeight', 'bold');
    lblPos.Layout.Row = 10; lblPos.Layout.Column = [1 3];

    tblPose = uitable(leftGrid, 'ColumnName', {'X (mm)', 'Y (mm)', 'Z (mm)', 'Roll (°)', 'Pitch (°)', 'Yaw (°)'});
    tblPose.Layout.Row = 11; tblPose.Layout.Column = [1 3];

    % --- CỘT PHẢI: MÔ PHỎNG KHUNG DÂY 3D ---
    rightPanel = uipanel(gl, 'Title', 'Mo phong cau hinh 3D Yaskawa MH900');
    rightGrid = uigridlayout(rightPanel, [1, 1]);
    ax = uiaxes(rightGrid);
    grid(ax, 'on'); axis(ax, 'equal');
    xlabel(ax, 'X (mm)'); ylabel(ax, 'Y (mm)'); zlabel(ax, 'Z (mm)');
    xlim(ax, [-3500 4500]); ylim(ax, [-4000 4000]); zlim(ax, [0 5500]);
    view(ax, 135, 25);

    % Khởi chạy lần đầu
    updateRobot();

    function syncAndUpdate(idx, val)
        sliders(idx).Value = val;
        spinners(idx).Value = val;
        updateRobot();
    end

    function resetZero()
        for k = 1:6
            sliders(k).Value = 0;
            spinners(k).Value = 0;
        end
        updateRobot();
    end

    function updateRobot()
        q_deg = arrayfun(@(s) s.Value, spinners);
        [T06, T_all, pos, rpy] = calc_FK_MH900(q_deg);

        tblT06.Data = round(T06, 4);
        tblPose.Data = round([pos', rpy'], 2);

        % Trích xuất tọa độ các khớp để vẽ khung dây 3D
        P0 = [0; 0; 0];
        P1 = [0; 0; 1300]; % Điểm gập vuông góc đế
        P2 = T_all{1}(1:3, 4); % Khớp L
        P3 = T_all{2}(1:3, 4); % Khớp U
        P3_off = T_all{3}(1:3, 4); % Vai cẳng tay
        P4 = T_all{4}(1:3, 4); % Tâm cổ tay P-POINT
        P6 = T_all{6}(1:3, 4); % Mặt bích công cụ

        pts = [P0, P1, P2, P3, P3_off, P4, P6];

        cla(ax); hold(ax, 'on');
        plot3(ax, pts(1,:), pts(2,:), pts(3,:), '-o', 'LineWidth', 4, ...
            'MarkerSize', 7, 'MarkerFaceColor', '#D95319', 'Color', '#0072BD');
        
        % Vẽ hệ trục tọa độ tại mặt bích End-Effector (X đỏ, Y lục, Z lam)
        len = 500;
        R = T06(1:3, 1:3);
        quiver3(ax, P6(1), P6(2), P6(3), R(1,1)*len, R(2,1)*len, R(3,1)*len, 'r', 'LineWidth', 2);
        quiver3(ax, P6(1), P6(2), P6(3), R(1,2)*len, R(2,2)*len, R(3,2)*len, 'g', 'LineWidth', 2);
        quiver3(ax, P6(1), P6(2), P6(3), R(1,3)*len, R(2,3)*len, R(3,3)*len, 'b', 'LineWidth', 2);
        title(ax, sprintf('End-Effector: X=%.1f, Y=%.1f, Z=%.1f (mm)', pos(1), pos(2), pos(3)));
        hold(ax, 'off');
    end
end