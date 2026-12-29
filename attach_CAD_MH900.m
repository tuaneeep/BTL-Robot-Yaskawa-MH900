%% GAN HINH HOC 3D THAT (STEP) CUA YASKAWA MH900 VAO MH900_Dynamics.slx
% Giu nguyen 100% khoi luong, quan tinh, tam khop va tinh toan momen xoan!

clc; clear; bdclose('all');

proj_dir = fileparts(mfilename('fullpath'));
if isempty(proj_dir), proj_dir = pwd; end
cd(proj_dir);

mdl = 'MH900_Dynamics';
load('MH900_Trajectory_Simscape.mat');
for i = 1:6
    assignin('base', sprintf('q%d_in', i), [time_vec, q_rad(:, i)]);
end

load_system(mdl);

% Danh sach cac khoi CAD that gan vao tung subsystem:
%   {subsystem, t_xyz (m), cell of {block_suffix, stp_filename, rgb}}
cfg = {
    'base_link', [ 0.00, 0,  0.00], { {'CAD_base', 'base_link.stp', [0.00, 0.35, 0.78]} };
    'link1',     [ 0.00, 0,  0.00], { {'CAD_S',    'link1_S.stp',   [0.00, 0.35, 0.78]}, ...
                                      {'CAD_Bal',  'link1_Bal.stp', [0.00, 0.35, 0.78]}, ...
                                      {'CAD_LA',   'link1_LA.stp',  [0.00, 0.35, 0.78]} };
    'link2',     [-0.50, 0, -1.30], { {'CAD_L',    'link2.stp',     [0.00, 0.35, 0.78]} };
    'link3',     [ 0.00, 0,  0.175], {}; % dung khoi hop xanh Yaskawa chuan (do U-axis trong STEP goc bi loi B-Rep)
    'link4',     [-0.50, 0, -3.35], { {'CAD_R',    'link4.stp',     [0.00, 0.35, 0.78]} };
    'link5',     [-2.98, 0, -3.35], { {'CAD_B',    'link5.stp',     [0.18, 0.18, 0.20]} };
    'link6',     [-2.98, 0, -3.35], { {'CAD_T',    'link6.stp',     [0.15, 0.15, 0.15]} };
};

for k = 1:size(cfg, 1)
    lname = cfg{k, 1};
    t_xyz = cfg{k, 2};
    parts = cfg{k, 3};
    sub   = [mdl '/' lname];

    % Xoa cac khoi Visual / CAD cu (GIU NGUYEN Inertia!)
    blks = find_system(sub, 'SearchDepth', 1, 'Type', 'Block');
    for b = 1:length(blks)
        bname = get_param(blks{b}, 'Name');
        if startsWith(bname, 'CAD_') || strcmp(bname, 'Visual') || strcmp(bname, 'VisualOriginTransform')
            ph = get_param(blks{b}, 'PortHandles');
            allp = [ph.LConn, ph.RConn];
            for p = 1:length(allp)
                ln = get_param(allp(p), 'Line');
                if ln ~= -1, delete_line(ln); end
            end
            delete_block(blks{b});
        end
    end

    % ReferenceFrame
    ref_blk = find_system(sub, 'SearchDepth', 1, 'MaskType', 'Reference Frame');
    ref_ph = get_param(ref_blk{1}, 'PortHandles');

    % Them Rigid Transform xoay Z 180 do + tinh tien -J_i
    cad_tf = [sub '/CAD_Transform'];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', cad_tf, ...
        'RotationMethod', 'StandardAxis', ...
        'RotationStandardAxis', '+Z', ...
        'RotationAngle', '180', ...
        'RotationAngleUnits', 'deg', ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', mat2str(t_xyz), ...
        'TranslationCartesianOffsetUnits', 'm', ...
        'Position', [300, 320, 360, 370]);
    tf_ph = get_param(cad_tf, 'PortHandles');
    add_line(sub, ref_ph.RConn(1), tf_ph.LConn(1), 'autorouting', 'on');

    % Gan tung file STEP vao CAD_Transform.RConn(1) (hoac U-arm chuan cho link3)
    if isempty(parts)
        % Hop khuyu tay (elbow housing) tai [0, 0, 0.175]
        cad_box = [sub '/CAD_Elbow'];
        add_block('sm_lib/Body Elements/Brick Solid', cad_box, ...
            'BrickDimensions', '[0.65 0.50 0.50]', ...
            'InertiaType', 'Custom', ...
            'Mass', '0', ...
            'MomentsOfInertia', '[0 0 0]', ...
            'ProductsOfInertia', '[0 0 0]', ...
            'GraphicDiffuseColor', '[0.00 0.35 0.78]', ...
            'Position', [420, 260, 490, 310]);
        bph = get_param(cad_box, 'PortHandles');
        add_line(sub, tf_ph.RConn(1), bph.RConn(1), 'autorouting', 'on');

        % Cang tay tren (upper arm) dai 2.50 m noi khit tu khop 3 sang cum co tay (link4/5/6)
        % Luu y: CAD_Transform da xoay Z 180 do nen truc -X cuc bo chinh la +X cua robot!
        arm_tf = [sub '/CAD_ArmTransform'];
        add_block('sm_lib/Frames and Transforms/Rigid Transform', arm_tf, ...
            'RotationMethod', 'None', ...
            'TranslationMethod', 'Cartesian', ...
            'TranslationCartesianOffset', '[-1.25 0 0.175]', ...
            'TranslationCartesianOffsetUnits', 'm', ...
            'Position', [420, 350, 480, 400]);
        arm_box = [sub '/CAD_UpperArm'];
        add_block('sm_lib/Body Elements/Brick Solid', arm_box, ...
            'BrickDimensions', '[2.50 0.36 0.38]', ...
            'InertiaType', 'Custom', ...
            'Mass', '0', ...
            'MomentsOfInertia', '[0 0 0]', ...
            'ProductsOfInertia', '[0 0 0]', ...
            'GraphicDiffuseColor', '[0.00 0.35 0.78]', ...
            'Position', [520, 350, 590, 400]);
        atf_ph = get_param(arm_tf, 'PortHandles');
        abx_ph = get_param(arm_box, 'PortHandles');
        add_line(sub, tf_ph.RConn(1), atf_ph.LConn(1), 'autorouting', 'on');
        add_line(sub, atf_ph.RConn(1), abx_ph.RConn(1), 'autorouting', 'on');

        fprintf('  %s <- Elbow + UpperArm 2.30 m noi khit co tay!\n', lname);
    else
        for p = 1:length(parts)
            pname = parts{p}{1};
            pfile = fullfile(proj_dir, 'MH900_CAD', parts{p}{2});
            rgb   = parts{p}{3};
            cad_fs = [sub '/' pname];
            add_block('sm_lib/Body Elements/File Solid', cad_fs, ...
                'ExtGeomFileName', pfile, ...
                'ExtGeomFileUnits', 'mm', ...
                'InertiaType', 'Custom', ...
                'Mass', '0', ...
                'MomentsOfInertia', '[0 0 0]', ...
                'ProductsOfInertia', '[0 0 0]', ...
                'GraphicDiffuseColor', mat2str(rgb), ...
                'Position', [420, 260 + (p-1)*80, 490, 310 + (p-1)*80]);
            fs_ph = get_param(cad_fs, 'PortHandles');
            add_line(sub, tf_ph.RConn(1), fs_ph.RConn(1), 'autorouting', 'on');
            fprintf('  %s <- %s\n', lname, parts{p}{2});
        end
    end
end

save_system(mdl);
fprintf('\nDa cap nhat %s.slx. Dang chay mo phong kiem tra...\n', mdl);
simOut = sim(mdl, 'StopTime', num2str(time_vec(end)));
if any(strcmp(simOut.who, 'tau_sim'))
    tau_sim = simOut.get('tau_sim');
else
    tau_sim = evalin('base', 'tau_sim');
end
fprintf('THANH CONG! tau_sim: %dx%d\n', size(tau_sim, 1), size(tau_sim, 2));
disp('max(|tau_sim|) tung khop (N*m):');
disp(round(max(abs(tau_sim), [], 1), 2));
