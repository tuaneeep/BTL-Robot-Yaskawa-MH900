%% CHAY MO PHONG 3D YASKAWA MH900 (PHAN 6 - SIMSCAPE MULTIBODY)
clc;

proj_dir = fileparts(mfilename('fullpath'));
if isempty(proj_dir), proj_dir = pwd; end
cd(proj_dir);

% 1. Nap du lieu quy dao bac 3 tu Phan 5
load('MH900_Trajectory_Simscape.mat');
for i = 1:6
    assignin('base', sprintf('q%d_in', i), [time_vec, q_rad(:, i)]);
end

% 2. Mo model va chay mo phong (tu dong mo Mechanics Explorer 3D)
open_system('MH900_Dynamics');
set_param('MH900_Dynamics', 'SimMechanicsOpenEditorOnUpdate', 'on');
set_param('MH900_Dynamics', 'StopTime', num2str(time_vec(end)));
sim('MH900_Dynamics');

% 3. Hien thi do thi momen xoan 6 khop
if exist('MH900_Torque_Part6.png', 'file')
    figure('Name', 'Momen xoan 6 khop - Yaskawa MH900', 'Color', 'w');
    imshow('MH900_Torque_Part6.png');
end
