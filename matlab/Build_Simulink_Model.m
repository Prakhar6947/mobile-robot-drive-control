%% AUTO-BUILD SIMULINK CLOSED-LOOP MODEL (MobileRobot_Simulink.slx)
clear; clc;
load('robot_plant.mat');
load('controllers.mat');

modelName = 'MobileRobot_Simulink';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

% 1. Add Blocks
add_block('simulink/Sources/Step', [modelName '/Target_Speed_mps'], ...
    'Position', [50, 95, 80, 125], 'Time', '0.2', 'After', '1.0');

add_block('simulink/Math Operations/Sum', [modelName '/Error_Sum'], ...
    'Position', [140, 100, 160, 120], 'IconShape', 'round', 'Inputs', '|+-');

add_block('simulink/Continuous/PID Controller', [modelName '/Optimized_PID'], ...
    'Position', [210, 92, 260, 128], ...
    'P', num2str(C_opt.Kp), 'I', num2str(C_opt.Ki), ...
    'D', num2str(C_opt.Kd), 'N', num2str(1/C_opt.Tf), ...
    'LimitOutput', 'on', 'UpperSaturationLimit', '24', 'LowerSaturationLimit', '-24', ...
    'AntiWindupMode', 'clamping');

add_block('simulink/Continuous/Transfer Fcn', [modelName '/DC_Motor_Drive'], ...
    'Position', [330, 92, 430, 128], ...
    'Numerator', mat2str(G_tf.Numerator{1}), ...
    'Denominator', mat2str(G_tf.Denominator{1}));

add_block('simulink/Sinks/Scope', [modelName '/Velocity_Scope'], ...
    'Position', [520, 94, 550, 126], 'NumInputPorts', '2');

% 2. Wire Closed-Loop Connections
add_line(modelName, 'Target_Speed_mps/1', 'Error_Sum/1', 'autorouting', 'on');
add_line(modelName, 'Error_Sum/1', 'Optimized_PID/1', 'autorouting', 'on');
add_line(modelName, 'Optimized_PID/1', 'DC_Motor_Drive/1', 'autorouting', 'on');
add_line(modelName, 'DC_Motor_Drive/1', 'Velocity_Scope/1', 'autorouting', 'on');
add_line(modelName, 'Target_Speed_mps/1', 'Velocity_Scope/2', 'autorouting', 'on');
add_line(modelName, 'DC_Motor_Drive/1', 'Error_Sum/2', 'autorouting', 'on');

% 3. Configure Simulation & Run
set_param(modelName, 'StopTime', '2.0');
save_system(modelName);
sim(modelName);

% Open Scope to view output
open_system([modelName '/Velocity_Scope']);
disp('Simulink model MobileRobot_Simulink.slx created and simulated!');