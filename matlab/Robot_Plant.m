%% STEP 1 & 2: Mobile Robot Wheel-Drive Plant & Open-Loop Baseline
clear; clc; close all;

% 1. Physical Parameters (24V Mobile Robot Traction Drive)
Ra  = 1.2;      % Armature resistance (Ohms)
La  = 0.005;    % Armature inductance (H)
Kt  = 0.35;     % Effective motor torque constant (N*m/A)
Ke  = 0.35;     % Back-EMF constant (V*s/rad)
Jeq = 0.045;    % Equivalent wheel + reflected robot inertia (kg*m^2)
beq = 0.08;     % Viscous friction coefficient (N*m*s/rad)
rw  = 0.10;     % Wheel radius (m)

% 2. Transfer Function Model: Voltage V(s) -> Linear Velocity v(s)
num = rw * Kt;
den = conv([La, Ra], [Jeq, beq]) + [0, 0, Kt * Ke];
G_tf = tf(num, den);
G_tf.InputName  = 'Voltage (V)';
G_tf.OutputName = 'Linear Velocity (m/s)';

% 3. State-Space Model: x = [armature_current; wheel_angular_velocity]
% Inputs: u = [Voltage; Load_Torque_Disturbance]
A  = [-Ra/La,  -Ke/La;
    Kt/Jeq, -beq/Jeq];
Bu = [1/La; 0];         % Control voltage input matrix
Bd = [0; -1/Jeq];       % External payload disturbance input matrix
C  = [0, rw];           % Output: v = rw * omega
D  = 0;

G_ss = ss(A, Bu, C, D);

% 4. Open-Loop Baseline Analysis (1V step input)
ol_info = stepinfo(G_tf);
dc_gain = dcgain(G_tf);

fprintf('=== STEP 1 & 2: OPEN-LOOP PLANT METRICS ===\n');
fprintf('Open-Loop Poles       : %.2f rad/s, %.2f rad/s\n', pole(G_tf));
fprintf('DC Gain               : %.4f (m/s)/V (Max speed @ 24V = %.2f m/s)\n', dc_gain, 24*dc_gain);
fprintf('Open-Loop Rise Time   : %.4f s\n', ol_info.RiseTime);
fprintf('Open-Loop Settling    : %.4f s\n', ol_info.SettlingTime);
fprintf('Steady-State Error    : %.1f%% (for 1 m/s command without feedback)\n\n', (1 - dc_gain)*100);

figure('Name', 'Step 2: Open-Loop Analysis');
subplot(1,2,1);
step(G_tf, 1.5);
title('Open-Loop Step Response (1V Input)');
ylabel('Linear Velocity (m/s)'); grid on;

subplot(1,2,2);
pzmap(G_tf);
title('Open-Loop Pole-Zero Map'); grid on;

save('robot_plant.mat', 'Ra', 'La', 'Kt', 'Ke', 'Jeq', 'beq', 'rw', ...
    'G_tf', 'G_ss', 'A', 'Bu', 'Bd', 'C', 'D');