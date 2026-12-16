%% STEP 3: PID (Ziegler-Nichols & pidtune) vs. State-Space LQR Design
clear; clc;
load('robot_plant.mat');

% --- Method A: Ziegler-Nichols Open-Loop Reaction Curve Tuning ---
[y_ol, t_ol] = step(G_tf, 0:0.0005:1.5);
dy = diff(y_ol) ./ diff(t_ol);
[R_max, idx] = max(dy);             % Maximum tangent slope at inflection point
t_inf = t_ol(idx);
y_inf = y_ol(idx);
y_ss  = y_ol(end);

L = max(t_inf - y_inf / R_max, 1e-4);   % Apparent dead time (s)
T = y_ss / R_max;                        % Apparent time constant (s)

Kp_zn = 1.2 * (T / L);
Ki_zn = Kp_zn / (2 * L);
Kd_zn = Kp_zn * (0.5 * L);
Tf_d  = 0.005;                           % Derivative filter time constant (s)

C_zn = pid(Kp_zn, Ki_zn, Kd_zn, Tf_d);
T_zn = feedback(C_zn * G_tf, 1);

% --- Method B: MATLAB Automated Tuning (Balanced Robustness) ---
opts = pidtuneOptions('PhaseMargin', 65);
[C_opt, info_tune] = pidtune(G_tf, 'PIDF', opts);
T_opt = feedback(C_opt * G_tf, 1);

% --- Method C: State-Space LQR with Integral Action (LQI) ---
% Augmented state: z = [i_a; omega; integral(v - v_ref)]
A_aug = [A, zeros(2,1);
    C, 0];
B_aug = [Bu; 0];
Q_lqr = diag([0.1, 1.0, 280]);      % Penalize integrated velocity error heavily
R_lqr = 0.05;                       % Control effort penalty
K_lqi = lqr(A_aug, B_aug, Q_lqr, R_lqr);

% Closed-loop LQI state-space system (input = v_ref, output = v)
A_cl_lqi = [A - Bu*K_lqi(1:2), -Bu*K_lqi(3);
    C,                  0];
B_cl_lqi = [0; 0; -1];
C_cl_lqi = [C, 0];
T_lqi    = ss(A_cl_lqi, B_cl_lqi, C_cl_lqi, 0);

% --- Performance Comparison Table ---
s_zn  = stepinfo(T_zn);
s_opt = stepinfo(T_opt);
s_lqi = stepinfo(T_lqi);

fprintf('=== STEP 3: CONTROLLER PERFORMANCE COMPARISON (1.0 m/s Step) ===\n');
fprintf('%-18s | %10s | %12s | %13s\n', 'Controller', 'Rise (s)', 'Overshoot(%)', 'Settling (s)');
fprintf('-----------------------------------------------------------------\n');
fprintf('%-18s | %10.4f | %12.2f | %13.4f\n', 'Ziegler-Nichols', s_zn.RiseTime,  s_zn.Overshoot,  s_zn.SettlingTime);
fprintf('%-18s | %10.4f | %12.2f | %13.4f\n', 'MATLAB pidtune',  s_opt.RiseTime, s_opt.Overshoot, s_opt.SettlingTime);
fprintf('%-18s | %10.4f | %12.2f | %13.4f\n\n', 'State-Space LQR', s_lqi.RiseTime, s_lqi.Overshoot, s_lqi.SettlingTime);

figure('Name', 'Step 3: Controller Comparison');
step(T_zn, T_opt, T_lqi, 1.2);
legend('Ziegler-Nichols PID', 'Optimized PID (pidtune)', 'State-Space LQI', 'Location', 'Southeast');
title('Closed-Loop Step Response Comparison (Target = 1.0 m/s)');
ylabel('Robot Velocity (m/s)'); grid on;

save('controllers.mat', 'C_zn', 'C_opt', 'T_zn', 'T_opt', 'K_lqi', 'T_lqi');