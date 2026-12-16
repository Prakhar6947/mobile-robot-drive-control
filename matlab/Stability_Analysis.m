%% STEP 5: Bode, Nyquist, Root Locus Stability Analysis & Digital Discretization
clear; clc;
load('robot_plant.mat');
load('controllers.mat');

% Open-loop transfer functions L(s) = C(s) * G(s)
L_zn  = C_zn  * G_tf;
L_opt = C_opt * G_tf;

[Gm_zn,  Pm_zn,  Wcg_zn,  Wcp_zn]  = margin(L_zn);
[Gm_opt, Pm_opt, Wcg_opt, Wcp_opt] = margin(L_opt);

fprintf('=== STEP 5: FREQUENCY-DOMAIN STABILITY MARGINS ===\n');
fprintf('Ziegler-Nichols PID -> Gain Margin: %.2f dB | Phase Margin: %.2f deg (@ %.1f rad/s)\n', ...
    20*log10(Gm_zn), Pm_zn, Wcp_zn);
fprintf('Optimized PID       -> Gain Margin: %.2f dB | Phase Margin: %.2f deg (@ %.1f rad/s)\n\n', ...
    20*log10(Gm_opt), Pm_opt, Wcp_opt);

% Plot 1: Bode Margin Plot
figure('Name', 'Step 5A: Bode Stability Margins');
margin(L_opt);
title(sprintf('Bode Stability Margins - Optimized PID (PM = %.1f deg)', Pm_opt));
grid on;

% Plot 2: Nyquist & Root Locus
figure('Name', 'Step 5B: Nyquist and Root Locus');
subplot(1,2,1);
nyquist(L_zn, L_opt);
legend('Ziegler-Nichols L(s)', 'Optimized L(s)', 'Location', 'Best');
title('Nyquist Diagram'); grid on;

subplot(1,2,2);
rlocus(G_tf);
title('Root Locus of Mobile Robot Drive G(s)'); grid on;

% Discretize Controller at Ts = 0.01 s (100 Hz Embedded Control Loop)
Ts = 0.01;
C_discrete = c2d(C_opt, Ts, 'tustin');
fprintf('=== DISCRETE CONTROLLER (100 Hz Tustin Transform for C++ Export) ===\n');
disp(C_discrete);