%% STEP 4: Pure-MATLAB Nonlinear Simulation (Saturation + Noise + Disturbance)
clear; clc;
load('robot_plant.mat');
load('controllers.mat');

dt = 0.001;                 % 1 ms simulation step
t  = 0:dt:5.5;
N  = length(t);

% Reference Velocity Profile (m/s)
v_ref = ones(1, N) * 1.0;
v_ref(t < 0.2)  = 0.0;
v_ref(t >= 4.0) = 0.5;

% External Load Torque Disturbance (Payload handover at t = 2.5 s)
tau_load = zeros(1, N);
tau_load(t >= 2.5) = 0.9;   % N*m step load

% Simulate both Optimized PID and State-Space LQI
[v_pid, u_pid] = sim_closed_loop('PID', A, Bu, Bd, C, dt, v_ref, tau_load, C_opt, K_lqi);
[v_lqi, u_lqi] = sim_closed_loop('LQI', A, Bu, Bd, C, dt, v_ref, tau_load, C_opt, K_lqi);

% Disturbance Recovery Metrics (at t = 2.5 s)
idx_dist = find(t >= 2.5 & t <= 3.8);
dip_pid  = (1.0 - min(v_pid(idx_dist))) * 100;
dip_lqi  = (1.0 - min(v_lqi(idx_dist))) * 100;

fprintf('=== STEP 4: NONLINEAR & DISTURBANCE REJECTION RESULTS ===\n');
fprintf('Max Speed Drop During Payload Handover (PID): %.2f%%\n', dip_pid);
fprintf('Max Speed Drop During Payload Handover (LQI): %.2f%%\n', dip_lqi);
fprintf('Peak Motor Voltage Used (24V Limit)         : %.2f V\n\n', max(abs(u_lqi)));

figure('Name', 'Step 4: Nonlinear Disturbance & Saturation Simulation');
subplot(2,1,1);
plot(t, v_ref, 'k--', 'LineWidth', 1.4); hold on;
plot(t, v_pid, 'b',   'LineWidth', 1.3);
plot(t, v_lqi, 'r',   'LineWidth', 1.3);
xline(2.5, ':m', 'Payload Handover (+0.9 N*m)', 'LineWidth', 1.2);
legend('Target Speed', 'Optimized PID', 'State-Space LQI', 'Location', 'Best');
title('Robot Velocity Tracking Under Noise & Payload Disturbance');
ylabel('Velocity (m/s)'); ylim([0, 1.3]); grid on;

subplot(2,1,2);
plot(t, u_pid, 'b', 'LineWidth', 1.2); hold on;
plot(t, u_lqi, 'r', 'LineWidth', 1.2);
yline(24, '--k', '+24V Saturation');
yline(-24, '--k', '-24V Saturation');
legend('PID Voltage', 'LQI Voltage', 'Location', 'Best');
title('Control Effort with 24V Actuator Saturation');
xlabel('Time (s)'); ylabel('Armature Voltage (V)'); ylim([-10, 28]); grid on;

%% Local Helper Function: Discrete Plant + Nonlinear Actuator Simulation
function [v_out, u_out] = sim_closed_loop(mode, A, Bu, Bd, C, dt, v_ref, tau_load, C_pid, K_lqi)
    N = length(v_ref);
    x = [0; 0];             % [current; angular_velocity]
    v_out = zeros(1, N);
    u_out = zeros(1, N);

    % Controller states
    integ_err = 0;
    filt_deriv = 0;
    prev_err = 0;
    rng(42);                % Reproducible encoder noise

    for k = 1:N
        % Measured speed with realistic encoder noise
        v_meas = C * x + 0.004 * randn;
        v_out(k) = C * x;   % True physical speed

        if strcmp(mode, 'PID')
            err = v_ref(k) - v_meas;
            % Filtered derivative term
            alpha = dt / (C_pid.Tf + dt);
            raw_deriv = (err - prev_err) / dt;
            filt_deriv = (1 - alpha) * filt_deriv + alpha * raw_deriv;

            u_unsat = C_pid.Kp * err + C_pid.Ki * integ_err + C_pid.Kd * filt_deriv;
            u = max(min(u_unsat, 24), -24);     % 24V hardware saturation

            % Anti-windup clamping: integrate only if not saturated in error direction
            if (u == u_unsat) || (sign(err) ~= sign(u_unsat))
                integ_err = integ_err + err * dt;
            end
            prev_err = err;
        else
            % State-Space LQI Control Law
            u_unsat = -K_lqi(1:2) * x - K_lqi(3) * integ_err;
            u = max(min(u_unsat, 24), -24);

            err_lqi = v_meas - v_ref(k);
            if (u == u_unsat) || (sign(-err_lqi) ~= sign(u_unsat))
                integ_err = integ_err + err_lqi * dt;
            end
        end

        u_out(k) = u;
        % Euler state update with disturbance torque
        dx = A * x + Bu * u + Bd * tau_load(k);
        x  = x + dx * dt;
    end
end