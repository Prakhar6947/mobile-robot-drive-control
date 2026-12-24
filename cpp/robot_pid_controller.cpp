#include "discrete_pid.hpp"

#include <iomanip>
#include <iostream>

int main() {
    // 100 Hz control loop (Ts = 0.01 s) with C_opt gains from MATLAB pidtune
    // Kp=8.6191, Ki=66.3329, Kd=-0.0621, N=7.1892 (Tf = 1/N ≈ 0.1391 s)
    const double ts = 0.01;
    DiscretePID pid(/*Kp=*/8.6191, /*Ki=*/66.3329, /*Kd=*/-0.0621, /*Tf=*/1.0 / 7.1892, ts);

    // Physical DC drive parameters matching Robot_Plant.m
    const double Ra = 1.2, La = 0.005, Kt = 0.35, Ke = 0.35;
    const double Jeq = 0.045, beq = 0.08, rw = 0.10;

    double current = 0.0;
    double omega = 0.0;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Time(s)\tTarget(m/s)\tSpeed(m/s)\tVoltage(V)\n";

    for (int step = 0; step <= 400; ++step) {
        const double t = step * ts;
        const double v_ref = (t >= 0.2) ? 1.0 : 0.0;
        const double tau_load = (t >= 2.5) ? 0.9 : 0.0; // Payload handover
        const double v_actual = rw * omega;

        const double u = pid.compute(v_ref, v_actual);

        // Sub-step plant integration (10 sub-steps of 1 ms for numerical stability)
        const double dt_sub = ts / 10.0;
        for (int s = 0; s < 10; ++s) {
            const double di = (-Ra * current - Ke * omega + u) / La;
            const double dw = (Kt * current - beq * omega - tau_load) / Jeq;
            current += di * dt_sub;
            omega += dw * dt_sub;
        }

        if (step % 50 == 0) {
            std::cout << t << "\t" << v_ref << "\t\t" << v_actual << "\t\t" << u << "\n";
        }
    }
    return 0;
}