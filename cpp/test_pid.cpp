#include "discrete_pid.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
    // 1. Actuator saturation clamps output within +/-24 V
    {
        DiscretePID pid(8.6191, 66.3329, -0.0621, 1.0 / 7.1892, 0.01);
        const double u_pos = pid.compute(10.0, 0.0);
        assert(u_pos == 24.0);
        const double u_neg = pid.compute(-10.0, 0.0);
        assert(u_neg == -24.0);
    }

    // 2. Zero error at steady state produces zero command
    {
        DiscretePID pid(8.6191, 66.3329, -0.0621, 1.0 / 7.1892, 0.01);
        const double u = pid.compute(0.0, 0.0);
        assert(std::abs(u) < 1e-12);
    }

    // 3. Anti-windup prevents runaway integral during sustained saturation
    {
        DiscretePID pid(10.0, 100.0, 0.0, 0.005, 0.01, -24.0, 24.0);
        for (int i = 0; i < 500; ++i) {
            const double u = pid.compute(5.0, 0.0);
            assert(u == 24.0);
        }
        // Once error reverses sign slightly, controller should recover quickly
        const double u_rev = pid.compute(-5.0, 0.0);
        assert(u_rev == -24.0);
    }

    // 4. Closed-loop DC drive converges to 1.0 m/s despite 0.9 N*m payload step
    {
        const double ts = 0.01;
        DiscretePID pid(8.6191, 66.3329, -0.0621, 1.0 / 7.1892, ts);
        const double Ra = 1.2, La = 0.005, Kt = 0.35, Ke = 0.35;
        const double Jeq = 0.045, beq = 0.08, rw = 0.10;

        double current = 0.0;
        double omega = 0.0;
        double v_actual = 0.0;

        for (int step = 0; step <= 400; ++step) {
            const double t = step * ts;
            const double v_ref = (t >= 0.2) ? 1.0 : 0.0;
            const double tau_load = (t >= 2.5) ? 0.9 : 0.0;
            v_actual = rw * omega;

            const double u = pid.compute(v_ref, v_actual);
            assert(u >= -24.0 && u <= 24.0);

            const double dt_sub = ts / 10.0;
            for (int s = 0; s < 10; ++s) {
                const double di = (-Ra * current - Ke * omega + u) / La;
                const double dw = (Kt * current - beq * omega - tau_load) / Jeq;
                current += di * dt_sub;
                omega += dw * dt_sub;
            }
        }
        assert(std::abs(v_actual - 1.0) < 0.05);
    }

    std::cout << "All DiscretePID unit tests passed.\n";
    return 0;
}
