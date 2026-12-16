#include <algorithm>
#include <iomanip>
#include <iostream>

class DiscretePID {
public:
    DiscretePID(double kp, double ki, double kd, double tf, double ts,
                double u_min = -24.0, double u_max = 24.0)
        : kp_(kp), ki_(ki), kd_(kd), tf_(tf), ts_(ts),
          u_min_(u_min), u_max_(u_max),
          integ_err_(0.0), filt_deriv_(0.0), prev_err_(0.0) {}

    double compute(double v_ref, double v_meas) {
        const double err = v_ref - v_meas;

        // First-order filtered derivative
        const double alpha = ts_ / (tf_ + ts_);
        const double raw_deriv = (err - prev_err_) / ts_;
        filt_deriv_ = (1.0 - alpha) * filt_deriv_ + alpha * raw_deriv;

        // Compute voltage and apply +/-24V actuator saturation
        const double u_unsat = kp_ * err + ki_ * integ_err_ + kd_ * filt_deriv_;
        const double u = std::clamp(u_unsat, u_min_, u_max_);

        // Anti-windup clamping
        const bool is_saturated = (u != u_unsat);
        if (!is_saturated || (err * u_unsat < 0.0)) {
            integ_err_ += err * ts_;
        }

        prev_err_ = err;
        return u;
    }

private:
    double kp_, ki_, kd_, tf_, ts_, u_min_, u_max_;
    double integ_err_, filt_deriv_, prev_err_;
};

int main() {
    // 100 Hz control loop (Ts = 0.01 s)
    // Replace these 4 gains with the exact values printed by C_opt in MATLAB
    const double ts = 0.01;
    DiscretePID pid(/*Kp=*/18.5, /*Ki=*/95.0, /*Kd=*/0.45, /*Tf=*/0.005, ts);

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