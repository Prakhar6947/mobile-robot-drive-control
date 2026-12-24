#pragma once

#include <algorithm>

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

        // Compute voltage and apply actuator saturation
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
