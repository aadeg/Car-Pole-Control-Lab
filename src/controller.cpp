#include "controller.hpp"

#include <cmath>
#include <memory>

StateFeedbackController::StateFeedbackController(
    StateFeedbackControllerGains gains)
    : gains_{std::move(gains)} {}

double StateFeedbackController::compute_force(const CartPoleState& state,
                                              double x_ref) const {
    double theta_wrapped
        = state.theta
          - std::floor((state.theta + M_PI) / (2.0 * M_PI)) * (2.0 * M_PI);
    double force = -gains_.x * (state.x - x_ref) - gains_.x_dot * state.x_dot
                   - gains_.theta * theta_wrapped
                   - gains_.theta_dot * state.theta_dot;
    return force;
}