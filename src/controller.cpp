#include "controller.hpp"

#include <memory>

StateFeedbackController::StateFeedbackController(
    StateFeedbackControllerGains gains)
    : gains_{std::move(gains)} {}

double StateFeedbackController::compute_force(const CartPoleState& state,
                                              double x_ref) const {
    double force = -gains_.x * (state.x - x_ref) - gains_.x_dot * state.x_dot
                   - gains_.theta * state.theta
                   - gains_.theta_dot * state.theta_dot;
    return force;
}