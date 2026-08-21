#include "observer.hpp"

namespace {
Eigen::Vector4d state_to_vec(const CartPoleState& state) {
    return {state.x, state.x_dot, state.theta, state.theta_dot};
}

CartPoleState vec_to_state(const Eigen::Vector4d& vec) {
    return {.x = vec[0], .x_dot = vec[1], .theta = vec[2], .theta_dot = vec[3]};
}

Eigen::Vector2d meas_to_vec(const CartPoleMeasurement& measurement) {
    return {measurement.x, measurement.theta};
}

}  // namespace

CartPoleObserver::CartPoleObserver(CartPoleObserverParams params)
    : params_{params} {};

CartPoleState CartPoleObserver::update(const CartPoleMeasurement& measurement,
                                       double force) {
    const auto& A = params_.A;
    const auto& B = params_.B;
    const auto& C = params_.C;
    const auto& L = params_.L;

    const Eigen::Vector2d y = meas_to_vec(measurement);
    est_state_ = A * est_state_ + B * force + L * (y - C * est_state_);
    return vec_to_state(est_state_);
};

void CartPoleObserver::reset(CartPoleState initial_state) {
    est_state_ = state_to_vec(initial_state);
}
