#include "cart_pole.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <random>

CartPole::CartPole(CartPoleParams params) : params_{params} {}

void CartPole::reset(CartPoleState state) { state_ = std::move(state); }

void CartPole::step(double force, double dt) {
    const double& M = params_.cart_mass;
    const double& m = params_.pole_mass;
    const double& l = params_.pole_length;
    const double& g = params_.gravity;
    const double& b = params_.cart_damping;

    const double u = force - b * state_.x_dot;

    const double cth = std::cos(state_.theta);
    const double sth = std::sin(state_.theta);
    const double x_ddot
        = (m * g * cth * sth - m * l * sth * state_.theta_dot * state_.theta_dot
           + u)
          / (M + m * sth * sth);
    const double theta_ddot = (g * sth + x_ddot * cth) / l;

    state_.x_dot += x_ddot * dt;
    state_.x += state_.x_dot * dt;
    state_.theta_dot += theta_ddot * dt;
    state_.theta += state_.theta_dot * dt;
}

[[nodiscard]] const CartPoleState& CartPole::state() const noexcept {
    return state_;
}

[[nodiscard]] const CartPoleParams& CartPole::params() const noexcept {
    return params_;
}

CartPoleSensor::CartPoleSensor(CartPoleSensorParams params)
    : params_{params},
      rand_gen_{params.random_seed},
      position_noise_dist_{std::nullopt},
      angle_noise_dist_{std::nullopt} {
    if (params.position_noise_std > 0.0) {
        position_noise_dist_
            = std::normal_distribution<>(0.0, params.position_noise_std);
    }
    if (params.angle_noise_std > 0.0) {
        angle_noise_dist_
            = std::normal_distribution<>(0.0, params.angle_noise_std);
    }
}

CartPoleMeasurement CartPoleSensor::measure(const CartPoleState& state) {
    const double x_noise
        = position_noise_dist_ ? (*position_noise_dist_)(rand_gen_) : 0.0;
    const double theta_noise
        = angle_noise_dist_ ? (*angle_noise_dist_)(rand_gen_) : 0.0;
    return {.x = state.x + x_noise, .theta = state.theta + theta_noise};
};