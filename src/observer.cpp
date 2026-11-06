#include "observer.hpp"

#include <cmath>

#include "cart_pole.hpp"
#include "utils.hpp"

namespace {
Eigen::Vector4d state_to_vec(const CartPoleState& state) {
    return {state.x, state.x_dot, state.theta, state.theta_dot};
}

CartPoleState vec_to_state(const Eigen::Vector4d& vec) {
    return {.x = vec(0), .x_dot = vec(1), .theta = vec(2), .theta_dot = vec(3)};
}

Eigen::Vector2d meas_to_vec(const CartPoleMeasurement& measurement) {
    return {measurement.x, measurement.theta};
}

}  // namespace

CartPoleObserver::CartPoleObserver(CartPoleObserverParams params)
    : params_{params} {};

void CartPoleObserver::update(const CartPoleMeasurement& measurement,
                              double force) {
    const auto& A = params_.A;
    const auto& B = params_.B;
    const auto& C = params_.C;
    const auto& L = params_.L;

    const Eigen::Vector2d y = meas_to_vec(measurement);
    Eigen::Vector4d x = state_to_vec(state_);

    Eigen::Vector2d meas_err = y - C * x;
    meas_err(1) = wrap_to_pi(meas_err(1));

    x = A * x + B * force + L * meas_err;
    state_ = vec_to_state(x);
};

void CartPoleObserver::reset(CartPoleState initial_state) {
    initial_state.theta = wrap_to_pi(initial_state.theta);
    state_ = initial_state;
}

const CartPoleState& CartPoleObserver::state() const noexcept { return state_; }

CartPoleEKF::CartPoleEKF(CartPoleEKFParams params) : params_{params} {
    H_ << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0;
}

void CartPoleEKF::predict(double force) {
    CartPoleState new_state = predict_update_state(force);
    covariance_ = predict_update_covariance(force);
    state_ = new_state;
}

void CartPoleEKF::correct(const CartPoleMeasurement& measurement) {
    // innovation
    const Eigen::Vector2d y = {measurement.x - state_.x,
                               wrap_to_pi(measurement.theta - state_.theta)};

    // innovation covariance
    const Eigen::Matrix<double, 2, 2> S
        = H_ * covariance_ * H_.transpose() + params_.R;

    // Kalman gain
    // To ensure numerical stability we use the LDL to compute the
    // Kalman gain
    //
    // K = P * H^T * S^(-1)
    // K S = P * H^T
    // S^T K^T = (P * H^T)^T
    // S K^T = (P * H^T)^T    [because S is symmetric]
    //
    // A x = B with A = S, x = K^T, b = (P * H^T)^T
    const Eigen::Matrix<double, 2, 4> b
        = (covariance_ * H_.transpose()).transpose();
    const Eigen::Matrix<double, 4, 2> K = S.ldlt().solve(b).transpose();

    // Update state estimate
    const Eigen::Vector4d x = state_to_vec(state_) + K * y;
    state_ = vec_to_state(x);

    // Update covariance estimate using the Joseph form
    const Eigen::Matrix4d correction
        = (CartPoleEKF::StateTransMatrix::Identity() - K * H_);
    covariance_ = correction * covariance_ * correction.transpose()
                  + K * params_.R * K.transpose();

    // Forcing the covariance matrix to be symmetric
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
}

const CartPoleState& CartPoleEKF::state() const { return state_; }

const CartPoleEKF::StateCovMatrix& CartPoleEKF::covariance() const {
    return covariance_;
}

void CartPoleEKF::reset(CartPoleEKFInitialState initial_state) {
    initial_state.state.theta = wrap_to_pi(initial_state.state.theta);
    state_ = initial_state.state;
    covariance_ = std::move(initial_state.covariance);
}

CartPoleState CartPoleEKF::predict_update_state(double force) const {
    const double& M = params_.cart_pole.cart_mass;
    const double& m = params_.cart_pole.pole_mass;
    const double& l = params_.cart_pole.pole_length;
    const double& g = params_.cart_pole.gravity;
    const double& b = params_.cart_pole.cart_damping;
    const double& dt = params_.dt;

    const double u = force - b * state_.x_dot;

    const double cth = std::cos(state_.theta);
    const double sth = std::sin(state_.theta);
    const double x_ddot
        = (m * g * cth * sth - m * l * sth * state_.theta_dot * state_.theta_dot
           + u)
          / (M + m - m * cth * cth);
    const double theta_ddot = (g * sth + x_ddot * cth) / l;

    CartPoleState new_state{state_};
    new_state.x_dot += x_ddot * dt;
    new_state.x += new_state.x_dot * dt;
    new_state.theta_dot += theta_ddot * dt;
    new_state.theta += new_state.theta_dot * dt;
    new_state.theta = wrap_to_pi(new_state.theta);
    return new_state;
};

CartPoleEKF::StateCovMatrix CartPoleEKF::predict_update_covariance(
    double force) const {
    const double& M = params_.cart_pole.cart_mass;
    const double& m = params_.cart_pole.pole_mass;
    const double& l = params_.cart_pole.pole_length;
    const double& g = params_.cart_pole.gravity;
    const double& b = params_.cart_pole.cart_damping;
    const double& dt = params_.dt;

    const double sth = std::sin(state_.theta);
    const double cth = std::cos(state_.theta);

    const double Dth = state_.theta_dot;
    const double Dx = state_.x_dot;

    const double N
        = m * g * cth * sth - m * l * sth * Dth * Dth + force - Dx * b;
    const double D = (M + m * sth * sth);
    const double DDx = N / D;
    const double N_th
        = m * g * (cth * cth - sth * sth)
          - m * l * cth * Dth * Dth;        // partial deriv of N wrt to theta
    const double D_th = 2 * m * cth * sth;  // partial deriv of D wrt to theta

    CartPoleEKF::StateTransMatrix Phi{CartPoleEKF::StateTransMatrix::Zero()};
    // Row 1
    Phi(0, 0) = 0.0;
    Phi(0, 1) = 1;
    Phi(0, 2) = 0.0;
    Phi(0, 3) = 0.0;

    // Row 2
    Phi(1, 0) = 0.0;
    Phi(1, 1) = -b / D;
    Phi(1, 2) = -D_th * N / (D * D) + N_th / D;  // partial deriv of DDx = N/D
    Phi(1, 3) = -2 * Dth * l * m * sth / D;

    // Row 3
    Phi(2, 0) = 0.0;
    Phi(2, 1) = 0.0;
    Phi(2, 2) = 0.0;
    Phi(2, 3) = 1.0;

    // Row 4
    const double DDth_DDx = cth / l;
    Phi(3, 0) = Phi(1, 0) * DDth_DDx;
    Phi(3, 1) = Phi(1, 1) * DDth_DDx;
    Phi(3, 2) = Phi(1, 2) * DDth_DDx + (g * cth - DDx * sth) / l;
    Phi(3, 3) = Phi(1, 3) * DDth_DDx;

    const CartPoleEKF::StateTransMatrix F
        = CartPoleEKF::StateTransMatrix::Identity() + dt * Phi;

    return F * covariance_ * F.transpose() + params_.Q;
};

CartPoleEKF::ObsvMatrix CartPoleEKF::compute_osbv_matrix() const {
    CartPoleEKF::ObsvMatrix H{CartPoleEKF::ObsvMatrix::Zero()};
    H(0, 0) = 1.0;
    H(1, 2) = 1.0;
    return H;
};