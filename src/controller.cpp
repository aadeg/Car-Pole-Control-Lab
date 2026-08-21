#include "controller.hpp"

#include <cmath>

#include "cart_pole.hpp"
#include "utils.hpp"

StateFeedbackController::StateFeedbackController(
    StateFeedbackControllerGains gains)
    : gains_{gains} {}

double StateFeedbackController::compute_force(const CartPoleState& state,
                                              double x_ref) const {
    double theta_wrapped = wrap_to_pi(state.theta);
    double force = -gains_.x * (state.x - x_ref) - gains_.x_dot * state.x_dot
                   - gains_.theta * theta_wrapped
                   - gains_.theta_dot * state.theta_dot;
    return force;
}

EnergySwingUpController::EnergySwingUpController(
    EnergySwingUpControllerParams params)
    : params_{params} {}

EnergySwingUpControllerResult EnergySwingUpController::compute(
    const CartPoleState& state, double x_ref) const {
    const double& l = params_.pole_length;
    const double& m = params_.pole_mass;
    const double& M = params_.cart_mass;
    const double& b = params_.cart_damping;
    const double& g = params_.gravity;
    const double& k_e = params_.k_e;
    const double& k_p = params_.k_p;

    // Target energy
    const double E_d = m * g * l;

    // Total pole energy
    const double theta_dot2 = state.theta_dot * state.theta_dot;
    const double cth = std::cos(state.theta);
    const double E = 0.5 * m * l * l * theta_dot2 + m * l * g * cth;

    // Cart acceleration command
    const double u_E
        = -k_e * state.theta_dot * cth * (E - E_d) + k_p * (x_ref - state.x);

    // Cart force
    const double sth = std::sin(state.theta);
    double force = (M + m * sth * sth) * u_E + theta_dot2 * m * l * sth
                   + state.x_dot * b - g * m * std::sin(2 * state.theta) / 2.0;

    return {.force = force,
            .energy = E,
            .energy_target = E_d,
            .cart_acc_target = u_E};
}

CartPoleController::CartPoleController(CartPoleControllerParams params)
    : mode_{ControllerMode::SwingUp},
      switching_params_{params.switching},
      stabilizer_{params.stabilizer},
      swing_up_{params.swing_up} {}

ControlResult CartPoleController::compute(const CartPoleState& state,
                                          const CartPoleState& est_state,
                                          double x_ref, double force_limit) {
    const double force_stab = stabilizer_.compute_force(est_state, x_ref);
    const EnergySwingUpControllerResult swing_up_res
        = swing_up_.compute(state, x_ref);

    update_mode(state, force_limit, force_stab);
    const double force = (mode_ == ControllerMode::Stabilize)
                             ? force_stab
                             : swing_up_res.force;

    return {.mode = mode_,
            .force = force,
            .energy = swing_up_res.energy,
            .energy_target = swing_up_res.energy_target,
            .cart_acc_target = swing_up_res.cart_acc_target};
}

void CartPoleController::update_mode(const CartPoleState& state,
                                     double force_limit, double force_stab) {
    const double theta_abs = std::abs(wrap_to_pi(state.theta));
    const double theta_dot_abs = std::abs(state.theta_dot);
    const double force_stab_abs = std::abs(force_stab);

    bool can_capture
        = theta_abs <= switching_params_.capture_angle
          && theta_dot_abs <= switching_params_.capture_angular_velocity
          && force_stab_abs
                 < switching_params_.capture_force_fraction * force_limit;

    bool must_release
        = theta_abs > switching_params_.release_angle
          || theta_dot_abs > switching_params_.release_angular_velocity;

    if (mode_ == ControllerMode::SwingUp && can_capture) {
        mode_ = ControllerMode::Stabilize;
    } else if (mode_ == ControllerMode::Stabilize && must_release) {
        mode_ = ControllerMode::SwingUp;
    }
}

void CartPoleController::reset() { mode_ = ControllerMode::SwingUp; }

ControllerMode CartPoleController::get_mode() const { return mode_; }
