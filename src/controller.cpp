#include "controller.hpp"

#include <cmath>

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
