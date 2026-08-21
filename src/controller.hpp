#pragma once

#include "cart_pole.hpp"

enum class ControllerMode {
    SwingUp,
    Stabilize,
};

struct ControlResult {
    ControllerMode mode{};
    double force{0.0};
    double energy{};
    double energy_target{};
    double cart_acc_target{};
};

struct StateFeedbackControllerGains {
    double x{};
    double x_dot{};
    double theta{};
    double theta_dot{};
};

class StateFeedbackController {
   public:
    explicit StateFeedbackController(StateFeedbackControllerGains gains);

    double compute_force(const CartPoleState& state, double x_ref) const;

   private:
    StateFeedbackControllerGains gains_;
};

struct EnergySwingUpControllerParams {
    double cart_mass{};
    double pole_mass{};
    double pole_length{};
    double gravity{9.81};
    double cart_damping{};
    double k_e{};
    double k_p{};
};

struct EnergySwingUpControllerResult {
    double force{};
    double energy{};
    double energy_target{};
    double cart_acc_target{};
};

class EnergySwingUpController {
   public:
    explicit EnergySwingUpController(EnergySwingUpControllerParams params);

    [[nodiscard]] EnergySwingUpControllerResult compute(
        const CartPoleState& state, double x_ref) const;

   private:
    EnergySwingUpControllerParams params_;
};

struct ControllerSwitchingParams {
    double capture_angle;
    double capture_angular_velocity;
    double capture_force_fraction;
    double release_angle;
    double release_angular_velocity;
};

struct CartPoleControllerParams {
    StateFeedbackControllerGains stabilizer;
    EnergySwingUpControllerParams swing_up;
    ControllerSwitchingParams switching;
};

class CartPoleController {
   public:
    explicit CartPoleController(CartPoleControllerParams params);

    [[nodiscard]] ControlResult compute(const CartPoleState& state,
                                        const CartPoleState& est_state,
                                        double x_ref, double force_limit);
    void reset();

    [[nodiscard]] ControllerMode get_mode() const;

   private:
    ControllerMode mode_;
    ControllerSwitchingParams switching_params_;
    StateFeedbackController stabilizer_;
    EnergySwingUpController swing_up_;

    void update_mode(const CartPoleState& state, double force_limit,
                     double force_stab);
};