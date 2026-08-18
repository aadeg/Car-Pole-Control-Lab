#pragma once

#include <optional>

#include "cart_pole.hpp"

enum class ControllerMode {
    SwingUp,
    Stabilize,
};

struct ControlResult {
    ControllerMode mode{};
    double force{0.0};
    std::optional<double> energy{std::nullopt};
    std::optional<double> energy_target{std::nullopt};
    std::optional<double> cart_acc_target{std::nullopt};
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