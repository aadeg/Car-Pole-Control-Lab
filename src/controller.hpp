#pragma once

#include "cart_pole.hpp"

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