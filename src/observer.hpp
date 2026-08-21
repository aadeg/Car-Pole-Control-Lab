#pragma once

#include <Eigen/Dense>

#include "cart_pole.hpp"

struct CartPoleObserverParams {
    Eigen::Matrix<double, 4, 4> A;
    Eigen::Matrix<double, 4, 1> B;
    Eigen::Matrix<double, 2, 4> C;
    Eigen::Matrix<double, 4, 2> L;
};

class CartPoleObserver {
   public:
    explicit CartPoleObserver(CartPoleObserverParams params);

    [[nodiscard]] CartPoleState update(const CartPoleMeasurement& measurement,
                                       double force);
    void reset(CartPoleState initial_state);

   private:
    CartPoleObserverParams params_{};
    Eigen::Vector4d est_state_{};
};