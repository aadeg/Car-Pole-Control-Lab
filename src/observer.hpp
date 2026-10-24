#pragma once

#include <Eigen/Dense>

#include "cart_pole.hpp"

struct CartPoleObserverParams {
    double dt{};
    Eigen::Matrix<double, 4, 4> A;
    Eigen::Matrix<double, 4, 1> B;
    Eigen::Matrix<double, 2, 4> C;
    Eigen::Matrix<double, 4, 2> L;
};

class CartPoleObserver {
   public:
    explicit CartPoleObserver(CartPoleObserverParams params);

    void update(const CartPoleMeasurement& measurement, double force);
    void reset(CartPoleState initial_state);
    [[nodiscard]] const CartPoleState& state() const noexcept;

   private:
    CartPoleObserverParams params_{};
    CartPoleState state_{};
};

struct CartPoleEKFParams {
    double dt{};
    CartPoleParams cart_pole;
    Eigen::Matrix<double, 4, 4> Q;
    Eigen::Matrix<double, 2, 2> R;
};

struct CartPoleEKFInitialState {
    CartPoleState state;
    Eigen::Matrix<double, 4, 4> covariance;
};

class CartPoleEKF {
   public:
    using StateCovMatrix = Eigen::Matrix<double, 4, 4>;
    using StateTransMatrix = Eigen::Matrix<double, 4, 4>;
    using ObsvMatrix = Eigen::Matrix<double, 2, 4>;

    explicit CartPoleEKF(CartPoleEKFParams params);

    void predict(double force);
    void correct(const CartPoleMeasurement& measurement);
    void reset(CartPoleEKFInitialState initial_state);

    [[nodiscard]] const CartPoleState& state() const;
    [[nodiscard]] const StateCovMatrix& covariance() const;

   private:
    CartPoleEKFParams params_{};
    CartPoleState state_{};
    StateCovMatrix covariance_{};
    ObsvMatrix H_{};

    [[nodiscard]] CartPoleState predict_update_state(double force) const;
    [[nodiscard]] StateCovMatrix predict_update_covariance(double force) const;
    ObsvMatrix compute_osbv_matrix() const;
};