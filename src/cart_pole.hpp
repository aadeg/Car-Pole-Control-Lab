#pragma once

#include <optional>
#include <random>

struct CartPoleState {
    double x{};
    double x_dot{};
    double theta{};
    double theta_dot{};
};

struct CartPoleParams {
    double cart_mass{1.0};
    double pole_mass{0.1};
    double pole_length{0.5};
    double gravity{9.81};
    double cart_damping{0.0};
};

class CartPole {
   public:
    explicit CartPole(CartPoleParams params);

    void reset(CartPoleState state);
    void step(double force, double dt);

    [[nodiscard]] const CartPoleState& state() const noexcept;
    [[nodiscard]] const CartPoleParams& params() const noexcept;

   private:
    CartPoleParams params_;
    CartPoleState state_;
};

struct CartPoleSensorParams {
    double position_noise_std{};
    double angle_noise_std{};
    unsigned random_seed{};
};

struct CartPoleMeasurement {
    double x{};
    double theta{};
};

class CartPoleSensor {
   public:
    explicit CartPoleSensor(CartPoleSensorParams params);

    [[nodiscard]] CartPoleMeasurement measure(const CartPoleState& state);

   private:
    CartPoleSensorParams params_;
    std::mt19937 rand_gen_;
    std::optional<std::normal_distribution<>> position_noise_dist_;
    std::optional<std::normal_distribution<>> angle_noise_dist_;
};