#include "observer.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <numbers>

#include "cart_pole.hpp"
#include "controller.hpp"
#include "utils.hpp"

namespace {

CartPoleObserverParams make_observer_params() {
    CartPoleObserverParams params;
    params.dt = 1e-3;
    params.A << 1.00000000e+00, 1.00000000e-03, 4.90500882e-07, 1.63500176e-10,
        0.00000000e+00, 1.00000000e+00, 9.81003529e-04, 4.90500882e-07,
        0.00000000e+00, 0.00000000e+00, 1.00001079e+00, 1.00000360e-03,
        0.00000000e+00, 0.00000000e+00, 2.15820776e-02, 1.00001079e+00;
    params.B << 5.00000082e-07, 1.00000033e-03, 1.00000180e-06, 2.00000719e-03;
    params.C << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0;
    params.L << 0.08431243, 0.02516222, 0.65990819, 0.3453686, 0.02525823,
        0.07457999, 0.34749348, 0.55260535;
    return params;
}

CartPoleController make_controller() {
    return CartPoleController{
        {.stabilizer{.x = 2.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.0},
         .swing_up{.cart_mass = 1.0,
                   .pole_mass = 0.1,
                   .pole_length = 0.5,
                   .gravity = 9.81,
                   .cart_damping = 0.0,
                   .k_e = 1.0,
                   .k_p = 0.5},
         .switching{.capture_angle = 0.2,
                    .capture_angular_velocity = 0.5,
                    .capture_force_fraction = 0.5,
                    .release_angle = 0.4,
                    .release_angular_velocity = 1.0}}};
}

CartPoleEKFParams make_ekf_params() {
    return {
        .dt = 1e-3,
        .cart_pole{.cart_mass = 1.0,
                   .pole_mass = 0.1,
                   .pole_length = 0.5,
                   .gravity = 9.81,
                   .cart_damping = 0.0},
        .Q = 1e-2 * Eigen::Matrix4d::Identity(),
        .R = Eigen::Matrix2d::Identity(),
    };
}

}  // namespace

TEST_CASE("cart-pole sensor is exact without noise", "[sensor]") {
    CartPoleSensor sensor{CartPoleSensorParams{
        .position_noise_std = 0.0, .angle_noise_std = 0.0, .random_seed = 42}};
    const CartPoleState state{
        .x = 1.25, .x_dot = -0.4, .theta = -0.3, .theta_dot = 0.8};

    const auto measurement = sensor.measure(state);

    CHECK(measurement.x == Catch::Approx(state.x));
    CHECK(measurement.theta == Catch::Approx(state.theta));
}

TEST_CASE("cart-pole sensor is reproducible with a fixed seed", "[sensor]") {
    const CartPoleSensorParams params{
        .position_noise_std = 0.02, .angle_noise_std = 0.01, .random_seed = 78};
    CartPoleSensor first{params};
    CartPoleSensor second{params};
    const CartPoleState state{.x = 0.2, .theta = -0.1};

    for (int sample = 0; sample < 10; ++sample) {
        const auto first_measurement = first.measure(state);
        const auto second_measurement = second.measure(state);

        CHECK(first_measurement.x == second_measurement.x);
        CHECK(first_measurement.theta == second_measurement.theta);
    }
}

TEST_CASE("cart-pole observer converges without measurement noise",
          "[observer]") {
    CartPoleObserver observer{make_observer_params()};
    observer.reset({.x = 0.2, .x_dot = 0.5, .theta = -0.1, .theta_dot = -0.5});
    const CartPoleMeasurement equilibrium_measurement{.x = 0.0, .theta = 0.0};

    for (int step = 0; step < 3000; ++step) {
        observer.update(equilibrium_measurement, 0.0);
    }

    CHECK(observer.state().x == Catch::Approx(0.0).margin(1e-5));
    CHECK(observer.state().x_dot == Catch::Approx(0.0).margin(1e-5));
    CHECK(observer.state().theta == Catch::Approx(0.0).margin(1e-5));
    CHECK(observer.state().theta_dot == Catch::Approx(0.0).margin(1e-5));
}

TEST_CASE("EKF reset restores state and covariance", "[ekf]") {
    CartPoleEKF ekf{make_ekf_params()};
    CartPoleEKF::StateCovMatrix initial_covariance
        = CartPoleEKF::StateCovMatrix::Zero();
    initial_covariance.diagonal() << 1.0, 2.0, 3.0, 4.0;

    ekf.reset({.state{.x = 0.5,
                      .x_dot = -0.4,
                      .theta = std::numbers::pi + 0.2,
                      .theta_dot = 0.3},
               .covariance = initial_covariance});

    CHECK(ekf.state().x == Catch::Approx(0.5));
    CHECK(ekf.state().x_dot == Catch::Approx(-0.4));
    CHECK(ekf.state().theta
          == Catch::Approx(-std::numbers::pi + 0.2));
    CHECK(ekf.state().theta_dot == Catch::Approx(0.3));
    CHECK(ekf.covariance().isApprox(initial_covariance));
}

TEST_CASE("EKF prediction propagates state and covariance", "[ekf]") {
    const CartPoleEKFParams params = make_ekf_params();
    CartPoleEKF ekf{params};
    const CartPoleEKF::StateCovMatrix initial_covariance
        = 2.0 * CartPoleEKF::StateCovMatrix::Identity();
    ekf.reset({.state{}, .covariance = initial_covariance});

    CartPoleEKF::StateTransMatrix phi
        = CartPoleEKF::StateTransMatrix::Zero();
    phi(0, 1) = 1.0;
    phi(1, 2) = params.cart_pole.pole_mass * params.cart_pole.gravity
                / params.cart_pole.cart_mass;
    phi(2, 3) = 1.0;
    phi(3, 2) = (params.cart_pole.gravity + phi(1, 2))
                / params.cart_pole.pole_length;
    const CartPoleEKF::StateTransMatrix transition
        = CartPoleEKF::StateTransMatrix::Identity() + params.dt * phi;
    const CartPoleEKF::StateCovMatrix expected_covariance
        = transition * initial_covariance * transition.transpose() + params.Q;

    ekf.predict(0.0);

    CHECK(ekf.state().x == Catch::Approx(0.0));
    CHECK(ekf.state().x_dot == Catch::Approx(0.0));
    CHECK(ekf.state().theta == Catch::Approx(0.0));
    CHECK(ekf.state().theta_dot == Catch::Approx(0.0));
    CHECK(ekf.covariance().isApprox(expected_covariance, 1e-12));
}

TEST_CASE("EKF correction uses the wrapped angle innovation", "[ekf]") {
    CartPoleEKF ekf{make_ekf_params()};
    ekf.reset({.state{.x = 1.0,
                      .x_dot = 0.4,
                      .theta = 3.0,
                      .theta_dot = -0.2},
               .covariance = CartPoleEKF::StateCovMatrix::Identity()});
    const CartPoleMeasurement measurement{.x = 0.0, .theta = -3.1};
    const double wrapped_angle_innovation = 2.0 * std::numbers::pi - 6.1;
    CartPoleEKF::StateCovMatrix expected_covariance
        = CartPoleEKF::StateCovMatrix::Identity();
    expected_covariance(0, 0) = 0.5;
    expected_covariance(2, 2) = 0.5;

    ekf.correct(measurement);

    CHECK(ekf.state().x == Catch::Approx(0.5));
    CHECK(ekf.state().x_dot == Catch::Approx(0.4));
    CHECK(ekf.state().theta
          == Catch::Approx(3.0 + 0.5 * wrapped_angle_innovation));
    CHECK(ekf.state().theta_dot == Catch::Approx(-0.2));
    CHECK(ekf.covariance().isApprox(expected_covariance, 1e-12));
}

TEST_CASE("EKF converges along a noisy nonlinear trajectory", "[ekf]") {
    CartPoleEKFParams ekf_params = make_ekf_params();
    ekf_params.Q.diagonal() << 1e-7, 1e-9, 1e-7, 1e-9;
    ekf_params.R = 4e-6 * Eigen::Matrix2d::Identity();

    CartPole plant{ekf_params.cart_pole};
    plant.reset({.x = 0.0, .x_dot = 0.0, .theta = 3.0, .theta_dot = 0.1});
    CartPoleSensor sensor{{.position_noise_std = 2e-3,
                           .angle_noise_std = 2e-3,
                           .random_seed = 78}};
    CartPoleEKF ekf{ekf_params};
    CartPoleEKF::StateCovMatrix initial_covariance
        = CartPoleEKF::StateCovMatrix::Zero();
    initial_covariance.diagonal() << 1.0, 10.0, 1.0, 10.0;
    ekf.reset({.state{.x = 0.5,
                      .x_dot = -1.0,
                      .theta = 2.5,
                      .theta_dot = -0.5},
               .covariance = initial_covariance});

    constexpr int simulation_steps = 10'000;
    constexpr int evaluation_steps = 2'000;
    double squared_x_error{};
    double squared_x_dot_error{};
    double squared_theta_error{};
    double squared_theta_dot_error{};

    for (int step = 0; step < simulation_steps; ++step) {
        const double time = step * ekf_params.dt;
        const double force = 2.0 * std::sin(0.7 * time)
                             + 0.5 * std::sin(2.3 * time);

        ekf.correct(sensor.measure(plant.state()));
        ekf.predict(force);
        plant.step(force, ekf_params.dt);

        if (step >= simulation_steps - evaluation_steps) {
            const CartPoleState& actual = plant.state();
            const CartPoleState& estimated = ekf.state();
            squared_x_error += std::pow(actual.x - estimated.x, 2);
            squared_x_dot_error += std::pow(actual.x_dot - estimated.x_dot, 2);
            squared_theta_error
                += std::pow(wrap_to_pi(actual.theta - estimated.theta), 2);
            squared_theta_dot_error
                += std::pow(actual.theta_dot - estimated.theta_dot, 2);
        }
    }

    const auto rmse = [](double squared_error) {
        return std::sqrt(squared_error / evaluation_steps);
    };
    CHECK(rmse(squared_x_error) < 2e-3);
    CHECK(rmse(squared_x_dot_error) < 5e-3);
    CHECK(rmse(squared_theta_error) < 2e-3);
    CHECK(rmse(squared_theta_dot_error) < 5e-3);
}

TEST_CASE("stabilizer uses the estimated state", "[cart_pole_controller]") {
    auto controller = make_controller();
    const CartPoleState estimated_state{.x = 0.5};

    const auto result = controller.compute(estimated_state, 0.0, 10.0);

    REQUIRE(result.mode == ControllerMode::Stabilize);
    CHECK(result.force == Catch::Approx(-1.0));
}
