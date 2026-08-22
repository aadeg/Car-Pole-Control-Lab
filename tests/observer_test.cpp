#include "observer.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "cart_pole.hpp"
#include "controller.hpp"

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

TEST_CASE("stabilizer uses the estimated state", "[cart_pole_controller]") {
    auto controller = make_controller();
    const CartPoleState real_state{};
    const CartPoleState estimated_state{.x = 0.5};

    const auto result
        = controller.compute(real_state, estimated_state, 0.0, 10.0);

    REQUIRE(result.mode == ControllerMode::Stabilize);
    CHECK(result.force == Catch::Approx(-1.0));
}
