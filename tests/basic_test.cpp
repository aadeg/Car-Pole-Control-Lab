#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <iostream>
#include <numbers>

#include "cart_pole.hpp"
#include "catch2/catch_approx.hpp"
#include "controller.hpp"
#include "statistics.hpp"

namespace {

static constexpr EnergySwingUpControllerParams swing_up_params{
    .cart_mass = 1.0,
    .pole_mass = 0.1,
    .pole_length = 0.5,
    .gravity = 9.81,
    .cart_damping = 0.2,
    .k_e = 3.0,
    .k_p = 1.5,
};

CartPoleController make_cart_pole_controller() {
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

TEST_CASE("basic sanity check") { REQUIRE(1 + 1 == 2); }

// Cart Pole
TEST_CASE("cart pole remains still at unstable equilibrium", "[cart_pole]") {
    CartPole cart_pole({.cart_mass = 1.0,
                        .pole_mass = 0.1,
                        .pole_length = 0.5,
                        .gravity = 9.81,
                        .cart_damping = 0.0});

    cart_pole.reset({.x = 0.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.0});
    cart_pole.step(0.0, 0.01);

    REQUIRE(cart_pole.state().x == Catch::Approx(0.0));
    REQUIRE(cart_pole.state().x_dot == Catch::Approx(0.0));
    REQUIRE(cart_pole.state().theta == Catch::Approx(0.0));
    REQUIRE(cart_pole.state().theta_dot == Catch::Approx(0.0));
}

TEST_CASE("cart pole remains still at stable equilibrium", "[cart_pole]") {
    CartPole cart_pole({.cart_mass = 1.0,
                        .pole_mass = 0.1,
                        .pole_length = 0.5,
                        .gravity = 9.81,
                        .cart_damping = 0.0});

    cart_pole.reset({.x = 0.0, .x_dot = 0.0, .theta = M_PI, .theta_dot = 0.0});
    cart_pole.step(0.0, 0.01);

    REQUIRE(cart_pole.state().x == Catch::Approx(0.0).margin(1e-10));
    REQUIRE(cart_pole.state().x_dot == Catch::Approx(0.0).margin(1e-10));
    REQUIRE(cart_pole.state().theta == Catch::Approx(M_PI).margin(1e-10));
    REQUIRE(cart_pole.state().theta_dot == Catch::Approx(0.0).margin(1e-10));
}

TEST_CASE("cart pole perturbation in up position", "[cart_pole]") {
    CartPole cart_pole({.cart_mass = 1.0,
                        .pole_mass = 0.1,
                        .pole_length = 0.5,
                        .gravity = 9.81,
                        .cart_damping = 0.0});

    cart_pole.reset({.x = 0.0, .x_dot = 0.0, .theta = 0.01, .theta_dot = 0.0});
    cart_pole.step(0.0, 0.01);

    REQUIRE(cart_pole.state().theta_dot > 0.0);
}

TEST_CASE("cart pole perturbation in down position", "[cart_pole]") {
    CartPole cart_pole({.cart_mass = 1.0,
                        .pole_mass = 0.1,
                        .pole_length = 0.5,
                        .gravity = 9.81,
                        .cart_damping = 0.0});

    cart_pole.reset(
        {.x = 0.0, .x_dot = 0.0, .theta = M_PI - 0.01, .theta_dot = 0.0});
    cart_pole.step(0.0, 0.01);

    REQUIRE(cart_pole.state().theta_dot > 0.0);
}

TEST_CASE("cart pole force sign check", "[cart_pole]") {
    CartPole cart_pole({.cart_mass = 1.0,
                        .pole_mass = 0.1,
                        .pole_length = 0.5,
                        .gravity = 9.81,
                        .cart_damping = 0.0});

    cart_pole.reset({.x = 0.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.0});
    cart_pole.step(0.1, 0.01);

    REQUIRE(cart_pole.state().x_dot > 0.0);
    REQUIRE(cart_pole.state().theta_dot > 0.0);
}

// StateFeedbackController
TEST_CASE("controller force when state is equals to reference",
          "[controller]") {
    double x_ref = 1.0;
    CartPoleState state{
        .x = x_ref, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.0};

    StateFeedbackController ctrl{
        {.x = -100.0, .x_dot = -310.0, .theta = 2300.0, .theta_dot = 270.0}};

    double force = ctrl.compute_force(state, x_ref);
    REQUIRE(force == Catch::Approx(0.0));
}

// EnergySwingUpController
TEST_CASE("energy swing-up controller computes the pole energy",
          "[energy_swing_up_controller]") {
    const EnergySwingUpController ctrl{swing_up_params};
    const double target_energy = swing_up_params.pole_mass
                                 * swing_up_params.gravity
                                 * swing_up_params.pole_length;

    SECTION("upright equilibrium has the target energy") {
        const auto result = ctrl.compute({}, 0.0);

        REQUIRE(result.energy_target == Catch::Approx(target_energy));
        REQUIRE(result.energy == Catch::Approx(target_energy));
        REQUIRE(result.cart_acc_target == Catch::Approx(0.0));
        REQUIRE(result.force == Catch::Approx(0.0));
    }

    SECTION("downward equilibrium has negative target energy") {
        const CartPoleState state{
            .x = 0.0,
            .x_dot = 0.0,
            .theta = std::numbers::pi,
            .theta_dot = 0.0,
        };
        const auto result = ctrl.compute(state, 0.0);

        REQUIRE(result.energy_target == Catch::Approx(target_energy));
        REQUIRE(result.energy == Catch::Approx(-target_energy));
        REQUIRE(result.cart_acc_target == Catch::Approx(0.0));
        REQUIRE(result.force == Catch::Approx(0.0).margin(1e-12));
    }

    SECTION("angular velocity contributes kinetic energy") {
        const double theta_dot = 2.0;
        const CartPoleState state{
            .x = 0.0,
            .x_dot = 0.0,
            .theta = std::numbers::pi / 2.0,
            .theta_dot = theta_dot,
        };
        const double expected_energy
            = 0.5 * swing_up_params.pole_mass * swing_up_params.pole_length
              * swing_up_params.pole_length * theta_dot * theta_dot;

        const auto result = ctrl.compute(state, 0.0);

        REQUIRE(result.energy == Catch::Approx(expected_energy));
    }
}

TEST_CASE("energy swing-up controller applies cart position correction",
          "[energy_swing_up_controller]") {
    const EnergySwingUpController ctrl{swing_up_params};
    const CartPoleState state{
        .x = -0.5,
        .x_dot = 0.0,
        .theta = std::numbers::pi,
        .theta_dot = 0.0,
    };
    const double x_ref = 1.0;

    const auto result = ctrl.compute(state, x_ref);

    REQUIRE(result.cart_acc_target
            == Catch::Approx(swing_up_params.k_p * (x_ref - state.x)));
}

TEST_CASE("energy swing-up force realizes the target cart acceleration",
          "[energy_swing_up_controller]") {
    const CartPoleParams plant_params{
        .cart_mass = swing_up_params.cart_mass,
        .pole_mass = swing_up_params.pole_mass,
        .pole_length = swing_up_params.pole_length,
        .gravity = swing_up_params.gravity,
        .cart_damping = swing_up_params.cart_damping,
    };
    const CartPoleState initial_state{
        .x = 0.4,
        .x_dot = -0.3,
        .theta = 1.1,
        .theta_dot = 0.8,
    };
    const double x_ref = -0.2;
    const double dt = 1e-3;
    const EnergySwingUpController ctrl{swing_up_params};
    CartPole cart_pole{plant_params};
    cart_pole.reset(initial_state);

    const auto result = ctrl.compute(initial_state, x_ref);
    cart_pole.step(result.force, dt);
    const double cart_acceleration
        = (cart_pole.state().x_dot - initial_state.x_dot) / dt;

    REQUIRE(cart_acceleration
            == Catch::Approx(result.cart_acc_target).epsilon(1e-12));
}

TEST_CASE("cart pole controller starts in swing-up mode",
          "[cart_pole_controller]") {
    auto ctrl = make_cart_pole_controller();

    REQUIRE(ctrl.get_mode() == ControllerMode::SwingUp);
}

TEST_CASE("cart pole controller captures only inside the capture region",
          "[cart_pole_controller]") {
    constexpr double force_limit = 10.0;
    constexpr double x_ref = 0.0;

    SECTION("captures when all guards are satisfied") {
        auto ctrl = make_cart_pole_controller();
        const CartPoleState state{
            .x = 0.5, .x_dot = 0.0, .theta = 0.1, .theta_dot = 0.2};

        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::Stabilize);
        REQUIRE(ctrl.get_mode() == ControllerMode::Stabilize);
        REQUIRE(result.force == Catch::Approx(-1.0));
    }

    SECTION("does not capture when the angle is too large") {
        auto ctrl = make_cart_pole_controller();
        const CartPoleState state{
            .x = 0.0, .x_dot = 0.0, .theta = 0.21, .theta_dot = 0.0};

        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::SwingUp);
    }

    SECTION("does not capture when angular velocity is too large") {
        auto ctrl = make_cart_pole_controller();
        const CartPoleState state{
            .x = 0.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.51};

        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::SwingUp);
    }

    SECTION("does not capture without sufficient actuator margin") {
        auto ctrl = make_cart_pole_controller();
        const CartPoleState state{
            .x = 3.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 0.0};

        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::SwingUp);
    }

    SECTION("uses the wrapped pole angle for the capture guard") {
        auto ctrl = make_cart_pole_controller();
        const CartPoleState state{.x = 0.0,
                                  .x_dot = 0.0,
                                  .theta = 2.0 * std::numbers::pi + 0.1,
                                  .theta_dot = 0.0};

        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::Stabilize);
    }
}

TEST_CASE("cart pole controller applies hysteresis before releasing",
          "[cart_pole_controller]") {
    constexpr double force_limit = 10.0;
    constexpr double x_ref = 0.0;

    SECTION("stays in stabilize mode between capture and release bounds") {
        auto ctrl = make_cart_pole_controller();
        REQUIRE(ctrl.compute({}, {}, x_ref, force_limit).mode
                == ControllerMode::Stabilize);

        const CartPoleState state{
            .x = 0.0, .x_dot = 0.0, .theta = 0.3, .theta_dot = 0.75};
        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::Stabilize);
    }

    SECTION("releases when the pole angle exceeds the release bound") {
        auto ctrl = make_cart_pole_controller();
        REQUIRE(ctrl.compute({}, {}, x_ref, force_limit).mode
                == ControllerMode::Stabilize);

        const CartPoleState state{
            .x = 0.0, .x_dot = 0.0, .theta = 0.41, .theta_dot = 0.0};
        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::SwingUp);
    }

    SECTION("releases when angular velocity exceeds the release bound") {
        auto ctrl = make_cart_pole_controller();
        REQUIRE(ctrl.compute({}, {}, x_ref, force_limit).mode
                == ControllerMode::Stabilize);

        const CartPoleState state{
            .x = 0.0, .x_dot = 0.0, .theta = 0.0, .theta_dot = 1.01};
        const auto result = ctrl.compute(state, state, x_ref, force_limit);

        REQUIRE(result.mode == ControllerMode::SwingUp);
    }
}

TEST_CASE("cart pole controller reset restores swing-up mode",
          "[cart_pole_controller]") {
    auto ctrl = make_cart_pole_controller();
    REQUIRE(ctrl.compute({}, {}, 0.0, 10.0).mode == ControllerMode::Stabilize);

    ctrl.reset();

    REQUIRE(ctrl.get_mode() == ControllerMode::SwingUp);
}

TEST_CASE("RMSE correctly computed", "[statistics]") {
    SECTION("initial RMSE is zero") {
        RMSEStatistic rmse;
        REQUIRE(rmse.get() == Catch::Approx(0.0));
    }

    SECTION("computing with a single negative error sample") {
        RMSEStatistic rmse;
        rmse.update(-1.0);
        REQUIRE(rmse.get() == Catch::Approx(1.0));
    }

    SECTION("computing with a single positive error sample") {
        RMSEStatistic rmse;
        rmse.update(1.0);
        REQUIRE(rmse.get() == Catch::Approx(1.0));
    }

    SECTION("computing with no error sample") {
        RMSEStatistic rmse;
        rmse.update(0.0);
        REQUIRE(rmse.get() == Catch::Approx(0.0));
    }

    SECTION("computing with multiple zero error samples") {
        RMSEStatistic rmse;
        for (std::size_t i = 0; i < 5; ++i) {
            rmse.update(0.0);
        }
        REQUIRE(rmse.get() == Catch::Approx(0.0));
    }

    SECTION("computing with constant error samples") {
        RMSEStatistic rmse;
        for (std::size_t i = 0; i < 5; ++i) {
            rmse.update(-1.0);
        }
        REQUIRE(rmse.get() == Catch::Approx(1.0));
    }
}