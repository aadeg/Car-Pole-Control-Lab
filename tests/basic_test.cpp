#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <iostream>

#include "cart_pole.hpp"
#include "catch2/catch_approx.hpp"
#include "controller.hpp"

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