#include "config.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>
#include <string_view>

namespace {

std::string valid_config() {
    return R"toml(
[simulation]
dt = 0.001

[telemetry]
dt = 0.01
history = 10.0

[plant]
cart_mass = 1.0
pole_mass = 0.1
pole_length = 0.5
gravity = 9.81
cart_damping = 0.0

[plant.initial_state]
x = 0.0
x_dot = 0.0
theta = 3.14
theta_dot = 0.1

[sensor]
random_seed = 78
position_noise_std = 2e-3
angle_noise_std = 2e-3

[controller.stabilizer]
x = -3.1
x_dot = -4.3
theta = 38.2
theta_dot = 8.3

[controller.swing_up]
cart_mass = 1.1
pole_mass = 0.11
pole_length = 0.55
gravity = 9.8
cart_damping = 0.1
k_e = 3.0
k_p = 1.0

[controller.switching]
capture_angle_deg = 20.0
capture_angular_velocity = 1.0
capture_force_fraction = 0.7
release_angle_deg = 45.0
release_angular_velocity = 2.0

[actuator]
force_limit = 5.0

[ekf]
dt = 0.001
cart_mass = 1.2
pole_mass = 0.12
pole_length = 0.6
gravity = 9.7
cart_damping = 0.05
Q = [
    [1e-2, 0, 0, 0],
    [0, 1e-2, 0, 0],
    [0, 0, 1e-2, 0],
    [0, 0, 0, 0]
]
R = [
    [5e-1, 0],
    [0, 4e-1]
]

[ekf.initial_state]
x = 0.4
x_dot = -0.8
theta = 3.1
theta_dot = 0.2
P0 = [
    [1e-1, 0, 0, 0],
    [0, 1e-1, 0, 0],
    [0, 0, 1e-1, 0],
    [0, 0, 0, 0]
]
)toml";
}

std::string replace_once(std::string input, std::string_view old_value,
                         std::string_view new_value) {
    const auto position = input.find(old_value);
    REQUIRE(position != std::string::npos);
    input.replace(position, old_value.size(), new_value);
    return input;
}

std::string replace_once_after(std::string input, std::string_view anchor,
                               std::string_view old_value,
                               std::string_view new_value) {
    const auto anchor_position = input.find(anchor);
    REQUIRE(anchor_position != std::string::npos);

    const auto value_position = input.find(old_value, anchor_position);
    REQUIRE(value_position != std::string::npos);
    input.replace(value_position, old_value.size(), new_value);
    return input;
}

class TemporaryConfigFile {
   public:
    explicit TemporaryConfigFile(std::string_view contents) {
        static unsigned int counter = 0;
        const auto timestamp
            = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path()
                / ("inverted_pendulum_config_" + std::to_string(timestamp) + "_"
                   + std::to_string(counter++) + ".toml");

        std::ofstream output{path_};
        REQUIRE(output.is_open());
        output << contents;
        REQUIRE(output.good());
    }

    TemporaryConfigFile(const TemporaryConfigFile&) = delete;
    TemporaryConfigFile& operator=(const TemporaryConfigFile&) = delete;

    ~TemporaryConfigFile() {
        std::error_code error;
        std::filesystem::remove(path_, error);
    }

    [[nodiscard]] std::string path() const { return path_.string(); }

   private:
    std::filesystem::path path_;
};

auto parse(std::string_view contents) {
    TemporaryConfigFile file{contents};
    return parse_config(file.path());
}

}  // namespace

TEST_CASE("configuration parser decodes a valid file", "[config]") {
    const auto result = parse(valid_config());

    REQUIRE(result);
    CHECK(result->simulation.dt == Catch::Approx(0.001));
    CHECK(result->telemetry.dt == Catch::Approx(0.01));
    CHECK(result->telemetry.history == Catch::Approx(10.0));
    CHECK(result->plant_params.cart_mass == Catch::Approx(1.0));
    CHECK(result->plant_params.pole_mass == Catch::Approx(0.1));
    CHECK(result->controller.stabilizer.theta == Catch::Approx(38.2));
    CHECK(result->controller.swing_up.cart_mass == Catch::Approx(1.1));
    CHECK(result->controller.swing_up.k_e == Catch::Approx(3.0));
    CHECK(result->controller.switching.capture_angle
          == Catch::Approx(20.0 * std::numbers::pi / 180.0));
    CHECK(result->controller.switching.release_angle
          == Catch::Approx(45.0 * std::numbers::pi / 180.0));
    CHECK(result->actuator.force_limit == Catch::Approx(5.0));
    CHECK(result->ekf.dt == Catch::Approx(0.001));
    CHECK(result->ekf.cart_pole.cart_mass == Catch::Approx(1.2));
    CHECK(result->ekf.cart_pole.pole_mass == Catch::Approx(0.12));
    CHECK(result->ekf.cart_pole.pole_length == Catch::Approx(0.6));
    CHECK(result->ekf.cart_pole.gravity == Catch::Approx(9.7));
    CHECK(result->ekf.cart_pole.cart_damping == Catch::Approx(0.05));
    CHECK(result->ekf.Q(0, 0) == Catch::Approx(1e-2));
    CHECK(result->ekf.Q(3, 3) == Catch::Approx(0.0));
    CHECK(result->ekf.R(0, 0) == Catch::Approx(5e-1));
    CHECK(result->ekf.R(1, 1) == Catch::Approx(4e-1));
    CHECK(result->ekf_initial_state.state.x == Catch::Approx(0.4));
    CHECK(result->ekf_initial_state.state.x_dot == Catch::Approx(-0.8));
    CHECK(result->ekf_initial_state.state.theta == Catch::Approx(3.1));
    CHECK(result->ekf_initial_state.state.theta_dot == Catch::Approx(0.2));
    CHECK(result->ekf_initial_state.covariance(0, 0) == Catch::Approx(1e-1));
    CHECK(result->ekf_initial_state.covariance(3, 3) == Catch::Approx(0.0));
}

TEST_CASE("configuration parser reports syntax errors", "[config]") {
    const auto result = parse("[simulation\ndt = 0.001\n");

    REQUIRE_FALSE(result);
    CHECK(result.error().category == ConfigErrorType::FileParseError);
}

TEST_CASE("configuration parser reports a missing value", "[config]") {
    const auto contents = replace_once(valid_config(), "dt = 0.001\n", "");

    const auto result = parse(contents);

    REQUIRE_FALSE(result);
    CHECK(result.error().category == ConfigErrorType::MissingValue);
    CHECK(result.error().path == "simulation.dt");
}

TEST_CASE("configuration parser reports an invalid type", "[config]") {
    const auto contents
        = replace_once(valid_config(), "dt = 0.001", "dt = \"fast\"");

    const auto result = parse(contents);

    REQUIRE_FALSE(result);
    CHECK(result.error().category == ConfigErrorType::InvalidType);
    CHECK(result.error().path == "simulation.dt");
}

TEST_CASE("configuration validator accepts telemetry at simulation rate",
          "[config]") {
    const auto contents
        = replace_once(valid_config(), "dt = 0.01", "dt = 0.001");

    const auto result = parse(contents);

    REQUIRE(result);
    CHECK(result->telemetry.dt == Catch::Approx(result->simulation.dt));
}

TEST_CASE("configuration validator rejects invalid simulation and telemetry",
          "[config]") {
    SECTION("simulation step is not positive") {
        const auto contents
            = replace_once(valid_config(), "dt = 0.001", "dt = 0.0");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "simulation.dt");
    }

    SECTION("simulation step is too small") {
        const auto contents
            = replace_once(valid_config(), "dt = 0.001", "dt = 9.99999e-4");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "simulation.dt");
    }

    SECTION("telemetry step is shorter than simulation step") {
        const auto contents
            = replace_once(valid_config(), "dt = 0.01", "dt = 0.0001");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "telemetry.dt");
    }

    SECTION("telemetry history is shorter than one telemetry step") {
        const auto contents
            = replace_once(valid_config(), "history = 10.0", "history = 0.001");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "telemetry.history");
    }
}

TEST_CASE("configuration validator rejects non finite telemetry parameters") {
    SECTION("telemetry step is infinite") {
        const auto contents
            = replace_once(valid_config(), "dt = 0.01", "dt = inf");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "telemetry.dt");
    }
    SECTION("telemetry step is nan") {
        const auto contents
            = replace_once(valid_config(), "dt = 0.01", "dt = nan");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "telemetry.dt");
    }
    SECTION("telemetry history is infinite") {
        const auto contents
            = replace_once(valid_config(), "history = 10.0", "history = inf");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "telemetry.history");
    }
    SECTION("telemetry history is nan") {
        const auto contents
            = replace_once(valid_config(), "history = 10.0", "history = nan");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "telemetry.history");
    }
}

TEST_CASE("configuration reader rejects non-finite numeric values", "[config]") {
    SECTION("NaN stabilizer gain") {
        const auto result = parse(replace_once_after(
            valid_config(), "[controller.stabilizer]", "x = -3.1", "x = nan"));
        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "controller.stabilizer.x");
    }

    SECTION("infinite EKF initial position") {
        const auto result = parse(replace_once_after(
            valid_config(), "[ekf.initial_state]", "x = 0.4", "x = inf"));
        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.initial_state.x");
    }

    SECTION("infinite covariance coefficient") {
        const auto result = parse(replace_once_after(
            valid_config(), "R = [", "[0, 4e-1]", "[0, inf]"));
        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.R");
        CHECK(result.error().reason.find("(1,1)") != std::string::npos);
    }
}

TEST_CASE("configuration reader preserves the first error", "[config]") {
    auto contents = replace_once_after(
        valid_config(), "[controller.stabilizer]", "x = -3.1", "x = nan");
    contents = replace_once(contents, "Q = [", "unused_Q = [");
    const auto result = parse(contents);

    REQUIRE_FALSE(result);
    CHECK(result.error().category == ConfigErrorType::InvalidValue);
    CHECK(result.error().path == "controller.stabilizer.x");
}

TEST_CASE("configuration validator rejects invalid physical parameters",
          "[config]") {
    SECTION("plant mass is not positive") {
        const auto contents = replace_once(valid_config(), "cart_mass = 1.0",
                                           "cart_mass = 0.0");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "plant.cart_mass");
    }

    SECTION("controller damping is negative") {
        const auto contents = replace_once(valid_config(), "cart_damping = 0.1",
                                           "cart_damping = -0.1");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "controller.swing_up.cart_damping");
    }
}

TEST_CASE("configuration validator rejects invalid switching parameters",
          "[config]") {
    SECTION("capture force fraction exceeds one") {
        const auto contents
            = replace_once(valid_config(), "capture_force_fraction = 0.7",
                           "capture_force_fraction = 1.1");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path
              == "controller.switching.capture_force_fraction");
    }

    SECTION("release angle is not greater than capture angle") {
        const auto contents
            = replace_once(valid_config(), "release_angle_deg = 45.0",
                           "release_angle_deg = 20.0");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path == "controller.switching.release_angle_deg");
    }

    SECTION("release velocity is not greater than capture velocity") {
        const auto contents
            = replace_once(valid_config(), "release_angular_velocity = 2.0",
                           "release_angular_velocity = 1.0");
        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().path
              == "controller.switching.release_angular_velocity");
    }
}

TEST_CASE("configuration validator rejects a non-positive force limit",
          "[config]") {
    const auto contents = replace_once(valid_config(), "force_limit = 5.0",
                                       "force_limit = 0.0");

    const auto result = parse(contents);

    REQUIRE_FALSE(result);
    CHECK(result.error().category == ConfigErrorType::InvalidValue);
    CHECK(result.error().path == "actuator.force_limit");
}

TEST_CASE("configuration validator rejects invalid EKF parameters",
          "[config]") {
    SECTION("EKF step is not positive") {
        const auto contents = replace_once_after(valid_config(), "[ekf]",
                                                 "dt = 0.001", "dt = 0.0");

        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.dt");
    }

    SECTION("EKF step differs from simulation step") {
        const auto contents = replace_once_after(valid_config(), "[ekf]",
                                                 "dt = 0.001", "dt = 0.002");

        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.dt");
    }

    SECTION("EKF physical parameter is not positive") {
        const auto contents = replace_once_after(
            valid_config(), "[ekf]", "pole_length = 0.6", "pole_length = 0.0");

        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.pole_length");
    }

    SECTION("process covariance is not positive semidefinite") {
        const auto contents = replace_once_after(
            valid_config(), "[ekf]", "[1e-2, 0, 0, 0]", "[-1e-2, 0, 0, 0]");

        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.Q");
    }

    SECTION("measurement covariance is not positive definite") {
        const auto contents = replace_once_after(valid_config(), "[ekf]",
                                                 "[0, 4e-1]", "[0, 0]");

        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.R");
    }

    SECTION("initial covariance is not symmetric") {
        const auto contents
            = replace_once_after(valid_config(), "[ekf.initial_state]",
                                 "[0, 1e-1, 0, 0]", "[1e-2, 1e-1, 0, 0]");

        const auto result = parse(contents);

        REQUIRE_FALSE(result);
        CHECK(result.error().category == ConfigErrorType::InvalidValue);
        CHECK(result.error().path == "ekf.initial_state.P0");
    }
}
