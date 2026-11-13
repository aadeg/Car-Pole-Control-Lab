#include "config.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <iostream>
#include <numbers>
#include <sstream>
#include <string>
#include <string_view>
#include <toml++/toml.hpp>

#include "cart_pole.hpp"
#include "controller.hpp"
#include "observer.hpp"
#include "tl/expected.hpp"

namespace {

class ConfigReader {
   public:
    explicit ConfigReader(const toml::table& tbl) : table_(tbl) {}

    template <class T>
    T require(std::string_view path) {
        if (error_) {
            return T{};
        }

        const auto node = table_.at_path(path);
        if (!node) {
            error_ = ConfigError{.category = ConfigErrorType::MissingValue,
                                 .path = std::string{path},
                                 .reason = "required value is missing"};
            return T{};
        }

        const auto value = node.value<T>();
        if (!value) {
            error_ = ConfigError{.category = ConfigErrorType::InvalidType,
                                 .path = std::string{path},
                                 .reason = "value has an invalid type"};
            return T{};
        }

        return *value;
    }

    template <class Scalar, int Rows, int Cols>
    Eigen::Matrix<Scalar, Rows, Cols> require_matrix(std::string_view path) {
        const auto node = table_.at_path(path);
        if (!node) {
            error_ = ConfigError{.category = ConfigErrorType::MissingValue,
                                 .path = std::string{path},
                                 .reason = "required value is missing"};
            return {};
        }

        const toml::array* matrix = node.as_array();
        if (matrix == nullptr) {
            error_ = ConfigError{.category = ConfigErrorType::InvalidType,
                                 .path = std::string{path},
                                 .reason = "must be a matrix"};
            return {};
        }
        if (matrix->size() != Rows) {
            error_ = ConfigError{
                .category = ConfigErrorType::InvalidType,
                .path = std::string{path},
                .reason = "matrix must have " + std::to_string(Rows) + " rows"};
            return {};
        }

        Eigen::Matrix<Scalar, Rows, Cols> rv;
        for (std::size_t i = 0; i < Rows; ++i) {
            const toml::array* row = (*matrix)[i].as_array();
            if (row == nullptr) {
                error_ = ConfigError{.category = ConfigErrorType::InvalidType,
                                     .path = std::string{path},
                                     .reason = "must be a matrix"};
                return {};
            }
            if (row->size() != Cols) {
                error_ = ConfigError{
                    .category = ConfigErrorType::InvalidType,
                    .path = std::string{path},
                    .reason
                    = "matrix must have " + std::to_string(Cols) + " columns"};
                return {};
            }
            for (std::size_t j = 0; j < Cols; ++j) {
                const auto value = (*row)[j].value<Scalar>();
                if (!value) {
                    error_ = ConfigError{
                        .category = ConfigErrorType::InvalidType,
                        .path = std::string{path},
                        .reason = "matrix element has an invalid type"};
                    return {};
                }
                rv(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j))
                    = *value;
            }
        }

        return rv;
    }

    [[nodiscard]] tl::expected<void, ConfigError> finish() const {
        if (error_) {
            return tl::unexpected(*error_);
        }
        return {};
    }

   private:
    const toml::table& table_;
    std::optional<ConfigError> error_{std::nullopt};
};

class ConfigValidator {
   private:
    template <class F>
    void ensure(F&& pred, std::string_view path, std::string_view reason) {
        if (error_) {
            return;
        }

        if (!pred()) {
            error_ = ConfigError{.category = ConfigErrorType::InvalidValue,
                                 .path = std::string(path),
                                 .reason = std::string(reason)};
        }
    }

   public:
    template <class T>
    void ensure_positive(T value, std::string_view path,
                         std::string_view reason) {
        ensure([&value]() { return value > 0; }, path, reason);
    }

    template <class T>
    void ensure_non_negative(T value, std::string_view path,
                             std::string_view reason) {
        ensure([&value]() { return value >= 0; }, path, reason);
    }

    template <class T>
    void ensure_greater(T lhs, T rhs, std::string_view path,
                        std::string_view reason) {
        ensure([&lhs, &rhs]() { return lhs > rhs; }, path, reason);
    }

    template <class T>
    void ensure_greater_equal(T lhs, T rhs, std::string_view path,
                              std::string_view reason) {
        ensure([&lhs, &rhs]() { return lhs >= rhs; }, path, reason);
    }

    template <class T>
    void ensure_between_equal(T value, T min, T max, std::string_view path,
                              std::string_view reason) {
        ensure([&value, &min, &max]() { return value >= min && value <= max; },
               path, reason);
    }

    template <class T>
    void ensure_equal(T lhs, T rhs, std::string_view path,
                      std::string_view reason) {
        ensure([&lhs, &rhs]() { return lhs == rhs; }, path, reason);
    }

    template <class T>
    void ensure_finite(T value, std::string_view path,
                       std::string_view reason) {
        ensure([&value]() { return std::isfinite(value); }, path, reason);
    }

    template <class T>
    void ensure_pos_semidef_matrix(const T& matrix, std::string_view path,
                                   std::string_view reason) {
        ensure(
            [&matrix] {
                // check if is symmetric
                if (!matrix.isApprox(matrix.transpose())) {
                    return false;
                }

                // computing eigenvalues
                Eigen::SelfAdjointEigenSolver<T> solver(matrix);
                if (solver.info() != Eigen::Success) {
                    return false;
                }

                // eigenvalues are sorted in increasing order
                // so we check only the first eigenvalue
                const auto min_eigval = solver.eigenvalues()[0];
                static constexpr double tolerance = 1e-12;
                if (min_eigval < -tolerance) {
                    return false;
                }
                return true;
            },
            path, reason);
    }

    template <class T>
    void ensure_pos_def_matrix(const T& matrix, std::string_view path,
                               std::string_view reason) {
        ensure(
            [&matrix] {
                // check if is symmetric
                if (!matrix.isApprox(matrix.transpose())) {
                    return false;
                }

                // computing eigenvalues
                Eigen::SelfAdjointEigenSolver<T> solver(matrix);
                if (solver.info() != Eigen::Success) {
                    return false;
                }

                // eigenvalues are sorted in increasing order
                // so we check only the first eigenvalue
                const auto min_eigval = solver.eigenvalues()[0];
                static constexpr double tolerance = 1e-12;
                if (min_eigval <= tolerance) {
                    return false;
                }
                return true;
            },
            path, reason);
    }

    [[nodiscard]] tl::expected<void, ConfigError> finish() const {
        if (error_) {
            return tl::unexpected(*error_);
        }
        return {};
    }

   private:
    std::optional<ConfigError> error_{std::nullopt};
};

ConfigError toml_parse_error_to_config_error(const toml::parse_error& err) {
    std::stringstream ss;
    ss << "Error parsing file '" << *err.source().path << "':\n"
       << err.description() << "\n (" << err.source().begin << ")\n";
    return {.category = ConfigErrorType::FileParseError, .reason = ss.str()};
}

SimulationConfig read_simulation_config(ConfigReader& reader) {
    return {.dt = reader.require<double>("simulation.dt")};
}

TelemetryConfig read_telemetry_config(ConfigReader& reader) {
    return {.dt = reader.require<double>("telemetry.dt"),
            .history = reader.require<double>("telemetry.history")};
}

CartPoleParams read_plant_config(ConfigReader& reader) {
    return {.cart_mass = reader.require<double>("plant.cart_mass"),
            .pole_mass = reader.require<double>("plant.pole_mass"),
            .pole_length = reader.require<double>("plant.pole_length"),
            .gravity = reader.require<double>("plant.gravity"),
            .cart_damping = reader.require<double>("plant.cart_damping")};
}

CartPoleState read_plant_initial_state_config(ConfigReader& reader) {
    return {
        .x = reader.require<double>("plant.initial_state.x"),
        .x_dot = reader.require<double>("plant.initial_state.x_dot"),
        .theta = reader.require<double>("plant.initial_state.theta"),
        .theta_dot = reader.require<double>("plant.initial_state.theta_dot"),
    };
}

CartPoleControllerParams reader_controller_config(ConfigReader& reader) {
    static constexpr double deg_to_rad = std::numbers::pi / 180.0;
    return {
        .stabilizer.x = reader.require<double>("controller.stabilizer.x"),
        .stabilizer.x_dot
        = reader.require<double>("controller.stabilizer.x_dot"),
        .stabilizer.theta
        = reader.require<double>("controller.stabilizer.theta"),
        .stabilizer.theta_dot
        = reader.require<double>("controller.stabilizer.theta_dot"),
        .swing_up.cart_mass
        = reader.require<double>("controller.swing_up.cart_mass"),
        .swing_up.pole_mass
        = reader.require<double>("controller.swing_up.pole_mass"),
        .swing_up.pole_length
        = reader.require<double>("controller.swing_up.pole_length"),
        .swing_up.gravity
        = reader.require<double>("controller.swing_up.gravity"),
        .swing_up.cart_damping
        = reader.require<double>("controller.swing_up.cart_damping"),
        .swing_up.k_e = reader.require<double>("controller.swing_up.k_e"),
        .swing_up.k_p = reader.require<double>("controller.swing_up.k_p"),
        .switching.capture_angle
        = reader.require<double>("controller.switching.capture_angle_deg")
          * deg_to_rad,
        .switching.capture_angular_velocity = reader.require<double>(
            "controller.switching.capture_angular_velocity"),
        .switching.capture_force_fraction
        = reader.require<double>("controller.switching.capture_force_fraction"),
        .switching.release_angle
        = reader.require<double>("controller.switching.release_angle_deg")
          * deg_to_rad,
        .switching.release_angular_velocity = reader.require<double>(
            "controller.switching.release_angular_velocity"),
    };
}

ActuatorConfig reader_actuator_config(ConfigReader& reader) {
    return {.force_limit = reader.require<double>("actuator.force_limit")};
}

CartPoleSensorParams read_sensor_config(ConfigReader& reader) {
    return {
        .random_seed = reader.require<unsigned>("sensor.random_seed"),
        .position_noise_std
        = reader.require<double>("sensor.position_noise_std"),
        .angle_noise_std = reader.require<double>("sensor.angle_noise_std")};
}

CartPoleEKFParams read_ekf_config(ConfigReader& reader) {
    return {
        .dt = reader.require<double>("ekf.dt"),
        .cart_pole.cart_damping = reader.require<double>("ekf.cart_damping"),
        .cart_pole.cart_mass = reader.require<double>("ekf.cart_mass"),
        .cart_pole.pole_mass = reader.require<double>("ekf.pole_mass"),
        .cart_pole.pole_length = reader.require<double>("ekf.pole_length"),
        .cart_pole.gravity = reader.require<double>("ekf.gravity"),
        .Q = reader.require_matrix<double, 4, 4>("ekf.Q"),
        .R = reader.require_matrix<double, 2, 2>("ekf.R"),
    };
}

CartPoleEKFInitialState read_ekf_initial_state_config(ConfigReader& reader) {
    return {.state.x = reader.require<double>("ekf.initial_state.x"),
            .state.x_dot = reader.require<double>("ekf.initial_state.x_dot"),
            .state.theta = reader.require<double>("ekf.initial_state.theta"),
            .state.theta_dot
            = reader.require<double>("ekf.initial_state.theta_dot"),
            .covariance
            = reader.require_matrix<double, 4, 4>("ekf.initial_state.P0")};
}

tl::expected<AppConfig, ConfigError> decode_config(const toml::table& tbl) {
    ConfigReader reader(tbl);

    AppConfig config{
        .simulation = read_simulation_config(reader),
        .telemetry = read_telemetry_config(reader),
        .plant_params = read_plant_config(reader),
        .plant_initial_state = read_plant_initial_state_config(reader),
        .controller = reader_controller_config(reader),
        .actuator = reader_actuator_config(reader),
        .sensor = read_sensor_config(reader),
        .ekf = read_ekf_config(reader),
        .ekf_initial_state = read_ekf_initial_state_config(reader)};

    if (auto res = reader.finish(); !res) {
        return tl::unexpected(res.error());
    }
    return config;
}

void validate_telemetry_config(const AppConfig& config,
                               ConfigValidator& validator) {
    validator.ensure_finite(config.telemetry.dt, "telemetry.dt",
                            "telemetry step must be finite");
    validator.ensure_positive(config.telemetry.dt, "telemetry.dt",
                              "telemetry step must be positive");
    validator.ensure_greater_equal(
        config.telemetry.dt, config.simulation.dt, "telemetry.dt",
        "telemetry step must be greater or equal to simulation step");

    validator.ensure_finite(config.telemetry.history, "telemetry.history",
                            "telemetry history must be finite");
    validator.ensure_positive(config.telemetry.history, "telemetry.history",
                              "telemetry history must be positive");
    validator.ensure_greater_equal(
        config.telemetry.history, config.telemetry.dt, "telemetry.history",
        "telemetry history must be greater or equal to telemetry step");
}

void validate_plant_config(const AppConfig& config,
                           ConfigValidator& validator) {
    // cart damping
    validator.ensure_finite(config.plant_params.cart_damping,
                            "plant.cart_damping",
                            "cart damping must be a finite number");
    validator.ensure_non_negative(config.plant_params.cart_damping,
                                  "plant.cart_damping",
                                  "cart damping must be non negative");
    // cart mass
    validator.ensure_finite(config.plant_params.cart_mass, "plant.cart_mass",
                            "cart mass must be a finite number");
    validator.ensure_positive(config.plant_params.cart_mass, "plant.cart_mass",
                              "cart mass must be positive");

    // pole mass
    validator.ensure_finite(config.plant_params.pole_mass, "plant.pole_mass",
                            "pole mass must be a finite number");
    validator.ensure_positive(config.plant_params.pole_mass, "plant.pole_mass",
                              "pole mass must be positive");

    // pole length
    validator.ensure_finite(config.plant_params.pole_length,
                            "plant.pole_length",
                            "pole length must be a finite number");
    validator.ensure_positive(config.plant_params.pole_length,
                              "plant.pole_length",
                              "pole length must be positive");

    // gravity
    validator.ensure_finite(config.plant_params.gravity, "plant.gravity",
                            "gravity must be a finite number");
    validator.ensure_positive(config.plant_params.gravity, "plant.gravity",
                              "gravity must be positive");

    // initial_state
    validator.ensure_finite(config.plant_initial_state.x,
                            "plant.initial_state.x",
                            "cart initial position must be a finite number");
    validator.ensure_finite(config.plant_initial_state.x_dot,
                            "plant.initial_state.x_dot",
                            "cart initial velocity must be a finite number");
    validator.ensure_finite(config.plant_initial_state.theta,
                            "plant.initial_state.theta",
                            "pole initial angle must be a finite number");
    validator.ensure_finite(config.plant_initial_state.theta_dot,
                            "plant.initial_state.theta_dot",
                            "pole initial velocity must be a finite number");
}

void validate_controller_config(const AppConfig& config,
                                ConfigValidator& validator) {
    // swing up
    validator.ensure_non_negative(config.controller.swing_up.cart_damping,
                                  "controller.swing_up.cart_damping",
                                  "cart damping must be non negative");
    validator.ensure_positive(config.controller.swing_up.cart_mass,
                              "controller.swing_up.cart_mass",
                              "cart mass must be positive");
    validator.ensure_positive(config.controller.swing_up.pole_mass,
                              "controller.swing_up.pole_mass",
                              "pole mass must be positive");
    validator.ensure_positive(config.controller.swing_up.pole_length,
                              "controller.swing_up.pole_length",
                              "pole length must be positive");
    validator.ensure_positive(config.controller.swing_up.gravity,
                              "controller.swing_up.gravity",
                              "gravity must be positive");
    validator.ensure_non_negative(config.controller.swing_up.k_e,
                                  "controller.swing_up.k_e",
                                  "k_e must be non negative");
    validator.ensure_non_negative(config.controller.swing_up.k_p,
                                  "controller.swing_up.k_p",
                                  "k_p must be non negative");

    // switching
    validator.ensure_positive(config.controller.switching.capture_angle,
                              "controller.switching.capture_angle_deg",
                              "capture angle must be positive");
    validator.ensure_positive(
        config.controller.switching.capture_angular_velocity,
        "controller.switching.capture_angular_velocity",
        "capture angular velocity must be positive");
    validator.ensure_between_equal(
        config.controller.switching.capture_force_fraction, 0.0, 1.0,
        "controller.switching.capture_force_fraction",
        "capture force fraction must be between 0.0 and 1.0");
    validator.ensure_positive(config.controller.switching.release_angle,
                              "controller.switching.release_angle_deg",
                              "release angle must be positive");
    validator.ensure_positive(
        config.controller.switching.release_angular_velocity,
        "controller.switching.release_angular_velocity",
        "release angular velocity must be positive");
    validator.ensure_greater(config.controller.switching.release_angle,
                             config.controller.switching.capture_angle,
                             "controller.switching.release_angle_deg",
                             "release angle must be greater to capture angle");
    validator.ensure_greater(
        config.controller.switching.release_angular_velocity,
        config.controller.switching.capture_angular_velocity,
        "controller.switching.release_angular_velocity",
        "release angular velocity must be greater to capture angular "
        "velocity");
}

void validate_sensor_config(const AppConfig& config,
                            ConfigValidator& validator) {
    validator.ensure_non_negative(config.sensor.position_noise_std,
                                  "sensor.position_noise_std",
                                  "position noise std must be non negative");
    validator.ensure_non_negative(config.sensor.angle_noise_std,
                                  "sensor.angle_noise_std",
                                  "angle noise std must be non negative");
}

void validate_ekf_config(const AppConfig& config, ConfigValidator& validator) {
    validator.ensure_positive(config.ekf.dt, "ekf.dt",
                              "ekf step must be positive");
    validator.ensure_equal(
        config.ekf.dt, config.simulation.dt, "ekf.dt",
        "ekf update step must be equal to the simulation step");
    validator.ensure_non_negative(config.ekf.cart_pole.cart_damping,
                                  "ekf.cart_damping",
                                  "cart damping must be non negative");
    validator.ensure_positive(config.ekf.cart_pole.cart_mass, "ekf.cart_mass",
                              "cart mass must be positive");
    validator.ensure_positive(config.ekf.cart_pole.pole_mass, "ekf.pole_mass",
                              "pole mass must be positive");
    validator.ensure_positive(config.ekf.cart_pole.pole_length,
                              "ekf.pole_length",
                              "pole length must be positive");
    validator.ensure_positive(config.ekf.cart_pole.gravity, "ekf.gravity",
                              "gravity must be positive");
    validator.ensure_pos_semidef_matrix(
        config.ekf.Q, "ekf.Q",
        "process noise covariance matrix Q must be positive semi-definite");
    validator.ensure_pos_def_matrix(config.ekf.R, "ekf.R",
                                    "measurements noise covariance matrix "
                                    "R must be positive semi-definite");
}

tl::expected<void, ConfigError> validate_config(const AppConfig& config) {
    ConfigValidator validator;

    // simulation
    validator.ensure_positive(config.simulation.dt, "simulation.dt",
                              "simulation step must be positive");
    validator.ensure_greater_equal(
        config.simulation.dt, 0.001, "simulation.dt",
        "simulation step must be greater or equal to 0.001 s");

    // telemetry
    validate_telemetry_config(config, validator);

    // plant
    validate_plant_config(config, validator);

    // controller
    validate_controller_config(config, validator);

    // actuator
    validator.ensure_positive(config.actuator.force_limit,
                              "actuator.force_limit",
                              "force limit must be positive");

    // sensor
    validate_sensor_config(config, validator);

    // EKF
    validate_ekf_config(config, validator);

    // EKF initial state
    validator.ensure_pos_semidef_matrix(
        config.ekf_initial_state.covariance, "ekf.initial_state.P0",
        "initial state-estimate covariance matrix "
        "P0 must be positive semi-definite");

    return validator.finish();
}

}  // namespace

tl::expected<AppConfig, ConfigError> parse_config(std::string_view file_path) {
    const toml::parse_result result = toml::parse_file(file_path);

    if (!result) {
        return tl::unexpected(toml_parse_error_to_config_error(result.error()));
    }

    auto config = decode_config(result.table());
    if (!config) {
        return tl::unexpected(config.error());
    }

    if (auto validation = validate_config(*config); !validation) {
        return tl::unexpected(validation.error());
    }

    return config;
}

std::ostream& operator<<(std::ostream& out, const ConfigError& err) {
    if (err.category == ConfigErrorType::MissingValue) {
        out << "Missing configuration value '" << err.path
            << "': " << err.reason;
    } else if (err.category == ConfigErrorType::InvalidType) {
        out << "Invalid configuration type '" << err.path
            << "': " << err.reason;
    } else if (err.category == ConfigErrorType::InvalidValue) {
        out << "Invalid configuration value '" << err.path
            << "': " << err.reason;
    } else if (err.category == ConfigErrorType::FileParseError) {
        out << "File parsing error: " << err.reason;
    } else {
        out << "Configuration error: " << err.reason;
    }
    return out;
}
