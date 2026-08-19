#include "config.hpp"

#include <iostream>
#include <numbers>
#include <sstream>

#include "cart_pole.hpp"
#include "controller.hpp"
#include "tl/expected.hpp"

namespace {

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

}  // namespace

tl::expected<AppConfig, ConfigError> parse_config(std::string_view file_path) {
    const toml::parse_result result = toml::parse_file(file_path);

    if (!result) {
        return tl::unexpected(toml_parse_error_to_config_error(result.error()));
    }

    const toml::table& tbl = result.table();

    ConfigReader reader(tbl);

    AppConfig config{.simulation = read_simulation_config(reader),
                     .telemetry = read_telemetry_config(reader),
                     .plant_params = read_plant_config(reader),
                     .controller = reader_controller_config(reader),
                     .actuator = reader_actuator_config(reader)};

    return reader.finish(config);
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