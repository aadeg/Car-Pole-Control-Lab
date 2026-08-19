#pragma once

#define TOML_EXCEPTIONS 0

#include <ostream>
#include <string>
#include <string_view>
#include <tl/expected.hpp>
#include <toml++/toml.hpp>

#include "cart_pole.hpp"
#include "controller.hpp"

struct SimulationConfig {
    double dt;
};

struct TelemetryConfig {
    double dt;
    double history;
};

struct ActuatorConfig {
    double force_limit;
};

struct AppConfig {
    SimulationConfig simulation;
    TelemetryConfig telemetry;
    CartPoleParams plant_params;
    CartPoleControllerParams controller;
    ActuatorConfig actuator;
};

enum class ConfigErrorType {
    FileParseError,
    MissingValue,
    InvalidType,
    InvalidValue,
};

struct ConfigError {
    ConfigErrorType category;
    std::string path;
    std::string reason;
};

tl::expected<AppConfig, ConfigError> parse_config(std::string_view file_path);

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
            error_ = ConfigError{.category = ConfigErrorType::InvalidValue,
                                 .path = std::string{path},
                                 .reason = "value has an invalid type"};
            return T{};
        }

        return *value;
    }

    template <class T>
    tl::expected<T, ConfigError> finish(T value) const {
        if (error_) {
            return tl::unexpected(*error_);
        }
        return value;
    }

   private:
    const toml::table& table_;
    std::optional<ConfigError> error_;
};

std::ostream& operator<<(std::ostream& out, const ConfigError& err);