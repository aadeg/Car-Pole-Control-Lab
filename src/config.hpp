#pragma once

#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <tl/expected.hpp>

#include "cart_pole.hpp"
#include "controller.hpp"
#include "observer.hpp"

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
    CartPoleState plant_initial_state;
    CartPoleControllerParams controller;
    ActuatorConfig actuator;
    CartPoleObserverParams observer;
    CartPoleState observer_initial_state;
    CartPoleSensorParams sensor;
    CartPoleEKFParams ekf;
    CartPoleEKFInitialState ekf_initial_state;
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

std::ostream& operator<<(std::ostream& out, const ConfigError& err);