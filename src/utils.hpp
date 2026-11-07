#pragma once

#include <string>
#include <tl/expected.hpp>

#include "config.hpp"

double wrap_to_pi(double angle);

tl::expected<int, std::string> get_telemetry_buffer_size(
    const TelemetryConfig& config);