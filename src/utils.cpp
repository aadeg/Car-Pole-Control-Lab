#include "utils.hpp"

#include <cmath>
#include <numbers>

#include "signals_buffer.hpp"

double wrap_to_pi(double angle) {
    using std::numbers::pi;
    return angle - std::floor((angle + pi) / (2.0 * pi)) * (2.0 * pi);
}

tl::expected<int, std::string> get_telemetry_buffer_size(
    const TelemetryConfig& config) {
    static constexpr std::size_t MAX_BUFFER_SIZE
        = 8 * 1024 * 1024 / sizeof(SignalsBuffer::Signals);
    double buffer_size = config.history / config.dt;
    if (!std::isfinite(buffer_size)) {
        return tl::unexpected("not finite buffer size");
    } else if (!(buffer_size >= 1.0)) {
        return tl::unexpected("buffer size too small");
    } else if (!(buffer_size <= MAX_BUFFER_SIZE)) {
        return tl::unexpected("buffer size exceeds the 8 MiB limit");
    }

    return static_cast<int>(std::ceil(buffer_size));
}