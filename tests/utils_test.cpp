#include "utils.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <limits>

#include "signals_buffer.hpp"

TEST_CASE("telemetry buffer computes the required capacity",
          "[utils][telemetry]") {
    SECTION("default telemetry settings") {
        const auto result
            = get_telemetry_buffer_size({.dt = 0.01, .history = 10.0});
        REQUIRE(result);
        CHECK(*result == 1000);
    }

    SECTION("history equal to the sample interval needs one sample") {
        const auto result
            = get_telemetry_buffer_size({.dt = 0.01, .history = 0.01});
        REQUIRE(result);
        CHECK(*result == 1);
    }

    SECTION("fractional sample counts round up") {
        const auto result
            = get_telemetry_buffer_size({.dt = 1.0, .history = 1.5});
        REQUIRE(result);
        CHECK(*result == 2);
    }
}

TEST_CASE("telemetry buffer respects the memory budget", "[utils][telemetry]") {
    constexpr std::size_t budget_bytes = 8 * 1024 * 1024;
    constexpr std::size_t max_samples
        = budget_bytes / sizeof(SignalsBuffer::Signals);
    const double limit = static_cast<double>(max_samples);

    SECTION("the largest capacity fitting the budget is accepted") {
        const auto result
            = get_telemetry_buffer_size({.dt = 1.0, .history = limit});
        REQUIRE(result);
        CHECK(*result == static_cast<int>(max_samples));
        CHECK(static_cast<std::size_t>(*result) * sizeof(SignalsBuffer::Signals)
              <= budget_bytes);
        CHECK((static_cast<std::size_t>(*result) + 1)
                  * sizeof(SignalsBuffer::Signals)
              > budget_bytes);
    }

    SECTION("rounding up to the largest capacity is accepted") {
        const auto result
            = get_telemetry_buffer_size({.dt = 1.0, .history = limit - 0.5});
        REQUIRE(result);
        CHECK(*result == static_cast<int>(max_samples));
    }

    SECTION("the next representable value above the limit is rejected") {
        const auto result = get_telemetry_buffer_size(
            {.dt = 1.0,
             .history
             = std::nextafter(limit, std::numeric_limits<double>::infinity())});
        REQUIRE_FALSE(result);
    }

    SECTION("a finite sample count outside the int range is rejected") {
        const auto result
            = get_telemetry_buffer_size({.dt = 0.01, .history = 30'000'000.0});
        REQUIRE_FALSE(result);
    }

    SECTION("division overflow is rejected even with finite inputs") {
        const auto result = get_telemetry_buffer_size(
            {.dt = std::numeric_limits<double>::min(),
             .history = std::numeric_limits<double>::max()});
        REQUIRE_FALSE(result);
    }
}

TEST_CASE("telemetry buffer rejects invalid computed capacities",
          "[utils][telemetry]") {
    SECTION("zero samples") {
        REQUIRE_FALSE(get_telemetry_buffer_size({.dt = 1.0, .history = 0.0}));
    }

    SECTION("negative sample count") {
        REQUIRE_FALSE(get_telemetry_buffer_size({.dt = 1.0, .history = -1.0}));
    }

    SECTION("history shorter than one sample interval") {
        REQUIRE_FALSE(get_telemetry_buffer_size({.dt = 1.0, .history = 0.5}));
    }

    SECTION("zero sample interval produces infinity") {
        REQUIRE_FALSE(get_telemetry_buffer_size({.dt = 0.0, .history = 1.0}));
    }

    SECTION("zero divided by zero produces NaN") {
        REQUIRE_FALSE(get_telemetry_buffer_size({.dt = 0.0, .history = 0.0}));
    }

    SECTION("infinite history") {
        REQUIRE_FALSE(get_telemetry_buffer_size(
            {.dt = 1.0, .history = std::numeric_limits<double>::infinity()}));
    }

    SECTION("NaN history") {
        REQUIRE_FALSE(get_telemetry_buffer_size(
            {.dt = 1.0, .history = std::numeric_limits<double>::quiet_NaN()}));
    }

    SECTION("infinite sample interval") {
        REQUIRE_FALSE(get_telemetry_buffer_size(
            {.dt = std::numeric_limits<double>::infinity(), .history = 1.0}));
    }

    SECTION("NaN sample interval") {
        REQUIRE_FALSE(get_telemetry_buffer_size(
            {.dt = std::numeric_limits<double>::quiet_NaN(), .history = 1.0}));
    }
}
