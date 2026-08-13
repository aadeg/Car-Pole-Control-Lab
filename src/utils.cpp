#include "utils.hpp"

#include <cmath>
#include <numbers>

double wrap_to_pi(double angle) {
    using std::numbers::pi;
    return angle - std::floor((angle + pi) / (2.0 * pi)) * (2.0 * pi);
}