#include "statistics.hpp"

#include <cmath>

void RMSEStatistic::update(double error) {
    mse_ = (mse_ * samples_ + error * error) / (samples_ + 1);
    ++samples_;
}

double RMSEStatistic::get() const { return std::sqrt(mse_); }

void RMSEStatistic::reset() {
    samples_ = 0;
    mse_ = 0.0;
}