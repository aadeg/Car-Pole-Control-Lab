#pragma once

#include <cstddef>

class RMSEStatistic {
   public:
    void update(double error);
    [[nodiscard]] double get() const;
    void reset();

   private:
    std::size_t samples_{0};
    double mse_{0.0};
};