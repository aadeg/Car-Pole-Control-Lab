#pragma once

#include <vector>

#include "tl/expected.hpp"

enum class SignalsBufferError { InvalidMaxSize, AllocationError };

class SignalsBuffer {
   public:
    struct Signals {
        float t;
        // system state
        float x;
        float x_dot;
        float theta;
        float theta_dot;
        // stabilize controller
        float x_ref;
        float force_command;
        float force_applied;
        float force_limit_min;
        float force_limit_max;
        // switch-up controller
        float energy;
        float energy_target;
        float cart_acc_target;
        // sensors
        float x_meas;
        float theta_meas;
        // ekf
        float x_obs;
        float x_dot_obs;
        float theta_obs;
        float theta_dot_obs;
        float x_obs_ci_upper;
        float x_obs_ci_lower;
        float x_dot_obs_ci_upper;
        float x_dot_obs_ci_lower;
        float theta_obs_ci_upper;
        float theta_obs_ci_lower;
        float theta_dot_obs_ci_upper;
        float theta_dot_obs_ci_lower;
    };

   private:
    std::size_t max_size_;
    std::size_t offset_;

    std::vector<Signals> data;

    SignalsBuffer(std::vector<Signals> &&in_data, std::size_t max_size);

   public:
    static tl::expected<SignalsBuffer, SignalsBufferError> create(int max_size
                                                                  = 200);
    SignalsBuffer(const SignalsBuffer &) = delete;
    SignalsBuffer(SignalsBuffer &&);
    SignalsBuffer &operator=(const SignalsBuffer &) = delete;
    SignalsBuffer &operator=(SignalsBuffer &&);

    void add_result(Signals result);
    void erase();

    int get_offset() const;

    int get_max_size() const;

    const std::vector<Signals> &get_data_ref() const;

    int size() const;

    [[nodiscard]] std::optional<const Signals *> front() const;

    [[nodiscard]] std::optional<const Signals *> last() const;
};
