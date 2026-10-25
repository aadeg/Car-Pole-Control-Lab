#pragma once

#include <imgui.h>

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
    int max_size_;
    int offset_;

    ImVector<Signals> data;

   public:
    explicit SignalsBuffer(int max_size = 200);

    SignalsBuffer(const SignalsBuffer &) = delete;
    SignalsBuffer(SignalsBuffer &&) = default;
    SignalsBuffer &operator=(const SignalsBuffer &) = delete;
    SignalsBuffer &operator=(SignalsBuffer &&) = default;

    void add_result(Signals result);

    void erase();

    int get_offset() const;

    int get_max_size() const;

    const ImVector<Signals> &get_data_ref() const;

    int size() const;

    const Signals &front() const;

    const Signals &last() const;
};
