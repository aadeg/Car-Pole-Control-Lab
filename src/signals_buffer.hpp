#pragma once

#include <imgui.h>

class SignalsBuffer {
   public:
    struct Signals {
        float t;
        float x;
        float x_dot;
        float theta;
        float theta_dot;
        float force;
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
