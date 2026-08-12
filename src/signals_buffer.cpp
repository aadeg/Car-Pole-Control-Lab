#include "signals_buffer.hpp"

const ImVector<SignalsBuffer::Signals> &SignalsBuffer::get_data_ref() const {
    return data;
}

void SignalsBuffer::add_result(Signals result) {
    if (data.size() < max_size_) {
        data.push_back(result);
    } else {
        data[offset_] = result;
        offset_ = (offset_ + 1) % max_size_;
    }
}

void SignalsBuffer::erase() {
    if (data.size() > 0) {
        data.shrink(0);
        offset_ = 0;
    }
}

int SignalsBuffer::get_offset() const { return offset_; }

int SignalsBuffer::get_max_size() const { return max_size_; }

int SignalsBuffer::size() const { return data.size(); }

SignalsBuffer::SignalsBuffer(int max_size) : max_size_(max_size), offset_(0) {
    data.reserve(max_size);
}
const SignalsBuffer::Signals &SignalsBuffer::front() const {
    return data[offset_];
}

const SignalsBuffer::Signals &SignalsBuffer::last() const {
    int idx = (offset_ + data.size() - 1) % max_size_;
    return data[idx];
}
