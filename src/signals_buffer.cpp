#include "signals_buffer.hpp"

#include <optional>

SignalsBuffer::SignalsBuffer(SignalsBuffer &&other)
    : max_size_(other.max_size_), offset_(other.offset_) {
    data.swap(other.data);
    other.offset_ = 0;
}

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

[[nodiscard]] std::optional<const SignalsBuffer::Signals *>
SignalsBuffer::front() const {
    if (data.size() == 0) {
        return std::nullopt;
    }
    return &data[offset_];
}

[[nodiscard]] std::optional<const SignalsBuffer::Signals *>
SignalsBuffer::last() const {
    const int size = data.size();
    if (size == 0) {
        return std::nullopt;
    }
    const int idx = offset_ == 0 ? size - 1 : offset_ - 1;
    return &data[idx];
}

tl::expected<SignalsBuffer, SignalsBufferError> SignalsBuffer::create(
    int max_size) {
    if (max_size <= 0) {
        return tl::unexpected(SignalsBufferError::InvalidMaxSize);
    }

    return SignalsBuffer{max_size};
}

SignalsBuffer &SignalsBuffer::operator=(SignalsBuffer &&other) {
    if (this == &other) {
        return *this;
    }

    data.swap(other.data);
    max_size_ = other.max_size_;
    offset_ = other.offset_;

    other.erase();
    return *this;
}