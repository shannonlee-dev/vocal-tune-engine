#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace ta {
// One producer, fixed memory. Keep only squared levels, never the voice samples.
class OutputRms {
    std::vector<float> power_;
    std::size_t index_ = 0, count_ = 0;
    double sum_ = 0;

public:
    explicit OutputRms(std::size_t frames) : power_(frames) {}
    void push(float sample) {
        const float x = std::clamp(sample, -1.f, 1.f);
        sum_ -= power_[index_];
        power_[index_] = x * x;
        sum_ += power_[index_];
        if (++index_ == power_.size()) index_ = 0;
        if (count_ < power_.size()) ++count_;
    }
    float rms() const {
        return count_ ? static_cast<float>(std::sqrt(std::max(0., sum_) / static_cast<double>(count_))) : 0.f;
    }
};
} // namespace ta
