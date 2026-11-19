// Real-time-safe execution time recorder. The audio thread only writes into a
// preallocated array; percentiles are computed later on a non-real-time thread.
#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ta {

class TimingStats {
public:
    explicit TimingStats(std::size_t capacity) : samples_(capacity) {}

    // Audio thread: O(1), no allocation. Oldest entries are overwritten.
    void record(double microseconds) {
        const std::size_t i = count_.fetch_add(1, std::memory_order_relaxed);
        samples_[i % samples_.size()] = static_cast<float>(microseconds);
    }

    std::uint64_t count() const { return count_.load(std::memory_order_relaxed); }

    struct Summary {
        std::uint64_t count = 0;
        double p50 = 0, p95 = 0, p99 = 0, max = 0, mean = 0;
    };

    // Non-real-time thread only (allocates and sorts a copy).
    Summary summarize() const {
        Summary s;
        const std::uint64_t total = count();
        const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(total, samples_.size()));
        s.count = total;
        if (n == 0) return s;
        std::vector<float> copy(samples_.begin(), samples_.begin() + static_cast<std::ptrdiff_t>(n));
        std::sort(copy.begin(), copy.end());
        auto at = [&](double q) {
            std::size_t k = static_cast<std::size_t>(q * static_cast<double>(n - 1) + 0.5);
            return static_cast<double>(copy[k]);
        };
        double sum = 0;
        for (float v : copy) sum += v;
        s.p50 = at(0.50);
        s.p95 = at(0.95);
        s.p99 = at(0.99);
        s.max = copy.back();
        s.mean = sum / static_cast<double>(n);
        return s;
    }

private:
    std::vector<float> samples_;
    std::atomic<std::uint64_t> count_{0};
};

}  // namespace ta
