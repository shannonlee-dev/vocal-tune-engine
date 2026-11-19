// Lock-free single-producer / single-consumer ring of floats.
// All storage is allocated up front; push/pop never allocate, lock or block.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace ta {

class SpscRing {
public:
    explicit SpscRing(std::size_t minCapacity) {
        std::size_t cap = 1;
        while (cap < minCapacity) cap <<= 1;
        capacity_ = cap;
        mask_ = cap - 1;
        data_ = std::make_unique<float[]>(cap);
    }

    std::size_t capacity() const { return capacity_; }

    std::size_t size() const {
        return writeIndex_.load(std::memory_order_acquire) - readIndex_.load(std::memory_order_acquire);
    }

    // Producer: returns frames written (fewer than n when full).
    std::size_t push(const float* src, std::size_t n) {
        const std::size_t w = writeIndex_.load(std::memory_order_relaxed);
        const std::size_t r = readIndex_.load(std::memory_order_acquire);
        const std::size_t room = capacity_ - (w - r);
        if (n > room) n = room;
        for (std::size_t i = 0; i < n; ++i) data_[(w + i) & mask_] = src[i];
        writeIndex_.store(w + n, std::memory_order_release);
        return n;
    }

    // Consumer: returns frames read (fewer than n when empty).
    std::size_t pop(float* dst, std::size_t n) {
        const std::size_t r = readIndex_.load(std::memory_order_relaxed);
        const std::size_t w = writeIndex_.load(std::memory_order_acquire);
        const std::size_t avail = w - r;
        if (n > avail) n = avail;
        for (std::size_t i = 0; i < n; ++i) dst[i] = data_[(r + i) & mask_];
        readIndex_.store(r + n, std::memory_order_release);
        return n;
    }

    // Consumer: drop up to n oldest frames.
    std::size_t discard(std::size_t n) {
        const std::size_t r = readIndex_.load(std::memory_order_relaxed);
        const std::size_t w = writeIndex_.load(std::memory_order_acquire);
        if (n > w - r) n = w - r;
        readIndex_.store(r + n, std::memory_order_release);
        return n;
    }

private:
    std::unique_ptr<float[]> data_;
    std::size_t capacity_ = 0;
    std::size_t mask_ = 0;
    alignas(64) std::atomic<std::size_t> writeIndex_{0};
    alignas(64) std::atomic<std::size_t> readIndex_{0};
};

}  // namespace ta
