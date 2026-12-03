// rolling_mean.h — fixed-window moving average for noisy sensor readings.
#pragma once
#include <stddef.h>

template <size_t N>
class RollingMean {
public:
    float add(float v) {
        window_[next_] = v;
        next_ = (next_ + 1) % N;
        if (count_ < N) count_++;
        float sum = 0;
        for (size_t i = 0; i < count_; i++) sum += window_[i];
        mean_ = sum / count_;
        return mean_;
    }
    float value() const { return mean_; }

private:
    float  window_[N] = {};
    size_t next_ = 0;
    size_t count_ = 0;
    float  mean_ = 0;
};
