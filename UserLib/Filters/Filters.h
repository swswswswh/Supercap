/**
 * @brief 		Filters.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        24-12-7
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于24-12-7
 * */

#ifndef FILTERS_H
#define FILTERS_H
#include <cstdint>
#include <cstdlib>
#include <cstring>

template <typename T>
class LowPassFilter {
public:
    explicit LowPassFilter(const float k) : k(k) {}

    T filter(T value) {
        previous_value = (1 - k) * previous_value + k * value;
        return previous_value;
    }

private:
    T previous_value;
    float k{1};
};

class KalmanFilter {
public:
    KalmanFilter(const float Q, const float R) : Q(Q), R(R) {}

    float filter(const float value) {
        P = P + Q;
        k = P / (P + R);
        x = x + k * (value - x);
        P = (1 - k) * P;
        return x;
    }

private:
    float x{0};
    float P{1};
    float k{0};
    float Q{0};
    float R{0};
};

template <typename T>
class MovingAverageFilter {
public:
    explicit MovingAverageFilter(const uint16_t window_size) : window_size(window_size) {
        values = static_cast<T *>(malloc(window_size * sizeof(T)));
        memset(values, 0, window_size * sizeof(T));
    }

    ~MovingAverageFilter() {
        free(values);
    }

    T filter(const T value) {
        sum -= values[index];
        values[index] = value;
        sum += value;
        index = (index + 1) % window_size;
        return sum / window_size;
    }

private:
    uint16_t index{0};
    uint16_t window_size{0};
    T sum{0};
    T *values{nullptr};
};
#endif //FILTERS_H
