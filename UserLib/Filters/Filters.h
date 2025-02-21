/**
 * @brief 		Filters.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        25-2-21
 * @version 	V2.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于24-12-7
                V2.0.0创建于25-2-21,优化一阶低通滤波器(更改名字,取消模板,增加构造函数,重构()运算符)
 * */

#ifndef FILTERS_H
#define FILTERS_H

#include <cstdlib>
#include <numbers>

/**
 * @brief 一阶低通滤波器
 */
class LowPassFilter_1_Order {
public:
    /**
     * @brief 构造函数
     * @param a 滤波系数,[0,1],1为无滤波
     */
    explicit LowPassFilter_1_Order(const float a) : a(a) {}

    /**
     * @brief 构造函数
     * @param Ts 采样周期,单位s
     * @param Fc 截止频率,单位Hz
     */
    LowPassFilter_1_Order(const float Ts, const float Fc) :
        a(2 * std::numbers::pi * Fc * Ts / (2 * std::numbers::pi * Fc * Ts + 1)) {}

    float operator()(const float value) {
        this->value = a * value + (1 - a) * this->value;
        return this->value;
    }

private:
    float value{0};
    float a{1}; //滤波系数,默认为1,即不滤波
};

/**
 * @brief 一阶卡尔曼滤波器
 */
class KalmanFilter_1_Order {
public:
    /**
     * @brief 构造函数
     * @param Q 过程噪声协方差,Q为对模型的信任度,Q越大,滤波后的曲线跟测量曲线跟的越紧密,滤波后噪声越大
     * @param R 观测噪声协方差,R决定稳态噪声,小了初始增益大,但是稳态容易引入噪声;R越大对噪声越不敏感,即滤波后的数据跳动越小,但R越大,kalman滤波输出收敛的越慢
     */
    KalmanFilter_1_Order(const float Q, const float R) : Q(Q), R(R) {}

    float operator()(const float value) {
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
    /**
     * @brief 构造函数
     * @param window_size 窗口大小
     */
    explicit MovingAverageFilter(const size_t window_size) : window_size(window_size) {
        values = static_cast<T *>(malloc(window_size * sizeof(T)));
        memset(values, 0, window_size * sizeof(T));
    }

    ~MovingAverageFilter() {
        free(values);
    }

    T operator()(const T value) {
        sum -= values[index];
        values[index] = value;
        sum += value;
        index = (index + 1) % window_size;
        return sum / window_size;
    }

private:
    size_t index{0};
    size_t window_size{0};
    T sum{0};
    T *values{nullptr};
};
#endif //FILTERS_H
