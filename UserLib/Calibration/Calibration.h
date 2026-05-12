#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <cstdint>

#ifdef __cplusplus
extern "C" {
#endif

// 校准表点
struct CalPoint {
    float sample;   // 采样值（ADC 读出的 Ibat）
    float actual;   // 实际值（外部仪器测量）
};

// 最大表项数
constexpr int CAL_TABLE_MAX = 64;

// 初始化（从 Flash 加载）
void Calibration_Init(void);

// 任务入口
void StartCalibrationTask(void *argument);

// 发送当前表到串口
void Calibration_SendTable(void);

// 插入点（按 sample 排序），返回插入位置或负值错误码
int Calibration_Insert(float sample, float actual);

// 删除点，idx 为表索引
int Calibration_Delete(int idx);

// 按 sample 匹配并更新 actual（精确匹配）
int Calibration_UpdateBySample(float sample, float actual);

// 保存到 Flash
int Calibration_Commit(void);

// 放弃未保存的更改
void Calibration_DiscardChanges(void);

// 对采样值进行校准插值
float Calibration_Apply(float sample);

#ifdef __cplusplus
}
#endif

#endif // CALIBRATION_H
