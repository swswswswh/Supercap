// Calibration.cpp - 串口标定任务（寄存器级轮询，不依赖 HAL 中断）
#include "Calibration.h"
#include "usart.h"
#include "BuckBoost.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "stm32g4xx_hal_flash.h"
#include <cmath>
#include <cstdio>
#include <cstring>

extern UART_HandleTypeDef huart5;
extern BuckBoost *pBuckBooster;

static CalPoint cal_table[CAL_TABLE_MAX];
static CalPoint cal_table_backup[CAL_TABLE_MAX];
static int      cal_count = 0;
static bool     table_dirty = false;

// 任务正在修改校准表的标志，被 Calibration_Apply（中断中）检查
// 为 true 时 Calibration_Apply 返回原始值，避免读到不一致的表
volatile bool   table_updating = false;

static constexpr int    kSamples       = 4;
static constexpr uint32_t kSampleDelay = 5;

// Flash 存储
static constexpr uint32_t kCalMagic = 0x43414C42u;
static constexpr uint32_t kCalVer   = 1u;

static uint32_t flash_addr() { return FLASH_BASE + FLASH_SIZE - FLASH_PAGE_SIZE; }
static uint32_t flash_bank() {
    uint32_t a = flash_addr();
    return ((a - FLASH_BASE) < FLASH_BANK_SIZE) ? FLASH_BANK_1 : FLASH_BANK_2;
}
static uint32_t flash_page() {
    uint32_t a = flash_addr();
    return ((a - FLASH_BASE) < FLASH_BANK_SIZE)
               ? ((a - FLASH_BASE) / FLASH_PAGE_SIZE)
               : (((a - FLASH_BASE) - FLASH_BANK_SIZE) / FLASH_PAGE_SIZE);
}

struct alignas(8) FlashImage {
    uint32_t magic;
    uint32_t version;
    uint32_t count;
    uint32_t reserved;
    uint32_t crc32;
    uint32_t reserved2;
    CalPoint table[CAL_TABLE_MAX];
};
static_assert(sizeof(FlashImage) <= FLASH_PAGE_SIZE);
static_assert(sizeof(FlashImage) % 8 == 0);

static uint32_t crc32(const uint8_t *data, size_t len) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        c ^= data[i];
        for (int b = 0; b < 8; ++b)
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
    }
    return ~c;
}

void Calibration_Init() {
    table_updating = true;
    memset(cal_table, 0, sizeof(cal_table));
    memset(cal_table_backup, 0, sizeof(cal_table_backup));
    cal_count = 0;
    table_dirty = false;
    FlashImage tmp;
    memcpy(&tmp, (const void *)flash_addr(), sizeof(tmp));
    if (tmp.magic == kCalMagic && tmp.version == kCalVer && tmp.count <= CAL_TABLE_MAX) {
        uint32_t stored_crc = tmp.crc32;
        tmp.crc32 = 0; tmp.reserved = 0; tmp.reserved2 = 0;
        if (crc32((const uint8_t *)&tmp, sizeof(tmp)) == stored_crc) {
            cal_count = (int)tmp.count;

            // 数据有效性检查：剔除 NaN/Inf 等无效浮点数即可，
            // actual=0 是合法数据（用户明确说明），不拒绝。
            bool valid = true;
            for (int i = 0; i < cal_count; ++i) {
                const float s = tmp.table[i].sample;
                const float a = tmp.table[i].actual;
                if (std::isnan(s) || std::isinf(s) || std::isnan(a) || std::isinf(a)) { valid = false; break; }
            }
            if (!valid) {
                cal_count = 0;
                memset(cal_table, 0, sizeof(cal_table));
                memset(cal_table_backup, 0, sizeof(cal_table_backup));
                table_dirty = false;
                table_updating = false;
                return;
            }

            for (int i = 0; i < cal_count; ++i) cal_table[i] = tmp.table[i];
            memcpy(cal_table_backup, cal_table, sizeof(cal_table_backup));
        }
    }
    table_updating = false;
}

static bool save_to_flash() {
    FlashImage img;
    memset(&img, 0, sizeof(img));
    img.magic = kCalMagic; img.version = kCalVer;
    img.count = (uint32_t)cal_count;
    for (int i = 0; i < cal_count; ++i) img.table[i] = cal_table[i];
    img.crc32 = crc32((const uint8_t *)&img, sizeof(img));
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS | FLASH_FLAG_EOP);
    FLASH_EraseInitTypeDef er;
    er.TypeErase = FLASH_TYPEERASE_PAGES;
    er.Banks = flash_bank(); er.Page = flash_page(); er.NbPages = 1;
    uint32_t page_err;
    if (HAL_FLASHEx_Erase(&er, &page_err) != HAL_OK) { HAL_FLASH_Lock(); return false; }
    const uint64_t *p64 = (const uint64_t *)&img;
    for (size_t i = 0; i < sizeof(img) / sizeof(uint64_t); ++i) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                flash_addr() + (uint32_t)(i * sizeof(uint64_t)), p64[i]) != HAL_OK) {
            HAL_FLASH_Lock(); return false;
        }
    }
    HAL_FLASH_Lock();
    return true;
}

static void send_str(const char *s) {
    while (huart5.gState == HAL_UART_STATE_BUSY_TX ||
           huart5.gState == HAL_UART_STATE_BUSY_TX_RX)
        osDelay(1);
    HAL_UART_Transmit(&huart5, (uint8_t *)s, (uint16_t)strlen(s), 200);
}

void Calibration_SendTable() {
    char buf[100];
    snprintf(buf, sizeof(buf), "TABLE %d\r\n", cal_count);
    send_str(buf);
    for (int i = 0; i < cal_count; ++i) {
        snprintf(buf, sizeof(buf), "P %.3f %.3f\r\n", cal_table[i].sample, cal_table[i].actual);
        send_str(buf);
    }
    send_str("END\r\n");
}

int Calibration_Insert(float sample, float actual) {
    if (cal_count >= CAL_TABLE_MAX) return -1;
    // 拒绝 NaN/Inf 等无效数据
    if (std::isnan(sample) || std::isinf(sample) || std::isnan(actual) || std::isinf(actual)) return -3;
    int pos = 0;
    while (pos < cal_count && cal_table[pos].sample < sample) ++pos;
    if (pos > 0 && fabsf(sample - cal_table[pos-1].sample) < 0.01f) return -2;
    if (pos < cal_count && fabsf(cal_table[pos].sample - sample) < 0.01f) return -2;
    table_updating = true;
    for (int i = cal_count; i > pos; --i) cal_table[i] = cal_table[i-1];
    cal_table[pos] = {sample, actual};
    ++cal_count; table_dirty = true;
    table_updating = false;
    return pos;
}

int Calibration_Delete(int idx) {
    if (idx < 0 || idx >= cal_count) return -1;
    table_updating = true;
    for (int i = idx; i < cal_count - 1; ++i) cal_table[i] = cal_table[i+1];
    --cal_count; table_dirty = true;
    table_updating = false;
    return 0;
}

int Calibration_UpdateBySample(float sample, float actual) {
    for (int i = 0; i < cal_count; ++i)
        if (fabsf(cal_table[i].sample - sample) < 0.001f) {
            table_updating = true;
            cal_table[i].actual = actual; table_dirty = true;
            table_updating = false;
            return i;
        }
    return -1;
}

int Calibration_Commit() {
    if (!table_dirty) return 0;
    if (!save_to_flash()) return -1;
    memcpy(cal_table_backup, cal_table, sizeof(cal_table_backup));
    table_dirty = false; return 0;
}

void Calibration_DiscardChanges() {
    table_updating = true;
    memcpy(cal_table, cal_table_backup, sizeof(cal_table_backup));
    table_dirty = false;
    table_updating = false;
}

float Calibration_Apply(float sample) {
    // 注意：此函数可能从中断上下文调用（TIM6→calc()→value()→calibrate_ibat）
    // 不能使用 taskENTER_CRITICAL，直接读取表（32 位 float 读写是原子的）

    // 任务正在修改表时，返回原始值避免读到不一致数据
    if (table_updating)
        return sample;

    const int n = cal_count;
    if (n < 10) return sample;          // 校准点数太少，直接用原始值；>=10 才启用完整插值
    // 复制到局部数组以避免任务修改表时读到不一致数据
    CalPoint tmp[CAL_TABLE_MAX];
    for (int i = 0; i < n; ++i) tmp[i] = cal_table[i];

    float result;
    if (sample <= tmp[0].sample)
        result = tmp[0].actual;
    else if (sample >= tmp[n-1].sample)
        result = tmp[n-1].actual + sample - tmp[n-1].sample;
    else {
        bool found = false;
        for (int i = 0; i < n-1; ++i) {
            if (sample >= tmp[i].sample && sample <= tmp[i+1].sample) {
                float d = tmp[i+1].sample - tmp[i].sample;
                if (d == 0.0f) { result = tmp[i].actual; found = true; break; }
                float t = (sample - tmp[i].sample) / d;
                result = tmp[i].actual + t * (tmp[i+1].actual - tmp[i].actual);
                found = true;
                break;
            }
        }
        if (!found) return sample;
    }

    // ── 安全校验 ──
    // 若校准结果明显不合理（NaN、无穷、输入正输出负、输入非零输出零），返回原始值
    if (std::isnan(result) || std::isinf(result)) return sample;
    if (fabsf(sample) > 0.5f && fabsf(result) < 0.001f) return sample;
    if ((sample > 0.5f && result < 0.0f) || (sample < -0.5f && result > 0.0f)) return sample;

    // 低电流段（0~0.4A）的波动排查：如果原始值在 0 附近但校准值突变，打标记
    // 注意：此函数在 2kHz 中断中运行，不能打印，只能返回原始值做临时诊断
    if (fabsf(sample) < 0.3f && (result < -0.1f || result > 0.6f))
        return sample;  // 低电流段校准值异常跳跃 → 回退原始值

    return result;
}

static bool sample_ibat(float &out) {
    if (!pBuckBooster) return false;
    float sum = 0.0f;
    for (int i = 0; i < kSamples; ++i) {
        sum += pBuckBooster->Ibat_raw;  // 使用原始（未经校准）采样值
        osDelay(kSampleDelay);
    }
    out = sum / (float)kSamples;
    return true;
}

// ==================== 寄存器级轮询接收 ====================
// 带超时：约 5ms 无数据则返回 -1（被 LoopCtrlTask 抢占时实际更长，但足够判断行结束）
static int uart_poll_byte(void) {
    for (uint32_t i = 0; i < 100000; ++i) {
        if (huart5.Instance->ISR & USART_ISR_RXNE_RXFNE)
            return (int)(uint8_t)(huart5.Instance->RDR & 0xFFU);
    }
    return -1;  // 超时，没有新字节
}

// ===================== 主任务 =====================
void StartCalibrationTask(void *argument) {
    (void)argument;
    Calibration_Init();

    char line[128];
    int  pos = 0;

    send_str("Calibration task started\r\n");

    for (;;) {
        int ch = uart_poll_byte();

        // ── 超时：如果已收到字符，就当作行结束 ──
        if (ch < 0) {
            if (pos > 0) {
                line[pos] = '\0';
                goto process_line;
            }
            continue;
        }

        if (ch == '\r' || ch == '\n') {
            if (pos == 0) continue;
            line[pos] = '\0';
            goto process_line;
        }

        // 普通字符——存入行缓冲
        if (pos < (int)sizeof(line) - 1)
            line[pos++] = (char)ch;

        continue;

    process_line:
        // 解析命令
        if (strcmp(line, "CAL START") == 0) {
            send_str("OK CAL MODE\r\n");
            Calibration_SendTable();
        }
        else if (strcmp(line, "PREVIEW") == 0) {
            Calibration_SendTable();
        }
        else if (strcmp(line, "CAL COMMIT") == 0) {
            send_str((Calibration_Commit() == 0) ? "COMMIT_OK\r\n" : "COMMIT_FAIL\r\n");
        }
        else if (strcmp(line, "CAL DISCARD") == 0) {
            Calibration_DiscardChanges();
            send_str("DISCARDED\r\n");
        }
        else if (strcmp(line, "CAL END") == 0) {
            send_str("OK EXIT\r\n");
        }
        else if (strncmp(line, "UPDATE ", 7) == 0) {
            float actual;
            if (sscanf(line + 7, "%f", &actual) == 1) {
                float sampled;
                if (!sample_ibat(sampled)) {
                    send_str("ERR NO_BUCK\r\n");
                } else {
                    int idx = Calibration_Insert(sampled, actual);
                    if (idx >= 0) {
                        char buf[60];
                        snprintf(buf, sizeof(buf), "OK INS %d (sampled=%.3f)\r\n", idx, sampled);
                        send_str(buf);
                    } else if (idx == -2) {
                        send_str("ERR TOO_CLOSE\r\n");
                    } else if (idx == -3) {
                        send_str("ERR BAD_DATA\r\n");
                    } else {
                        send_str("ERR TABLE_FULL\r\n");
                    }
                }
            } else {
                send_str("ERR BAD_PARAM\r\n");
            }
        }
        else if (strncmp(line, "INSERT ", 7) == 0) {
            float sample, actual;
            if (sscanf(line + 7, "%f %f", &sample, &actual) == 2) {
                int idx = Calibration_Insert(sample, actual);
                if (idx >= 0) {
                    char buf[60];
                    snprintf(buf, sizeof(buf), "OK INS %d\r\n", idx);
                    send_str(buf);
                } else if (idx == -2) {
                    send_str("ERR TOO_CLOSE\r\n");
                } else if (idx == -3) {
                    send_str("ERR BAD_DATA\r\n");
                } else {
                    send_str("ERR TABLE_FULL\r\n");
                }
            } else {
                send_str("ERR BAD_PARAM\r\n");
            }
        }
        else if (strncmp(line, "DELETE ", 7) == 0) {
            int idx;
            if (sscanf(line + 7, "%d", &idx) == 1) {
                send_str((Calibration_Delete(idx) == 0) ? "OK DEL\r\n" : "ERR BAD_IDX\r\n");
            } else {
                send_str("ERR BAD_PARAM\r\n");
            }
        }
        else {
            send_str("ERR UNKNOWN_CMD\r\n");
        }

        pos = 0;
    }
}
