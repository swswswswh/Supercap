#include <algorithm>

#include "task_public.h"
#include "sys_public.h"
#include "BuckBoost.h"
#include "fdcan.h"

struct CapStatus {
    unsigned is_on : 1; //是否工作
    unsigned alive : 1; //是否建在
    unsigned empty : 1; //电量为空
    unsigned full : 1;  //电量满
    unsigned ovp_bus : 1;
    unsigned uvp_bus : 1;
    unsigned ovp_src : 1;
    unsigned uvp_src : 1;
} cap_status;

extern BuckBoost *pBuckBooster;
float limit_power;

void FDCAN_Filter_INIT(FDCAN_HandleTypeDef *hfdcan);
void CAN_Transmit(uint8_t length, uint8_t *pdata);

void StartCAN_TransTask(void *argument) {
    FDCAN_Filter_INIT(&hfdcan1); //初始化CAN外设滤波器
    uint8_t TX_Buffer[8];
    while (true) {
        cap_status.is_on = pBuckBooster->is_working;
        cap_status.alive = pBuckBooster->alive;
        cap_status.empty = pBuckBooster->Vsrc < 3.5;
        cap_status.full = pBuckBooster->OVP_Src_flag;
        cap_status.ovp_bus = pBuckBooster->OVP_Bus_flag;
        cap_status.uvp_bus = pBuckBooster->UVP_Bus_flag;
        cap_status.ovp_src = pBuckBooster->OVP_Src_flag;
        cap_status.uvp_src = pBuckBooster->UVP_Src_flag;

        auto leave_capacity = (pBuckBooster->Vsrc * pBuckBooster->Vsrc - 3 * 3) / (25.0f * 25.0f - 3.0f * 3.0f) * 100;
        leave_capacity = std::clamp(leave_capacity, 0.0f, 100.0f);

        TX_Buffer[0] = *reinterpret_cast<uint8_t *>(&cap_status); //状态
        TX_Buffer[1] = static_cast<uint8_t>(leave_capacity);      //剩余电量
        TX_Buffer[2] = 0;                                         //温度
        *reinterpret_cast<short *>(TX_Buffer + 3) =
            pBuckBooster->Vbus * (pBuckBooster->Ibat - pBuckBooster->Ibus) * 100; //地盘功率
        CAN_Transmit(5, TX_Buffer);
        delay(5);
    }
}

/**
 * @brief CAN外设初始化函数
 * */
void FDCAN_Filter_INIT(FDCAN_HandleTypeDef *hfdcan) {
    FDCAN_FilterTypeDef Filter;
    Filter.IdType = FDCAN_STANDARD_ID;             //使用标准ID而非扩展ID
    Filter.FilterIndex = 0;                        //本次设置的过滤器为过滤器0
    Filter.FilterType = FDCAN_FILTER_MASK;         //使用掩码模式
    Filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; //将过滤结果放入FIFO0
    //一点不过滤
    Filter.FilterID1 = 0x00000000; //过滤器ID1
    Filter.FilterID2 = 0x00000000; //过滤器ID2

    HAL_FDCAN_ConfigFilter(hfdcan, &Filter);
    HAL_FDCAN_Start(hfdcan);
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

/**
 * @brief CAN接收回调函数
 * */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if (hfdcan == &hfdcan1) {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t FDCAN_RxData[20];
        /*如果FIFO中有数据*/
        if (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0)) {
            /*读取数据*/
            HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, FDCAN_RxData);
            /*处理数据*/
            if (RxHeader.Identifier == 0x0C1) {
                limit_power = *reinterpret_cast<float *>(FDCAN_RxData + 1);

                /*定值*/
                FDCAN_RxData[0] ? pBuckBooster->start() : pBuckBooster->stop();
                pBuckBooster->target_Ibus = (limit_power - 5) / pBuckBooster->Vbat;
            }
        }
    }
}

void CAN_Transmit(uint8_t length, uint8_t *pdata) {
    /*声明CAN发送数据包缓存数组*/
    static uint8_t CAN_TxDataBuffer[20];

    /*定义CAN数据包头*/
    static FDCAN_TxHeaderTypeDef TxHeader = {
        0x0C2, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, FDCAN_ESI_ACTIVE,
        FDCAN_BRS_OFF,FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, 0
    };

    /*装载数据*/
    TxHeader.DataLength = length;
    for (uint8_t i = 0; i < length; ++i) {
        CAN_TxDataBuffer[i] = *(pdata + i);
    }

    /*若hcan发送邮箱不为空,则添加数据到发送邮箱*/
    // if (HAL_FDCAN_GetTxMailboxesFreeLevel(Chassis->hcan))
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, CAN_TxDataBuffer);
}
