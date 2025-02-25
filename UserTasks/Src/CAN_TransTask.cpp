#include "task_public.h"
#include "sys_public.h"

#include "fdcan.h"

void FDCAN_Filter_INIT(FDCAN_HandleTypeDef *hfdcan);

void StartCAN_TransTask(void *argument) {
    FDCAN_Filter_INIT(&hfdcan1); //初始化CAN外设滤波器
    while (true) {
        delay(10);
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
        uint8_t FDCAN_RxData[8];
        /*如果FIFO中有数据*/
        if (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0)) {
            /*读取数据*/
            HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, FDCAN_RxData);
            // Angle = (int16_t)(FDCAN_RxData[0] << 8 | FDCAN_RxData[1]);
            // Speed = (int16_t)(FDCAN_RxData[2] << 8 | FDCAN_RxData[3]);
        }
    }
}

void CAN_Transmit(uint8_t length, uint8_t *pdata) {
    /*声明CAN发送数据包缓存数组*/
    static uint8_t CAN_TxDataBuffer[8];

    /*定义CAN数据包头*/
    static FDCAN_TxHeaderTypeDef TxHeader = {
        0x200, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, FDCAN_ESI_ACTIVE,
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
