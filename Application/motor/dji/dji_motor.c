#include "dji_motor.h"
#include "can.h"
#include <string.h>
#include "memory.h"
#include "stdlib.h"

static CANinstance motors[4];
static volatile DJI_Motor_Measure_s motor_measure[4];
static float current_fitter = 0.9f;

static void CANFIFOxCallback(CAN_HandleTypeDef *_hcan, uint32_t fifox)
{
    CAN_RxHeaderTypeDef rxconf;
    uint8_t can_rx_buff[8];

    while (HAL_CAN_GetRxFifoFillLevel(_hcan, fifox))
    {
        if (HAL_CAN_GetRxMessage(_hcan, fifox, &rxconf, can_rx_buff) != HAL_OK)
        {
            break;
        }

        // 四个驱动电机反馈 ID 固定为 0x201~0x204
        if (rxconf.DLC < 8U || rxconf.StdId < 0x201U || rxconf.StdId > 0x204U)
        {
            continue;   // 不符合要求的报文直接丢弃
        }

        uint8_t i = (uint8_t)(rxconf.StdId - 0x201U);
        motors[i].rx_len = rxconf.DLC;
        memcpy(motors[i].rx_buff, can_rx_buff, rxconf.DLC);

        volatile DJI_Motor_Measure_s *measure = &motor_measure[i];
        measure->last_ecd = measure->ecd;
        // 解析电机数据
        measure->ecd = (uint16_t)(motors[i].rx_buff[0] << 8 | motors[i].rx_buff[1]);
        measure->speed_rpm = (int16_t)(motors[i].rx_buff[2] << 8 | motors[i].rx_buff[3]);
        measure->real_current = (int16_t)(motors[i].rx_buff[4] << 8 | motors[i].rx_buff[5]);
        measure->temperature = motors[i].rx_buff[6];
        measure->last_update_tick = HAL_GetTick();
        // 处理数据
        measure->angle_single_round = (360.0f / 8192.0f) * (float)measure->ecd;
        measure->speed_aps = (1.0f - 0.85f) * measure->speed_aps + 0.85f * (360.0f / 60.0f) * ((float)measure->speed_rpm / M3508_REDUCTION_RATIO);
        measure->real_current_handle = (1.0f - current_fitter) * measure->real_current_handle + current_fitter * (float)measure->real_current;

        // 多圈角度计算,假设两次采样间电机转过的角度小于180°
        if ((int16_t)(measure->ecd - measure->last_ecd) > 4096)
        {
            measure->total_round--;
        }
        else if ((int16_t)(measure->ecd - measure->last_ecd) < -4096)
        {
            measure->total_round++;
        }

        measure->total_angle = measure->total_round * 360.0f + measure->angle_single_round;
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0); // 调用我们自己写的函数来处理消息
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1); // 调用我们自己写的函数来处理消息
}

// 初始化电机CAN通信s
void MotorInit(void)
{
  for (uint8_t i = 0; i < 4; i++)
  {
    CANinstance *motor = &motors[i];

    motor->can_handle = &hcan1;
    motor->tx_id = 0x200;
    motor->rx_id = 0x201 + i;
    motor->txconf.StdId = motor->tx_id;
    motor->txconf.IDE = CAN_ID_STD;
    motor->txconf.RTR = CAN_RTR_DATA;
    motor->txconf.DLC = 8;

    CAN_FilterTypeDef can_filter_conf = {0};
    can_filter_conf.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_conf.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_conf.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter_conf.SlaveStartFilterBank = 14;
    can_filter_conf.FilterIdHigh = (motor->rx_id << 5) & 0xFFFF;
    can_filter_conf.FilterMaskIdHigh = (0x7FF << 5) & 0xFFFF;
    can_filter_conf.FilterBank = i;
    can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;

    if (HAL_CAN_ConfigFilter(motor->can_handle, &can_filter_conf) != HAL_OK)
    {
      Error_Handler();
    }
  }

  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);

  if (HAL_CAN_Start(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

// 发送电流数据
void MotorCurrentSend(const int16_t current[4])
{
    CANinstance *motor = &motors[0];

    if (HAL_CAN_GetTxMailboxesFreeLevel(motor->can_handle) == 0)
    {
      return;
    }

    for (uint8_t i = 0; i < 4; i++)
    {
      motor->tx_buff[i * 2] = (uint8_t)(current[i] >> 8);
      motor->tx_buff[i * 2 + 1] = (uint8_t)(current[i] & 0x00FF);
    }
    HAL_CAN_AddTxMessage(motor->can_handle,&motor->txconf,motor->tx_buff,&motor->tx_mailbox);
}

// 获取电机测量数据
volatile DJI_Motor_Measure_s *GetMotorMeasure(uint8_t motor_id)
{
    return &motor_measure[motor_id];
}
