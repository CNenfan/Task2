#include "remote_control.h"
#include "usart.h"
#include "queue.h"
#include "FreeRTOS.h"

static MotionCommand_t rc_data;       // 遥控器数据
#define REMOTE_FRAME_SIZE 25U
#define REMOTE_FRAME_SOF_DBUS 0x20U
#define REMOTE_FRAME_SOF_SBUS 0x0FU

uint8_t buf[256];
int16_t CH[16];
uint8_t start_byte;
uint8_t flag_byte;
uint8_t stop_byte;

static osMessageQueueId_t motionCommandQueueHandle;

static void RemoteControl_StartReceive(void)
{
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buf, REMOTE_FRAME_SIZE);
    // 关闭DMA半传输中断，避免同一帧进入两次回调
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

void RemoteControlInit(osMessageQueueId_t motionCommandQueueHandle_)
{
    motionCommandQueueHandle = motionCommandQueueHandle_;
    RemoteControl_StartReceive();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart == &huart3)
    {
        /*
         * 接收机可能输出 0x20 或 0x0F 开头的 25 字节帧，二者通道均按
         * 11-bit、LSB first 打包。长度或帧头不合法时重新接收。
         */
        if (Size != REMOTE_FRAME_SIZE ||
            (buf[0] != REMOTE_FRAME_SOF_DBUS && buf[0] != REMOTE_FRAME_SOF_SBUS))
        {
            RemoteControl_StartReceive();
            return;
        }

        start_byte = buf[0];

        CH[ 0] = (((int16_t)buf[ 1] >> 0 | ((int16_t)buf[ 2] << 8 )) & 0x07FF)  - 1024;
        CH[ 1] = (((int16_t)buf[ 2] >> 3 | ((int16_t)buf[ 3] << 5 )) & 0x07FF)  - 1024;
        CH[ 2] = (((int16_t)buf[ 3] >> 6 | ((int16_t)buf[ 4] << 2 ) | (int16_t)buf[ 5] << 10 ) & 0x07FF) - 1024;
        CH[ 3] = (((int16_t)buf[ 5] >> 1 | ((int16_t)buf[ 6] << 7 )) & 0x07FF)  - 1024;
        CH[ 4] = (((int16_t)buf[ 6] >> 4 | ((int16_t)buf[ 7] << 4 )) & 0x07FF)  - 1024;
        CH[ 5] = (((int16_t)buf[ 7] >> 7 | ((int16_t)buf[ 8] << 1 ) | (int16_t)buf[ 9] <<  9 ) & 0x07FF) - 1024;
        CH[ 6] = (((int16_t)buf[ 9] >> 2 | ((int16_t)buf[10] << 6 )) & 0x07FF)  - 1024;
        CH[ 7] = (((int16_t)buf[10] >> 5 | ((int16_t)buf[11] << 3 )) & 0x07FF)  - 1024;

        CH[ 8] = (((int16_t)buf[12] << 0 | ((int16_t)buf[13] << 8 )) & 0x07FF)  - 1024;
        CH[ 9] = (((int16_t)buf[13] >> 3 | ((int16_t)buf[14] << 5 )) & 0x07FF)  - 1024;
        CH[10] = (((int16_t)buf[14] >> 6 | ((int16_t)buf[15] << 2 ) | (int16_t)buf[16] << 10 ) & 0x07FF) - 1024;
        CH[11] = (((int16_t)buf[16] >> 1 | ((int16_t)buf[17] << 7 )) & 0x07FF)  - 1024;
        CH[12] = (((int16_t)buf[17] >> 4 | ((int16_t)buf[18] << 4 )) & 0x07FF)  - 1024;
        CH[13] = (((int16_t)buf[18] >> 7 | ((int16_t)buf[19] << 1 ) | (int16_t)buf[20] <<  9 ) & 0x07FF) - 1024;
        CH[14] = (((int16_t)buf[20] >> 2 | ((int16_t)buf[21] << 6 )) & 0x07FF)  - 1024;
        CH[15] = (((int16_t)buf[21] >> 5 | ((int16_t)buf[22] << 3 )) & 0x07FF)  - 1024;

        flag_byte = buf[23];
        stop_byte = buf[24];

        rc_data.rocker_r_  = CH[0];                 // 右水平
        rc_data.rocker_r1  = CH[1];                 // 右竖直
        rc_data.rocker_l1  = CH[2];                 // 左竖直
        rc_data.rocker_l_  = CH[3];                 // 左水平
        rc_data.SWA        = CH[4];                 // 开关A
        rc_data.SWB        = CH[5];                 // 开关B
        rc_data.SWC        = CH[6];                 // 开关C
        rc_data.SWD        = CH[7];                 // 开关D
        rc_data.VRA        = CH[8];                 // 旋钮A
        rc_data.VRB        = CH[9];                 // 旋钮B
        rc_data.error_protect = (flag_byte >> 3) & 0x01; // 故障保护激活位
        rc_data.byte_lose     = (flag_byte >> 2) & 0x01; // 真丢失标志位

        BaseType_t woken = pdFALSE;
        xQueueOverwriteFromISR(motionCommandQueueHandle, &rc_data, &woken);

        // DMA为Normal模式，每次完成/IDLE后必须重新挂接下一帧
        RemoteControl_StartReceive();
        portYIELD_FROM_ISR(woken);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart == &huart3)
    {
        RemoteControl_StartReceive();
    }
}
